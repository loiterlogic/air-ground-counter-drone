"""Relay selected inputs and record corresponding Gazebo/ROS observations."""

from collections import deque
import json
import math
from queue import SimpleQueue

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from agc_msgs.msg import (
    AgcTaskState, GroundNavigationMap, GroundSafetyStatus, MapEvidenceSnapshot, PerceptionCellMeta,
    SceneResetCommit,
)
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node as GzNode
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleStatus
from ros_gz_interfaces.msg import Contacts
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger

from cases import NS, TERMINAL, gate_reached, moving_obstacle_schedule, odom_mismatch, resolve_trigger_gate

WORLD = "/world/agc_world"
OBSTACLE = "agc_benchmark_obstacle"
MAP_SOURCE = "/agc/perception/map_snapshot"
MAP_RELAY = "/agc/experiment/paper_safety/map_snapshot"
DEPTH_SOURCE = "/agc/air/nadir/depth"
DEPTH_RELAY = "/agc/experiment/paper_safety/depth"
GT_CAR_SOURCE = "/agc/gt/agc_car"
GT_CAR_RELAY = "/agc/experiment/paper_safety/gt_car"
CONTACT = "/agc/ground/contact"


def ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def xy_yaw(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return [pose.position.x, pose.position.y, yaw]


def obstacle_yaw(route):
    dx, dy = route.get("obstacle_direction", (0.0, -1.0))
    return math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-9 else 0.0


def obstacle_sdf(route):
    box = "<geometry><box><size>" + " ".join(map(str, route["obstacle_size"])) + "</size></box></geometry>"
    pose = " ".join(map(str, route["obstacle_start"]))
    yaw = obstacle_yaw(route)
    return f"""<sdf version="1.9"><model name="{OBSTACLE}">
      <pose>{pose} 0 0 {yaw:.6f}</pose><link name="body"><gravity>false</gravity>
      <inertial><mass>1000</mass><inertia><ixx>100</ixx><iyy>100</iyy><izz>100</izz></inertia></inertial>
      <collision name="box">{box}</collision><visual name="box">{box}
      <material><ambient>0.8 0.15 0.05 1</ambient><diffuse>0.8 0.15 0.05 1</diffuse></material>
      </visual></link><plugin filename="gz-sim-velocity-control-system"
      name="gz::sim::systems::VelocityControl"/></model></sdf>"""


class Recorder(Node):
    def __init__(self, case, output, trace, contact_positive):
        super().__init__("paper_safety_benchmark")
        self.case, self.output, self.trace = case, output, trace
        self.contact_positive = contact_positive
        self.contact_continuous = True
        self.route = case["route"]
        self.fault = case["fault"]
        self.event = self.fault["event"]
        self.spawn_at_trigger = self.event == "moving_obstacle" and self.route.get("spawn_at_trigger", False)
        self.trigger_gate = resolve_trigger_gate(self.route, self.event)
        self.clock = self.last_truth = self.commit = self.epoch = self.nav_epoch = None
        self.approach = self.planned = self.started = self.stopped = self.terminal = None
        self.future = None
        self.start_ack = False
        self.starting_epoch = None
        self.first_finished = False
        self.error = None
        self.finished = False
        self.delay_queue = deque()
        self.pose_queue = SimpleQueue()
        self.recent_poses = deque(maxlen=160)
        self.obstacle_ready = self.event != "moving_obstacle"
        self.obstacle_created = False
        self.obstacle_stable = False
        self.obstacle_rest_since = None
        self.obstacle_phase = None
        self.pose_reset_pending = False
        self.hit = False
        self.camera_meta = deque(maxlen=4)
        self.pre_event_map = None
        self.air_sample = self.air_controller = self.air_hover_epoch = None
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, WORLD + "/dynamic_pose/info", self.on_gz_pose)
        self.obstacle_cmd = self.gz.advertise("/model/" + OBSTACLE + "/cmd_vel", Twist)

        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        qos = qos_profile_sensor_data
        self.map_pub = self.create_publisher(MapEvidenceSnapshot, MAP_RELAY, latched)
        self.depth_pub = self.create_publisher(Image, DEPTH_RELAY, qos)
        self.odom_mm = odom_mismatch(case)
        self.odom_drift_phase = float(np.random.default_rng(int(case.get("seed", 0))).uniform(0.0, 2.0 * math.pi))
        self.odom_mm_logged = False
        self.gt_car_pub = None
        if self.odom_mm:
            self.gt_car_pub = self.create_publisher(PoseStamped, GT_CAR_RELAY, 10)
            self.create_subscription(PoseStamped, GT_CAR_SOURCE, self.on_gt_car, 10)
        self.start_client = self.create_client(Trigger, "/agc/task/start")
        self.flight_ready = {}
        for namespace in ("", "/px4_1"):
            self.create_subscription(
                VehicleStatus, namespace + "/fmu/out/vehicle_status",
                lambda msg, prefix=namespace: self.on_flight_status(prefix, msg), qos)
        for typ, topic, callback, profile in (
            (Clock, "/clock", self.on_clock, qos),
            (SceneResetCommit, "/agc/scenario/reset_commit", self.on_commit, latched),
            (AgcTaskState, "/agc/task/state", self.on_state, latched),
            (GroundNavigationMap, "/agc/map/navigation", self.on_navigation, latched),
            (GroundSafetyStatus, "/agc/ground/safety_status", self.on_safety, latched),
            (MapEvidenceSnapshot, MAP_SOURCE, self.on_map, latched),
            (PerceptionCellMeta, "/agc/map/cell_meta", self.on_camera_meta, latched),
            (Odometry, "/agc/air/odom", self.on_air_odom, qos),
            (String, "/agc/air/active_controller", self.on_air_controller, latched),
            (Int32, "/agc/air/hover_ready_epoch", self.on_air_hover, latched),
            (Image, DEPTH_SOURCE, self.on_depth, qos),
            (PointCloud2, "/agc/car_lidar/points", self.on_lidar, qos),
            (Contacts, CONTACT, self.on_contact, 20),
        ):
            self.create_subscription(typ, topic, callback, profile)

    def write(self, kind, stamp=None, **data):
        self.output.write(json.dumps(dict(kind=kind, t=self.clock if stamp is None else stamp,
                                          epoch=self.epoch, **data), allow_nan=False) + "\n")

    def on_gz_pose(self, msg):
        poses = {p.name: p for p in msg.pose if p.name in ("agc_car", OBSTACLE)}
        if "agc_car" in poses:
            stamp = msg.header.stamp
            car = poses["agc_car"]
            p, q = car.position, car.orientation
            self.pose_queue.put((stamp.sec * NS + stamp.nsec, xy_yaw(car),
                                 xy_yaw(poses[OBSTACLE]) if OBSTACLE in poses else None,
                                 (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))

    def drain_truth(self):
        while not self.pose_queue.empty():
            sample = self.pose_queue.get_nowait()
            t, car, obstacle, _, _ = sample
            if self.last_truth is not None and t <= self.last_truth:
                continue
            self.last_truth = t
            self.recent_poses.append(sample)
            if self.started is None and self.obstacle_created and obstacle is not None and t > (self.commit or 0):
                close = math.dist(obstacle[:2], self.route["obstacle_start"][:2]) < 0.03
                if not close:
                    self.obstacle_rest_since = None
                elif self.obstacle_rest_since is None:
                    self.obstacle_rest_since = t
                elif not self.obstacle_stable and t - self.obstacle_rest_since >= 100_000_000:
                    self.obstacle_stable = True
                    self.write("obstacle_rest", t, measured_xy=obstacle[:2])
                self.obstacle_ready = close
            self.write("truth", t, car=car, obstacle=obstacle)

    def obstacle_request(self, suffix, request):
        ok, result = self.gz.request(WORLD + suffix, request, type(request), Boolean, 400)
        return ok and result.data

    def move_body(self, vx, vy=0.0):
        command = Twist()
        # Model is spawned oriented along obstacle_yaw(route) and gz-sim VelocityControl
        # interprets Twist.linear in the model's body frame (+x along obstacle_direction, +y left).
        command.linear.x = float(vx)
        command.linear.y = float(vy)
        if not self.obstacle_cmd.publish(command):
            self.error = "Gazebo obstacle velocity publish failed"

    def move(self, speed):
        Recorder.move_body(self, speed, 0.0)

    def on_commit(self, msg):
        if self.epoch is not None and msg.epoch_id <= self.epoch:
            return
        self.epoch, self.commit = msg.epoch_id, ns(msg.committed_at)
        self.write("reset", self.commit)
        needs_reposition = self.started is not None
        self.approach = self.planned = self.started = self.stopped = self.terminal = None
        self.obstacle_phase = None
        self.odom_mm_logged = False
        self.delay_queue.clear()
        self.hit = False
        self.camera_meta.clear()
        self.pre_event_map = None
        if self.obstacle_created:
            self.obstacle_rest_since = None
            self.obstacle_stable = False
            self.pose_reset_pending = needs_reposition

    def on_flight_status(self, prefix, msg):
        self.flight_ready[prefix] = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
                                     and msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                                     and not msg.failsafe)

    def on_air_controller(self, msg):
        self.air_controller = msg.data

    def on_air_hover(self, msg):
        self.air_hover_epoch = msg.data

    def on_air_odom(self, msg):
        stamp = ns(msg.header.stamp)
        if self.air_sample is None or stamp - self.air_sample >= 200_000_000:
            self.air_sample = stamp
            self.write("air_readiness", stamp, z_m=finite(msg.pose.pose.position.z),
                       controller=self.air_controller, hover_epoch=self.air_hover_epoch,
                       flight=self.flight_ready)

    def on_state(self, msg):
        t = ns(msg.header.stamp)
        if (self.commit is None or t < self.commit or not self.start_ack
                or self.epoch <= self.starting_epoch):
            return
        if msg.state_name == "GROUND_APPROACH" and self.approach is None:
            self.approach = t
            if self.trigger_gate is None and self.route.get("trigger_after_approach_s") is not None:
                self.planned = t + round(self.route["trigger_after_approach_s"] * NS)
            self.write("approach", t, planned_t=self.planned)
        if msg.state_name in TERMINAL and self.terminal is None:
            self.terminal = t
            self.write("terminal", t, state=msg.state_name, reason=msg.reason_code)

    def on_navigation(self, msg):
        self.nav_epoch = msg.epoch_id if msg.valid else None
        stamp = ns(msg.risk.map.header.stamp)
        self.write("navigation", stamp, map_epoch=msg.epoch_id, valid=msg.valid, mode=msg.sources.mode,
                   camera_valid=msg.sources.cam_valid, lidar_valid=msg.sources.lidar_valid,
                   camera_age_s=finite(msg.sources.cam_age_s), lidar_age_s=finite(msg.sources.lidar_age_s),
                   receipt_t=self.clock)

    def on_safety(self, msg):
        raw, executed = (msg.v_raw, msg.w_raw), (msg.v_out, msg.w_out)
        self.write("safety", ns(msg.header.stamp), state=msg.state, reason=msg.reason, enforce=msg.enforce,
                   raw=list(map(finite, raw)), executed=list(map(finite, executed)),
                   intervened=msg.enforced and math.dist(raw, executed) > 1e-3)

    def on_contact(self, msg):
        if msg.contacts:
            self.write("contact", ns(msg.header.stamp),
                       pairs=[[c.collision1.name, c.collision2.name] for c in msg.contacts])

    def record_forward(self, name, stamp, disposition, **extra):
        self.write("input", source=name, stamp_t=stamp, disposition=disposition,
                   age_s=(self.clock - stamp) / NS if self.clock is not None and stamp else None,
                   **extra)

    def active(self):
        return self.started is not None and self.stopped is None

    def holding_air_prior(self):
        return (self.event == "moving_obstacle" and self.active()
                and self.clock - self.started < self.fault.get("air_hold_s", 0) * NS)

    def on_map(self, msg):
        stamp = ns(msg.geometry.header.stamp)
        if self.epoch is not None and msg.epoch_id != self.epoch:
            return
        extra = {}
        tag = getattr(msg, "obstacle_source", "")
        if tag:
            extra["obstacle_source"] = tag
        if self.active() and self.event == "map_drop":
            self.record_forward("map", stamp, "dropped", **extra)
        elif self.active() and (self.event == "map_delay" or self.holding_air_prior()):
            latency = self.fault.get("delay_s", self.fault.get("map_latency_s", 0))
            # The map's source stamp can be ahead of the latest /clock callback.
            ready_at = max(self.clock, stamp) + round(latency * NS)
            self.delay_queue.append((ready_at, msg))
            self.record_forward("map", stamp, "queued", **extra)
        else:
            self.delay_queue.clear()
            self.map_pub.publish(msg)
            self.record_forward("map", stamp, "forwarded", **extra)

    def on_depth(self, msg):
        stamp = ns(msg.header.stamp)
        if self.commit is not None and stamp < self.commit:
            return
        drop = (self.active() and self.event == "camera_drop") or self.holding_air_prior()
        if not drop:
            self.depth_pub.publish(msg)
        self.record_forward("depth", stamp, "dropped" if drop else "forwarded")

    def on_gt_car(self, msg):
        """Inject smooth body-frame localization bias/drift after GROUND_APPROACH starts."""
        if not self.gt_car_pub:
            return
        stamp_ns = ns(msg.header.stamp)
        if self.approach is None or stamp_ns < self.approach:
            self.gt_car_pub.publish(msg)
            return
        ramp = min(1.0, (stamp_ns - self.approach) / (0.5 * NS))
        out = PoseStamped()
        out.header = msg.header
        x, y, yaw = xy_yaw(msg.pose)
        dx_b, dy_b = self.odom_mm.get("odom_bias_m", [0.0, 0.0])
        dyaw = float(self.odom_mm.get("odom_bias_yaw_rad", 0.0))
        drift = float(self.odom_mm.get("odom_drift_m", 0.0))
        if drift > 0.0:
            t_s = (stamp_ns - self.approach) / NS
            theta = 2.0 * math.pi * 0.25 * t_s + self.odom_drift_phase
            dx_b = dx_b + drift * math.cos(theta)
            dy_b = dy_b + drift * math.sin(theta)
        dx_b *= ramp
        dy_b *= ramp
        dyaw *= ramp
        cs, sn = math.cos(yaw), math.sin(yaw)
        out.pose.position.x = x + cs * dx_b - sn * dy_b
        out.pose.position.y = y + sn * dx_b + cs * dy_b
        out.pose.position.z = msg.pose.position.z
        new_yaw = yaw + dyaw
        out.pose.orientation.x = 0.0
        out.pose.orientation.y = 0.0
        out.pose.orientation.z = math.sin(new_yaw / 2.0)
        out.pose.orientation.w = math.cos(new_yaw / 2.0)
        self.gt_car_pub.publish(out)
        if not self.odom_mm_logged and ramp >= 1.0:
            self.odom_mm_logged = True
            self.write("odom_mismatch_active", stamp_ns, dx_body_m=round(dx_b, 4),
                       dy_body_m=round(dy_b, 4), dyaw_rad=round(dyaw, 4), drift_m=drift)

    def on_lidar(self, msg):
        if self.event != "moving_obstacle" or self.approach is None or self.stopped is not None:
            return
        stamp = ns(msg.header.stamp)
        matching = [item for item in self.recent_poses if item[2] is not None]
        if not matching:
            return
        truth_t, _, obstacle, car_xyz, car_quat = min(matching, key=lambda row: abs(row[0] - stamp))
        if (abs(truth_t - stamp) > 40_000_000
                or msg.header.frame_id != "agc_car/car/lidar_link/lidar3d"):
            return
        moving = self.started is not None and math.dist(obstacle[:2], self.route["obstacle_start"][:2]) > .04
        if self.hit and not moving:
            return
        points = read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        points = points[np.isfinite(points).all(axis=1)]
        # The frame is aligned with car/base_link and mounted at the calibrated 0.57 m.
        points[:, 2] += 0.57
        x, y, z = (Rotation.from_quat(car_quat).apply(points) + car_xyz).T
        hx, hy, hz = (d / 2 for d in self.route["obstacle_size"])
        oz = self.route["obstacle_start"][2]
        cs, sn = math.cos(obstacle[2]), math.sin(obstacle[2])
        dx, dy = x - obstacle[0], y - obstacle[1]
        hits = ((np.abs(cs * dx + sn * dy) <= hx + .06) & (np.abs(-sn * dx + cs * dy) <= hy + .06)
                & (z > max(.15, oz - hz)) & (z <= oz + hz + .06))
        if np.count_nonzero(hits) < 3:
            return
        kind = "lidar_moving_hit" if self.hit else "lidar_hit"
        self.hit = True
        self.write(kind, stamp, truth_t=truth_t, points=int(np.count_nonzero(hits)),
                   moving=moving, air_prior=self.camera_prior(obstacle, stamp, self.pre_event_map),
                   air_held=self.holding_air_prior())

    def on_camera_meta(self, msg):
        if (msg.header.frame_id == "agc_world"
                and msg.width * msg.height == len(msg.evidence_sources) == len(msg.occupancy_ratio)):
            self.camera_meta.append(msg)
            if self.first_finished and self.epoch > self.starting_epoch and self.started is None:
                self.record_repeat_cells(msg)

    def record_repeat_cells(self, msg):
        stamp = ns(msg.header.stamp)
        if stamp <= self.commit or msg.resolution <= 0 or not self.recent_poses:
            return
        truth_t, car, *_ = min(self.recent_poses, key=lambda row: abs(row[0] - stamp))
        if abs(truth_t - stamp) > 40_000_000:
            return
        x, y = car[:2]
        margin = 1.5
        col0 = max(0, math.floor((x - margin - msg.origin_x) / msg.resolution))
        col1 = min(msg.width - 1, math.floor((x + margin - msg.origin_x) / msg.resolution))
        row0 = max(0, math.floor((y - margin - msg.origin_y) / msg.resolution))
        row1 = min(msg.height - 1, math.floor((y + margin - msg.origin_y) / msg.resolution))
        occupied = []
        for row in range(row0, row1 + 1):
            for col in range(col0, col1 + 1):
                index = col + row * msg.width
                if msg.occupancy_ratio[index] > 0:
                    occupied.append([col, row, msg.occupancy_ratio[index], msg.evidence_sources[index]])
        self.write("repeat_map_cells", stamp, truth_t=truth_t, car=car,
                   origin=[msg.origin_x, msg.origin_y], resolution=msg.resolution, occupied=occupied)

    def camera_prior(self, obstacle, stamp, frozen_map=None):
        msg = frozen_map if frozen_map is not None else next(
            (frame for frame in reversed(self.camera_meta) if ns(frame.header.stamp) <= stamp), None)
        if msg is None or msg.resolution <= 0:
            return None
        col = math.floor((obstacle[0] - msg.origin_x) / msg.resolution)
        row = math.floor((obstacle[1] - msg.origin_y) / msg.resolution)
        if not (0 <= col < msg.width and 0 <= row < msg.height):
            return None
        index = col + row * msg.width
        return {"t": ns(msg.header.stamp), "occupied_fraction": msg.occupancy_ratio[index],
                "source_bits": msg.evidence_sources[index]}

    def on_clock(self, msg):
        current = ns(msg.clock)
        if self.clock is not None and current < self.clock:
            self.error = "Gazebo clock moved backwards"
        self.clock = current
        self.drain_truth()
        if self.approach is not None and self.terminal is None:
            self.contact_continuous &= self.count_publishers(CONTACT) > 0
            if self.trigger_gate is not None and self.planned is None and self.recent_poses:
                stamp, car, *_ = self.recent_poses[-1]
                if self.approach <= stamp <= current and gate_reached(self.trigger_gate, car):
                    self.planned = stamp
        if (self.terminal is None and self.planned is not None
                and current >= self.planned and self.started is None):
            self.started = current
            self.write("trigger", planned_t=self.planned, event=self.event)
            if self.event == "moving_obstacle":
                self.pre_event_map = next(
                    (frame for frame in reversed(self.camera_meta) if ns(frame.header.stamp) <= current), None)
                if self.spawn_at_trigger:
                    ack = self.obstacle_request("/create", EntityFactory(sdf=obstacle_sdf(self.route)))
                    self.write("obstacle_entry_request", acknowledged=ack)
                    # A timed-out request may already be queued in Gazebo. Check poses without sending it again.
                    self.obstacle_created = True
                if self.obstacle_created:
                    self.move(self.fault["speed_mps"])
        if self.active():
            self.advance_event()
        if self.first_finished:
            if self.case.get("repeat_for_reset") and self.epoch > self.starting_epoch:
                if self.stopped is not None and (self.terminal is None or self.stopped <= self.terminal):
                    self.write("repeat_complete")
                    self.finished = True
                elif self.terminal is not None and self.last_truth is not None and self.last_truth >= self.terminal:
                    self.error = f"epoch {self.epoch} terminated before the repeated obstacle event completed"
        elif self.terminal is not None and self.last_truth is not None and self.last_truth >= self.terminal:
            self.write("end_receipt", contact_ok=self.contact_positive and self.contact_continuous,
                       trace_ok=self.trace.is_file() and self.trace.stat().st_size > 0)
            self.output.flush()
            self.first_finished = True
            if self.case.get("repeat_for_reset"):
                self.starting_epoch, self.future, self.start_ack = self.epoch, None, False
        # Complete the injected obstacle schedule even if the scored mission ends first.
        if self.first_finished and not self.case.get("repeat_for_reset"):
            self.finished = self.event != "moving_obstacle" or not self.active()

    def advance_event(self):
        if self.event == "moving_obstacle":
            schedule = moving_obstacle_schedule(self.route, self.fault)
            duration = schedule["total_s"]
        else:
            schedule = None
            duration = self.fault.get("duration_s", 0)
        if self.clock >= self.started + round(duration * NS):
            self.stopped = self.clock
            self.delay_queue.clear()
            if self.event == "moving_obstacle":
                self.move_body(0.0, 0.0)
                self.obstacle_phase = "released"
            self.write("release", event=self.event)
        elif self.event == "moving_obstacle" and schedule["mode"] == "lunge":
            elapsed_s = (self.clock - self.started) / NS
            if self.spawn_at_trigger and self.obstacle_created:
                pose = next((item[2] for item in reversed(self.recent_poses) if item[0] >= self.started
                             and item[2] is not None), None)
                if pose is None and self.clock - self.started > 250_000_000:
                    self.error = "Gazebo obstacle entry was not observed in ground truth"
            else:
                pose = None
            if elapsed_s < schedule["lunge_s"]:
                if (self.obstacle_phase != "lunge"
                        or (self.spawn_at_trigger and (pose is None
                            or math.dist(pose[:2], self.route["obstacle_start"][:2]) < 0.01))):
                    self.move_body(self.fault["speed_mps"], 0.0)
                    self.obstacle_phase = "lunge"
            elif elapsed_s < schedule["lunge_s"] + schedule["hold_s"]:
                if self.obstacle_phase != "hold":
                    self.move_body(0.0, 0.0)
                    self.obstacle_phase = "hold"
                    self.write("lunge_stop")
            else:
                if self.obstacle_phase != "exit":
                    vy = math.copysign(schedule["exit_speed_mps"], schedule["exit_lateral_m"])
                    self.move_body(0.0, vy)
                    self.obstacle_phase = "exit"
                    self.write("obstacle_exit", vy_body_mps=vy)
        elif self.spawn_at_trigger and self.obstacle_created:
            pose = next((item[2] for item in reversed(self.recent_poses) if item[0] >= self.started
                         and item[2] is not None), None)
            if pose is None and self.clock - self.started > 250_000_000:
                self.error = "Gazebo obstacle entry was not observed in ground truth"
            elif pose is None or math.dist(pose[:2], self.route["obstacle_start"][:2]) < 0.01:
                self.move(self.fault["speed_mps"])
        while self.delay_queue and self.delay_queue[0][0] <= self.clock:
            _, frame = self.delay_queue.popleft()
            self.map_pub.publish(frame)
            self.record_forward("map", ns(frame.geometry.header.stamp), "delayed")

    def poll_ready(self, stack_ready):
        if (self.event == "moving_obstacle" and not self.spawn_at_trigger
                and self.last_truth is not None and self.commit is not None
                and not self.obstacle_created):
            self.obstacle_created = self.obstacle_request("/create", EntityFactory(sdf=obstacle_sdf(self.route)))
        if self.pose_reset_pending:
            if self.spawn_at_trigger:
                ack = self.obstacle_request("/remove", Entity(name=OBSTACLE, type=Entity.MODEL))
                self.write("obstacle_remove_request", acknowledged=ack)
                self.obstacle_created = self.pose_reset_pending = False
            else:
                self.move(0.0)
                yaw = obstacle_yaw(self.route)
                pose = Pose(name=OBSTACLE)
                pose.position.x, pose.position.y, pose.position.z = self.route["obstacle_start"]
                pose.orientation.z = math.sin(yaw / 2.0)
                pose.orientation.w = math.cos(yaw / 2.0)
                self.pose_reset_pending = not self.obstacle_request("/set_pose", pose)
                if not self.pose_reset_pending:
                    self.write("obstacle_reposition")
        obstacle_ready = self.obstacle_stable if self.obstacle_created else self.obstacle_ready
        if self.spawn_at_trigger:
            # The repeated start triggers the reset; the old obstacle is removed on its commit.
            requesting_repeat = self.first_finished and self.epoch == self.starting_epoch and self.stopped is not None
            obstacle_ready = (not self.obstacle_created and bool(self.recent_poses)
                              and self.recent_poses[-1][0] > (self.commit or 0)
                              and self.recent_poses[-1][2] is None)
            if (not self.obstacle_created and self.commit is not None and self.clock is not None
                    and self.clock - self.commit > 2 * NS and not obstacle_ready):
                self.error = "Gazebo ground truth did not confirm obstacle absence after reset"
            obstacle_ready |= requesting_repeat
        if (self.future is None and self.clock is not None and self.epoch is not None
                and self.nav_epoch == self.epoch and all(stack_ready.values()) and obstacle_ready
                and len(self.flight_ready) == 2 and all(self.flight_ready.values())
                and self.start_client.service_is_ready() and self.count_publishers(CONTACT) > 0):
            self.write("ready", checks=stack_ready, flight=self.flight_ready)
            self.starting_epoch = self.epoch
            self.future = self.start_client.call_async(Trigger.Request())
        if self.future is not None and self.future.done() and not self.start_ack:
            result = self.future.result()
            self.start_ack = result.success
            self.write("start_receipt", ok=result.success, message=result.message)
            if not self.start_ack:
                self.error = f"task start rejected: {result.message}"


def finite(value):
    return value if math.isfinite(value) else None
