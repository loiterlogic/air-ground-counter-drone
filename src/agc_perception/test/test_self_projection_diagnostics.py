# Synthetic RGBD frame: floor, a low obstacle, and a target return.
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import time

from agc_msgs.msg import MapEvidenceSnapshot, ObstacleFootprintArray, TargetTrack, TargetTrackArray
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header, String
from tf_fixtures import PosePublisher


def _render_yard_depth(n, focal, boxes, car, camera):
    axis = (np.arange(n) - (n - 1.0) / 2.0) / focal
    rays = (-axis[:, None], -axis[None, :], -1.0)
    depth = np.full((n, n), camera[2])
    objects = [[bound + car[i % 3] for i, bound in enumerate(box)] for box in boxes]
    objects.append([-15.30, 2.24, 0.0, -14.83, 2.71, 0.36])
    with np.errstate(divide='ignore', invalid='ignore'):
        for box in objects:
            lower = [(box[i] - camera[i]) / rays[i] for i in range(3)]
            upper = [(box[i + 3] - camera[i]) / rays[i] for i in range(3)]
            enter, leave = np.minimum(lower[0], upper[0]), np.maximum(lower[0], upper[0])
            for axis_index in (1, 2):
                enter = np.maximum(enter, np.minimum(lower[axis_index], upper[axis_index]))
                leave = np.minimum(leave, np.maximum(lower[axis_index], upper[axis_index]))
            depth = np.where((enter > 0.0) & (enter <= leave), np.minimum(enter, depth), depth)
    return depth.astype('<f4').tobytes()


def _start_map(binary, tmp_path, prefix, size):
    geometry = tmp_path / 'map.yaml'
    geometry.write_text(f'resolution: 0.5\nsize_x: {size}\nsize_y: {size}\n'
                        f'origin_x: {-size / 2}\norigin_y: {-size / 2}\n')
    config = Path(get_package_prefix('agc_perception')) / 'share/agc_perception/config/perception.yaml'
    remaps = {'geometry_snapshot_topic': 'geometry', 'footprint_topic': 'footprints',
              'self_filter_odom_topic': 'ground', 'cam_info_topic': 'info',
              'evidence_map_topic': 'evidence'}
    params = [arg for key, topic in remaps.items() for arg in ('-p', f'{key}:={prefix}/{topic}')]
    with (tmp_path / 'map.log').open('w') as out:
        return subprocess.Popen(
            [str(binary.with_name('map_adapter')), '--ros-args', '--params-file', str(config),
             '-p', f'map_file:={geometry}', *params],
            stdout=out, stderr=subprocess.STDOUT)


@pytest.mark.parametrize(('height_bias', 'pitch_error', 'yard', 'air_xy_bias'), [
    (0.0, 0.0, False, (0.0, 0.0)),
    (0.9, 0.1, False, (0.0, 0.0)),
    (0.45, 0.01, True, (0.0, 0.320)),
    (0.45, 0.01, True, (0.40, 0.59)),
])
def test_depth_frame_does_not_need_semantics(tmp_path, height_bias, pitch_error, yard, air_xy_bias):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('nadir_depth_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_nadir_depth_{os.getpid()}'
    specs = {
        '/agc/air/nadir/depth': ('depth', Image),
        '/agc/air/nadir/camera_info': ('info', CameraInfo),
        '/agc/air/odom': ('odom', Odometry),
        '/agc/ground/odom': ('ground', Odometry),
        '/agc/targets': ('targets', TargetTrackArray),
    }
    publishers = {name: node.create_publisher(kind, f'{prefix}/{name}', 10)
                  for name, kind in specs.values() if kind is not Odometry}
    publishers['odom'] = PosePublisher(node, f'{prefix}/odom', 'drone/base_link', 10)
    publishers['ground'] = PosePublisher(node, f'{prefix}/ground', 'car/base_link', 10)
    frames, timing, snapshots, evidence = [], [], [], []
    check_target_map = not yard and pitch_error == 0.0
    use_map = yard or check_target_map
    if use_map:
        node.create_subscription(OccupancyGrid, f'{prefix}/evidence', evidence.append, 8)
    if yard:
        node.create_subscription(ObstacleFootprintArray, f'{prefix}/footprints',
                                 lambda _: frames.append(None), qos_profile_sensor_data, raw=True)
        node.create_subscription(String, f'{prefix}/timing',
                                 lambda msg: timing.append(json.loads(msg.data)),
                                 qos_profile_sensor_data)
        node.create_subscription(MapEvidenceSnapshot, f'{prefix}/geometry',
                                 snapshots.append, 8)
    else:
        node.create_subscription(ObstacleFootprintArray, f'{prefix}/footprints', frames.append,
                                 qos_profile_sensor_data)
    remaps = [arg for topic, (name, _) in specs.items() for arg in ('-r', f'{topic}:={prefix}/{name}')]
    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/nadir_projection'
    log = tmp_path / 'nadir.log'
    car_boxes = [[-0.48, -0.286, 0.018, 0.48, 0.286, 0.224]]
    car_boxes.extend([
        [x - 0.178, y - 0.057, -0.12, x + 0.178, y + 0.057, 0.213]
        for x in (-0.256, 0.256) for y in (-0.285, 0.285)
    ])
    box_param = [v for box in car_boxes for v in box]

    def spin(seconds, done=lambda: False):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not done():
            executor.spin_once(timeout_sec=0.01)

    map_proc = _start_map(binary, tmp_path, prefix, 100.0 if yard else 8.0) if use_map else None
    with log.open('w') as output:
        proc = subprocess.Popen([str(binary), '--ros-args', *remaps,
                                 '-r', f'/agc/obstacle_footprints:={prefix}/footprints',
                                 '-r', f'/agc/obstacles:={prefix}/obstacles',
                                 '-r', f'/agc/perception/nadir_timing:={prefix}/timing',
                                 '-p', f'depth_noise_base_m:={0.01 if yard else 0.0}',
                                 '-p', f'depth_noise_ratio:={0.005 if yard else 0.0}',
                                 '-p', f'require_ground_pose:={str(yard).lower()}',
                                 '-p', f'car_visual_boxes:={box_param}'],
                                stdout=output, stderr=subprocess.STDOUT)
        try:
            def ready():
                return all(p.get_subscription_count() for p in publishers.values()) and (
                    not use_map or publishers['info'].get_subscription_count() >= 2)

            spin(6.0, ready)
            assert ready(), ({name: pub.get_subscription_count() for name, pub in publishers.items()},
                             log.read_text())
            n, focal = (640, 268.6) if yard else (64, 55.0)
            center = (n - 1.0) / 2.0
            info = CameraInfo(width=n, height=n)
            info.k = [focal, 0., center, 0., focal, center, 0., 0., 1.]
            stamp = node.get_clock().now().to_msg()
            air = Odometry()
            air.header.stamp, air.header.frame_id = stamp, 'agc_world'
            air.pose.pose.orientation.y = math.sin(pitch_error / 2.0)
            air.pose.pose.orientation.w = math.cos(pitch_error / 2.0)
            air.pose.pose.position.z = 4.0 + height_bias
            car = Odometry(header=Header(stamp=stamp, frame_id='agc_world'))
            car.pose.pose.orientation.w = 1.0
            target = TargetTrack(header=air.header, target_id='target_uav', confidence=1.0)
            target.pose.pose.position.z = 2.0
            if yard:
                air.pose.pose.position.x = -2.60 + air_xy_bias[0]
                air.pose.pose.position.y = -0.60 + air_xy_bias[1]
                air.pose.pose.position.z = 14.0 + height_bias
                yaw = -0.011
                air.pose.pose.orientation.x = -math.sin(yaw / 2.0) * math.sin(pitch_error / 2.0)
                air.pose.pose.orientation.y *= math.cos(yaw / 2.0)
                air.pose.pose.orientation.z = math.sin(yaw / 2.0) * math.cos(pitch_error / 2.0)
                air.pose.pose.orientation.w *= math.cos(yaw / 2.0)
                car.pose.pose.position.x, car.pose.pose.position.y, car.pose.pose.position.z = (
                    -15.0, 1.0, 0.149)
                target.confidence = 0.0
            publishers['info'].publish(info)
            publishers['odom'].publish(air)
            if not yard:
                publishers['ground'].publish(car)
            publishers['targets'].publish(TargetTrackArray(header=air.header, tracks=[target]))
            spin(0.08)
            if yard:
                car_at = (-15.0, 1.0, 0.149)
                data = _render_yard_depth(n, focal, car_boxes, car_at, (-2.60, -0.60, 13.758))
            else:
                depths = [3.758] * (n * n)
                depths[42 * n + 42] = float('nan')
                for row in range(8, 20):
                    for col in range(8, 20):
                        depths[row * n + col] -= 0.3
                for row in range(30, 34):
                    for col in range(30, 34):
                        depths[row * n + col] -= 2.0
                data = struct.pack(f'<{n*n}f', *depths)
            img = Image(header=Header(stamp=stamp, frame_id='agc_world'), width=n, height=n,
                        step=4*n, encoding='32FC1', data=data)
            if yard:
                exposure_delay = Duration(seconds=0.025)

                def feed_stream(seconds, with_ground):
                    started = time.monotonic()
                    next_air = started
                    next_ground = started + 0.013
                    next_depth = started + 0.075
                    while (wall := time.monotonic()) < started + seconds:
                        now = node.get_clock().now()
                        if wall >= next_air:
                            air.header.stamp = now.to_msg()
                            publishers['odom'].publish(air)
                            next_air = wall + 1.0 / 30.0
                        if with_ground and wall >= next_ground:
                            car.header.stamp = now.to_msg()
                            publishers['ground'].publish(car)
                            next_ground = wall + 1.0 / 30.0
                        if wall >= next_depth:
                            publishers['info'].publish(info)
                            img.header.stamp = (now - exposure_delay).to_msg()
                            publishers['depth'].publish(img)
                            next_depth = wall + 0.1
                        executor.spin_once(timeout_sec=0.005)

                feed_stream(0.8, with_ground=False)
                spin(0.25)
                assert not frames, 'nadir published a footprint without a ground pose'
                assert any(item.get('frame_status') == 'missing_ground_pose'
                           and item['car_pose_dt_s'] == -1.0 for item in timing), (
                               timing, log.read_text())

                # No usable depth returns: report why no footprint is published.
                before_reject = len(timing)
                valid_data = img.data
                img.data = bytes(len(valid_data))
                feed_stream(0.8, with_ground=True)
                spin(0.15)
                assert not frames
                assert any(item['frame_status'] == 'ground_fit_failed'
                           for item in timing[before_reject:]), timing
                img.data = valid_data

                first = len(timing)
                first_snapshot = len(snapshots)
                feed_stream(2.4, with_ground=True)
                spin(0.3)
                recovered = timing[first:]
                paired = [item for item in recovered if 0.0 <= item['car_pose_dt_s'] <= 0.15]
                print(f'yard ground-pose pairing: {len(paired)}/{len(recovered)} frames')
                assert len(recovered) >= 10 and len(paired) >= 0.99 * len(recovered), recovered
                assert frames and all(item['self_points'] >= 100 for item in paired[-4:]), paired
                assert snapshots and evidence, (tmp_path / 'map.log').read_text()
                snapshot = snapshots[-1]
                width = snapshot.geometry.info.width
                center_cell = 102 * width + 70
                other_cells = [y * width + x for y in range(105, 107) for x in range(68, 73)]
                assert any(snapshot.geometry.data[i] == 100 for i in other_cells), timing[-1:]
                near = [(x, y, evidence[-1].data[y * 400 + x])
                        for y in range(200, 214) for x in range(133, 146)
                        if evidence[-1].data[y * 400 + x] > 0]
                assert snapshot.geometry.data[center_cell] <= 0, (timing[-1:], near)
                assert all(item['car_registration'] for item in paired[-4:]), paired[-4:]
                # 水平对齐后车头前格 [71, 102] 与车侧细格 (140..141, 206..207) 均为自由，无漂移阴影洞（ADR-0064）。
                front_cell = 102 * width + 71
                side_cell = 103 * width + 70
                assert snapshot.geometry.data[front_cell] == 0, (timing[-1:], snapshot.geometry.data[front_cell], near)
                assert snapshot.geometry.data[side_cell] >= 0, (timing[-1:], snapshot.geometry.data[side_cell], near)
                assert all(
                    evidence[-1].data[y * 400 + x] == 0
                    for y in (206, 207) for x in (140, 141)
                ), (timing[-1:], [evidence[-1].data[y * 400 + x] for y in (206, 207) for x in (140, 141)])
                assert any(
                    frame.geometry.info.width == width and
                    any(frame.geometry.data[i] == 100 for i in other_cells) and
                    (frame.geometry.data[center_cell] == 0 or center_cell in frame.self_occlusion.coarse_indices)
                    for frame in snapshots[first_snapshot:]
                ), (timing[-1:], near)
            else:
                for attempt in range(8):
                    # Each sensor exposure has its own timestamp, even for an unchanged image.
                    stamp = node.get_clock().now().to_msg()
                    air.header.stamp = car.header.stamp = target.header.stamp = img.header.stamp = stamp
                    publishers['info'].publish(info)
                    publishers['odom'].publish(air)
                    publishers['ground'].publish(car)
                    publishers['targets'].publish(TargetTrackArray(header=air.header, tracks=[target]))
                    spin(0.15)
                    prev_n = len(frames)
                    publishers['depth'].publish(img)
                    spin(0.6, lambda: len(frames) > prev_n)
                    # 首拍 Reliable /agc/targets 握手可能晚于 BestEffort depth，确保至少收满两拍
                    if len(frames) >= 2:
                        break
                assert frames, log.read_text()
                frame = frames[-1]
                assert frame.source == 'nadir_depth'
                assert len(frame.points) == len(frame.point_class) == len(frame.point_instance_id)
                assert all(not instance_id for cls, instance_id in
                           zip(frame.point_class, frame.point_instance_id) if cls >= 4)
                assert any(cls == 5 for cls in frame.point_class)
                if pitch_error == 0.0:
                    expected_x = -(42 - center) * 3.758 / focal
                    expected_y = -(43 - center) * 3.758 / focal
                    assert any(cls == 5 and math.hypot(p.x - expected_x, p.y - expected_y) < 0.01
                               for p, cls in zip(frame.points, frame.point_class))
                obstacles = [p for p, cls in zip(frame.points, frame.point_class) if cls < 4]
                assert any(cls == 4 and p.z > 1.5 for p, cls in zip(frame.points, frame.point_class))
                assert obstacles and all(0.28 < p.z < 0.32 for p in obstacles)
                if check_target_map:
                    def feed_target(track, seconds):
                        first = len(evidence)
                        deadline = time.monotonic() + seconds
                        target.confidence = float(track)
                        step = 0
                        while time.monotonic() < deadline:
                            stamp = node.get_clock().now().to_msg()
                            target.header.stamp = air.header.stamp = img.header.stamp = stamp
                            row = (24, 32, 40)[step % 3] if track else 32
                            target.pose.pose.position.x = -(row - center) * 1.758 / focal
                            frame_depth = np.full((n, n), 3.758, dtype='<f4')
                            frame_depth[8:20, 8:20] -= 0.3
                            frame_depth[row-5:row+5, 27:37] -= 2.0
                            img.data = frame_depth.tobytes()
                            publishers['odom'].publish(air)
                            publishers['targets'].publish(TargetTrackArray(
                                header=air.header, tracks=[target]))
                            spin(0.015)
                            publishers['depth'].publish(img)
                            spin(0.085)
                            step += 1
                        return evidence[first:]

                    def occupied_near(grid, x, y, radius):
                        res = grid.info.resolution
                        ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
                        return sum(
                            value == 100 and math.hypot(
                                ox + (index % grid.info.width + 0.5) * res - x,
                                oy + (index // grid.info.width + 0.5) * res - y) <= radius
                            for index, value in enumerate(grid.data))

                    tracked = feed_target(track=True, seconds=2.2)
                    assert len(tracked) >= 3, (tmp_path / 'map.log').read_text()
                    assert any(occupied_near(grid, 1.1, 1.1, 0.6) for grid in tracked)
                    assert all(occupied_near(grid, 0.0, 0.0, 1.2) == 0 for grid in tracked)
                    # Same return without a valid target track must be detectable.
                    assert any(occupied_near(grid, 0.0, 0.0, 0.5)
                               for grid in feed_target(track=False, seconds=2.2))
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            if map_proc:
                map_proc.terminate()
                map_proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
