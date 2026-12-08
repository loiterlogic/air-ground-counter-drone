"""agc_rl 地面 RL 推理节点。
链路位置：`ground_policy_rl → cmd_vel_raw → collision_monitor → 唯一执行口 → ground_drive_relay → GZ…。 见 ADR-0013、ADR-0020。
"""

import json
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from agc_control.qos_profiles import (
    QosEventMonitor,
    control_cmd_qos,
    sensor_stream_qos,
    state_latched_qos,
)
from ament_index_python.packages import get_package_share_directory

from agc_msgs.msg import AgcTaskState, GroundGoalStatus, GroundSafetyStatus, MapSourceStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from agc_rl import interface
from agc_rl import path_consumer
from agc_rl import recovery as recovery_fsm
from agc_rl.policy import load_policy
from agc_rl.trackers import (
    DEFAULT_TRACKER_ID,
    TrackerInput,
    VehicleLimits,
    create_tracker,
    guard_tracker_output,
)


def _yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class GroundPolicyRL(Node):
    def __init__(self):
        super().__init__('ground_policy_rl')

        self.base_frame = self.declare_parameter('base_frame', 'car/base_link').value
        self.tracker_algorithm = str(
            self.declare_parameter('tracker_algorithm', DEFAULT_TRACKER_ID).value or '').strip()
        self.rate_hz = self.declare_parameter('rate_hz', 20.0).value

        self.odom_topic = self.declare_parameter('odom_topic', '/agc/ground/odom').value
        self.scan_topic = self.declare_parameter('scan_topic', '/agc/ground/scan').value
        self.goal_topic = self.declare_parameter('goal_topic', '/agc/ground/goal').value
        self.state_topic = self.declare_parameter('state_topic', '/agc/task/state').value
        self.cmd_raw_topic = self.declare_parameter(
            'cmd_raw_topic', '/agc/ground/cmd_vel_raw').value

        self.num_sectors = int(self.declare_parameter('num_sectors', 12).value)
        self.lidar_max_range = self.declare_parameter('lidar_max_range', 10.0).value
        self.pose_norm_m = self.declare_parameter('pose_norm_m', 10.0).value
        self.track_norm_m = self.declare_parameter('track_norm_m', 5.0).value

        # 策略加载路径（config/*.yaml 单一注入；config 给文件名，节点在
        # `agc_rl/policies/` 下解析为绝对路径；空则用内置默认确定性策略。
        self.policy_algorithm = str(
            self.declare_parameter('policy_algorithm', '').value or '').strip()
        self.policy_file = self.declare_parameter('policy_file', '').value

        # action → cmd_vel 映射参数（`interface.action_to_twist`）
        self.control = {
            'reference_speed': self.declare_parameter('control.reference_speed', 1.0).value,
            'fast_speed': self.declare_parameter('control.fast_speed', 1.3).value,
            'min_offset': self.declare_parameter('control.min_offset', 0.3).value,
            'max_offset': self.declare_parameter('control.max_offset', 0.65).value,
            'k_heading': self.declare_parameter('control.k_heading', 1.5).value,
            'k_lateral': self.declare_parameter('control.k_lateral', 0.8).value,
            'max_yaw_rate': self.declare_parameter('control.max_yaw_rate', 1.0).value,
            # 净空参考值（**米**，与车前净空同量纲）； 量纲一致化，动作强度与 lidar_max_range 解耦。
            'clearance_ref_m': self.declare_parameter('control.clearance_ref_m', 1.0).value,
        }

        # 路径跟踪律的**动力学配额**（时间参数化用）：与 `/agc/ground/path` 无关，
        # 剖面在消费端按路径几何现算，不改消息 ABI（ADR-0048 (n)）。
        # 航向 / 横向增益复用 `control.k_heading` / `control.k_lateral`（同一物理量，不重复声明）。
        self.tracking = {
            'v_max': self.declare_parameter('tracking.v_max', 1.5).value,
            'w_max': self.declare_parameter('tracking.w_max', 2.0).value,
            'a_acc': self.declare_parameter('tracking.a_acc', 0.8).value,
            'a_brake': self.declare_parameter('tracking.a_brake', 1.0).value,
            'a_lat': self.declare_parameter('tracking.a_lat', 1.0).value,
            'w_acc': self.declare_parameter('tracking.w_acc', 2.0).value,
            'reacquire_heading_rad': self.declare_parameter(
                'tracking.reacquire_heading_rad', 0.35).value,
            'k_x': self.declare_parameter('tracking.k_x', 1.0).value,
            'k_y': self.declare_parameter('tracking.k_y', 1.0).value,
            # 曲率估计窗口（m）：与规划器 `smoothing_window_m` 同值，避免把
            # 接缝/换路处的单点航向台阶读成超出转向能力的曲率（ADR-0056）。
            'curvature_window_m': self.declare_parameter(
                'tracking.curvature_window_m', 0.0).value,
            # 原地旋转相位（ADR-0056）：对准死区与"车停在旋转点上"的弧长窗口。
            'rotation_deadband_rad': self.declare_parameter(
                'tracking.rotation_deadband_rad', 0.05).value,
            'rotation_window_m': self.declare_parameter(
                'tracking.rotation_window_m', 0.3).value,
            'k_theta': self.control['k_heading'],
            'k_lateral': self.control['k_lateral'],
        }
        self.vehicle_limits = VehicleLimits(
            v_max=float(self.tracking['v_max']),
            w_max=float(self.tracking['w_max']),
            a_acc=float(self.tracking['a_acc']),
            a_brake=float(self.tracking['a_brake']),
            a_lat=float(self.tracking['a_lat']),
            w_acc=float(self.tracking['w_acc']),
        )
        self.tracker = create_tracker(self.tracker_algorithm, self.tracking)

        # 四类必需输入的**独立寿命**（秒，由 config 单一注入）。到达时刻按
        # **单调时钟**记（与 同口径：不受 ROS 时钟冻结 / 回拨影响）。
        self.timeouts = {
            'task_auth': self.declare_parameter('input_timeout.task_auth_s', 2.0).value,
            'odom': self.declare_parameter('input_timeout.odom_s', 0.5).value,
            'goal': self.declare_parameter('input_timeout.goal_s', 2.0).value,
            'scan': self.declare_parameter('input_timeout.scan_s', 0.5).value,
            'safety': self.declare_parameter('input_timeout.safety_s', 1.0).value,
        }

        # 路径消费（ADR-0013/0109）：**确定性占位消费者**，路径不进入 obs。
        # path_enabled=False → 行为与既有版本完全一致（纯 goal 参考），用于对照与回退；
        # path_enabled=True → 路径成为**必要输入**：质量门任一不过即零速，绝不 goal-only 兜底。
        self.path_enabled = bool(self.declare_parameter('path.enabled', True).value)
        self.path_topic = self.declare_parameter(
            'path.topic', '/agc/ground/path').value
        self.path_frame = self.declare_parameter('path.frame_id', 'agc_world').value
        self.path_max_age_s = self.declare_parameter('path.max_age_s', 9.0).value
        self.path_lookahead_m = self.declare_parameter('path.lookahead_m', 1.0).value
        # 最近点搜索的弧长窗口（ADR-0013 的限界语义）。**默认有限界**：
        # 发布侧在车位位移 > replan_displacement_m(1.0 m) 时重发路径，故车距路径起点可达 ~1.0 m；
        # 叠加前视 lookahead_m(1.0 m) -> 2.0 m 覆盖“起点到前视点”的完整相关段。
        # `<= 0` 表示显式不限界，**仅供测试对照**（折返路径会选到后段，不用于生产）。
        self.path_search_m = self.declare_parameter(
            'path.search_dist_m', self.path_lookahead_m * 2.0).value
        self.path_goal_tol_m = self.declare_parameter('path.goal_tol_m', 0.3).value
        self.path_goal_consistency_m = self.declare_parameter(
            'path.goal_consistency_m', 1.0).value
        # 接近模式（ADR-0013 修订）：末端允许离 goal 多远仍算"朝目标推进"。
        # 0 = 关闭（旧行为：末端必须 ≤ goal_consistency_m）。目标机在高空飞越障碍区时
        # 目标正下方不可通行，规划器只能推到最近的可通行节点，必须允许"接近未到达"。
        self.path_approach_allow_m = self.declare_parameter(
            'path.approach_allow_m', 0.0).value
        # 逐拍**寿命限速**：要求 `v·τ + v²/(2a) + margin ≤ A − age`（见 `path_consumer.
        # path_life_speed_limit`）。`max_age_s` 是上限，不是"可以盲走这么久"；
        # 换路提交前旧路一直在老化，到截止时若还按 v_max 跑，就等于把换路变成急停。
        self.path_life_react_s = float(
            self.declare_parameter('path.life_react_s', 0.2341).value)
        self.path_life_brake_accel = float(
            self.declare_parameter('path.life_brake_accel_mps2', 1.0).value)
        self.path_life_margin_m = float(
            self.declare_parameter('path.life_margin_m', 0.20).value)
        # 领航点版本绑定（ADR-0013 修订）：路径绑定**接收时**的领航点，不逐拍拿实时
        # 目标 XY 比对 —— 移动目标每拍都变，那样等于每拍都可能判不一致。
        self.goal_info_topic = self.declare_parameter(
            'goal_info_topic', '/agc/ground/goal_info').value

        # 卡死检测 / 恢复 FSM（ADR-0054）：纯逻辑在 `recovery.py`，这里只注入数值与接线。
        # 恢复动作仍只经既有 `cmd_vel_raw → safety → 唯一执行口`，不新增第二速度发布者。
        self.recovery_enabled = bool(self.declare_parameter('recovery.enabled', True).value)
        self.recovery_safety_enforce = self.declare_parameter(
            'recovery.safety_enforce', True).value
        # 与 `path.goal_tol_m` 同量级：早先在这里取 1.0 m 会让车比原行为早停 0.7 m。
        self.recovery_goal_reach_m = float(
            self.declare_parameter('recovery.goal_reach_m', 0.3).value)
        self.safety_topic = self.declare_parameter(
            'safety_status_topic', '/agc/ground/safety_status').value
        self.replan_request_topic = self.declare_parameter(
            'replan_request_topic', '/agc/ground/replan_request').value
        self.recovery_status_topic = self.declare_parameter(
            'recovery_status_topic', '/agc/ground/recovery_status').value
        self.recovery_status_rate_hz = float(
            self.declare_parameter('recovery.status_rate_hz', 5.0).value)
        try:
            self.recovery_params = recovery_fsm.RecoveryParams(
                window_s=self.declare_parameter('recovery.window_s', 4.0).value,
                progress_translation_m=self.declare_parameter(
                    'recovery.progress_translation_m', 0.10).value,
                progress_rotation_rad=self.declare_parameter(
                    'recovery.progress_rotation_rad', 0.15).value,
                cmd_v_eps=self.declare_parameter('recovery.cmd_v_eps', 0.05).value,
                cmd_w_eps=self.declare_parameter('recovery.cmd_w_eps', 0.10).value,
                replan_wait_s=self.declare_parameter('recovery.replan_wait_s', 2.0).value,
                align_enabled=bool(self.declare_parameter(
                    'recovery.align_enabled', False).value),
                align_max_rad=self.declare_parameter('recovery.align_max_rad', 0.6).value,
                align_yaw_rate_max=self.declare_parameter(
                    'recovery.align_yaw_rate_max', 0.4).value,
                align_timeout_s=self.declare_parameter(
                    'recovery.align_timeout_s', 2.5).value,
                align_deadband_rad=self.declare_parameter(
                    'recovery.align_deadband_rad', 0.15).value,
                decay_speed_mps=self.declare_parameter(
                    'recovery.decay_speed_mps', 0.08).value,
                verify_s=self.declare_parameter('recovery.verify_s', 2.0).value,
                cooldown_s=self.declare_parameter('recovery.cooldown_s', 1.0).value,
                max_attempts=int(self.declare_parameter(
                    'recovery.max_attempts', 2).value),
                total_budget_s=self.declare_parameter(
                    'recovery.total_budget_s', 20.0).value,
                path_end_replan_s=self.declare_parameter(
                    'recovery.path_end_replan_s', 2.0).value,
                yaw_flip_rad=self.declare_parameter('recovery.yaw_flip_rad', 0.05).value)
        except (TypeError, ValueError) as ex:
            # 参数非法 → 禁用恢复动作（只保留零速与诊断），启动不因一个数值崩溃。
            self.get_logger().error('恢复参数非法：%s → 恢复 FSM 禁用' % ex)
            self.recovery_enabled = False
            self.recovery_params = recovery_fsm.RecoveryParams()

        policy_path = ''
        if self.policy_file:
            policy_path = os.path.join(
                get_package_share_directory('agc_rl'), 'policies', self.policy_file)
        self.policy = load_policy(policy_path, algorithm=self.policy_algorithm)
        self.get_logger().info(
            "agc_rl 推理节点：policy=%s tracker=%s path='%s' obs_dim=%d n_actions=%d"
            % (self.policy.name, self.tracker.name, policy_path,
               interface.obs_dim(self.num_sectors), interface.N_ACTIONS))

        self.qos_monitor = QosEventMonitor(self)
        sensor_qos = sensor_stream_qos()
        cmd_qos = control_cmd_qos()
        latched_qos = state_latched_qos()

        self.pub = self.create_publisher(
            TwistStamped, self.cmd_raw_topic, cmd_qos,
            event_callbacks=self.qos_monitor.pub_callbacks(self.cmd_raw_topic))
        # 非命令型诊断：恢复状态（StateLatchedQoS，晚订阅也能看到最近一拍）。
        self.recovery_status_pub = self.create_publisher(
            String, self.recovery_status_topic, latched_qos,
            event_callbacks=self.qos_monitor.pub_callbacks(self.recovery_status_topic))
        # 非命令型请求：当前位姿重算（planner 只把它当成一次重规划触发，不承载速度语义）。
        self.replan_request_pub = self.create_publisher(
            String, self.replan_request_topic, cmd_qos,
            event_callbacks=self.qos_monitor.pub_callbacks(self.replan_request_topic))
        if self.recovery_safety_enforce:
            self.create_subscription(
                GroundSafetyStatus, self.safety_topic, self._on_safety_status, latched_qos,
                event_callbacks=self.qos_monitor.sub_callbacks(self.safety_topic))
        self.create_subscription(
            Odometry, self.odom_topic, self._on_odom, sensor_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(self.odom_topic))
        self.create_subscription(
            LaserScan, self.scan_topic, self._on_scan, sensor_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(self.scan_topic))
        self.create_subscription(
            PoseStamped, self.goal_topic, self._on_goal, cmd_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(self.goal_topic))
        # 领航点伴随诊断（StateLatchedQoS）：只取 `rev=` 作为**路径绑定**的版本号。
        self._map_source_status = None
        self._prev_source_mode = None
        self._goal_info_valid = False
        self._goal_info_rx = None
        self.create_subscription(
            GroundGoalStatus, self.goal_info_topic, self._on_goal_info, latched_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(self.goal_info_topic))
        self.create_subscription(
            MapSourceStatus, '/agc/map/source_status',
            self._on_map_source_status, latched_qos,
            event_callbacks=self.qos_monitor.sub_callbacks('/agc/map/source_status'))
        self.create_subscription(
            AgcTaskState, self.state_topic, self._on_state, latched_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(self.state_topic))
        if self.path_enabled:
            # ControlCmdQoS（depth=1 + VOLATILE + RELIABLE）：路径是"最新整体替换"语义，不排队重放旧路径。
            self.create_subscription(
                Path, self.path_topic, self._on_path, cmd_qos,
                event_callbacks=self.qos_monitor.sub_callbacks(self.path_topic))

        self.x = self.y = self.yaw = 0.0
        self.goal_x = self.goal_y = 0.0
        self.state = AgcTaskState.IDLE
        self.sectors = [1.0] * self.num_sectors
        self.scan_valid = False
        self.last_action = 0
        # 各输入的**到达时刻**（ROS 仿真时钟域）；`None` = 从未收到（独立寿命）。
        self._last_clock_s = None
        self._t_odom = None
        self._t_goal = None
        self._t_state = None
        self._t_scan = None
        # 路径：`None` = 当前无可用路径（收到又失效时会被清成 None，不保留旧值）
        self.path = None
        self._path_ever = False
        self._path_reject_reason = path_consumer.NEVER_RECEIVED
        self._last_gate_log = ''
        # 跟踪进度（弧长）：只增不减，收到新路径时清零。它把最近点搜索窗锁在车附近，
        # 避免车走出窗口后参考点留在车后（`k_x` 会把车刹停）。
        self._path_progress_s = 0.0
        # 路径**接收时**绑定的领航点版本与位置；换路只由新路径携带的新版本决定。
        self._goal_rev = None
        self._path_recv_rev = None
        self._path_recv_pilot = None
        # 未知目标绕障前沿证明：(path_stamp_ns, goal_x, goal_y)，由 planner_status 签发。
        self._frontier_detour_cert = None

        # 恢复 FSM 的观测：安全层档位（非命令输入）、odom 体速、episode 边界。
        self.odom_v = 0.0
        self.odom_w = 0.0
        self._last_tracker_fault = ''
        self._safety_state = None
        self._t_safety = None
        self._episode_changed = False
        self._last_status_s = None
        self._last_status_key = ''
        self._fsm = None
        if self.recovery_enabled:
            self._fsm = recovery_fsm.RecoveryFsm(
                self.recovery_params, safety_enforce=self.recovery_safety_enforce)
        if self._fsm is None:
            self._publish_recovery_status(None, None)

        trace_path = os.environ.get('AGC_GROUND_TRACKING_TRACE_PATH')
        self._tracking_trace = open(trace_path, 'x', buffering=1) if trace_path else None
        if self.path_enabled or self._tracking_trace is not None:
            self.create_subscription(
                String, '/agc/ground/planner_status', self._on_planner_status, latched_qos)
        if self._tracking_trace is not None:
            self._trace_tracking(
                'config', tracker=self.tracker.name, policy=self.policy.name,
                max_path_age_s=self.path_max_age_s, life_react_s=self.path_life_react_s,
                life_brake_accel=self.path_life_brake_accel, life_margin_m=self.path_life_margin_m)
        self.timer = self.create_timer(1.0 / max(self.rate_hz, 1e-3), self._tick)

    def _trace_tracking(self, kind, *, stamp_ns=None, **evidence):
        if self._tracking_trace is not None:
            if stamp_ns is None:
                stamp_ns = self.get_clock().now().nanoseconds
            self._tracking_trace.write(json.dumps(
                {'kind': kind, 'stamp_ns': stamp_ns, **evidence}) + '\n')

    def _on_planner_status(self, msg):
        if self._tracking_trace is not None:
            self._trace_tracking('planner_status', status=msg.data)
        try:
            payload = json.loads(msg.data)
        except Exception:                                    # noqa: BLE001 - 非法诊断忽略
            return
        if not isinstance(payload, dict) or not payload.get('success'):
            return
        if payload.get('frontier_detour'):
            stamp_ns = payload.get('path_stamp_ns')
            gx = payload.get('goal_x')
            gy = payload.get('goal_y')
            if (isinstance(stamp_ns, int) and stamp_ns > 0
                    and isinstance(gx, (int, float)) and isinstance(gy, (int, float))
                    and math.isfinite(gx) and math.isfinite(gy)):
                self._frontier_detour_cert = (stamp_ns, float(gx), float(gy))
        else:
            self._frontier_detour_cert = None

    def destroy_node(self):
        if self._tracking_trace is not None:
            self._tracking_trace.close()
        return super().destroy_node()

    def _clock_now_s(self):
        """统一节点 ROS 时钟（秒）；检测到时钟回退时自动清理陈旧到达时刻与路径缓存。"""
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self._last_clock_s is not None and now_s < self._last_clock_s:
            self.get_logger().warn(
                f'detected ROS clock jump backward ({self._last_clock_s:.3f}s -> {now_s:.3f}s); '
                'clearing stale input timestamps and path cache')
            self._t_odom = None
            self._t_scan = None
            self._t_goal = None
            self._goal_info_rx = None
            self._t_state = None
            self._t_safety = None
            self._last_status_s = None
            self.path = None
            self._frontier_detour_cert = None
            self._episode_changed = True
            self.tracker.reset('clock_jump')
        self._last_clock_s = now_s
        return now_s

    def _on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = _yaw_from_quat(msg.pose.pose.orientation)
        self.odom_v = float(msg.twist.twist.linear.x)   # 体速（差速车只有 x 有意义）
        self.odom_w = float(msg.twist.twist.angular.z)
        self._t_odom = self._clock_now_s()

    def _on_scan(self, msg):
        ranges = list(msg.ranges)
        angles = [msg.angle_min + i * msg.angle_increment for i in range(len(ranges))]
        self.sectors = interface.sectors_from_angles(
            angles, ranges, self.num_sectors, self.lidar_max_range)
        # 全 NaN / 非法读数 → 该扫描**无效**（不得据以判「无遮挡」）
        self.scan_valid = interface.scan_has_valid_reading(ranges)
        self._t_scan = self._clock_now_s()

    def _on_goal(self, msg):
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        self._t_goal = self._clock_now_s()

    def _on_goal_info(self, msg):
        self._clock_now_s()
        supported = msg.schema_version == GroundGoalStatus.VERSION
        self._goal_rev = msg.revision if supported else None
        self._goal_info_valid = supported and msg.valid
        self._goal_info_rx = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_map_source_status(self, msg):
        prev = self._prev_source_mode
        self._map_source_status = msg
        self._prev_source_mode = msg.mode
        if (prev is not None and prev != MapSourceStatus.FULL
                and msg.mode == MapSourceStatus.FULL
                and self._fsm is not None and self._fsm.clear_degraded_latch()):
            self.get_logger().info('感知恢复 FULL：释放降级期间触发的恢复锁存')

    def _perception_degraded(self):
        status = self._map_source_status
        return status is not None and status.mode != MapSourceStatus.FULL

    def _lidar_only(self):
        status = self._map_source_status
        if status is None or status.mode != MapSourceStatus.LIDAR_ONLY or not status.lidar_valid:
            return False
        stamp = status.header.stamp
        age = self.get_clock().now().nanoseconds * 1e-9 - (stamp.sec + stamp.nanosec * 1e-9)
        return status.header.frame_id == 'agc_world' and 0.0 <= age <= 1.0

    def _on_state(self, msg):
        # 进入 `GROUND_APPROACH` 视为新 episode：恢复动作/锁存与跟踪器内部状态必须清空。
        if msg.state == AgcTaskState.GROUND_APPROACH and self.state != AgcTaskState.GROUND_APPROACH:
            self._episode_changed = True
            self.tracker.reset('episode')
        self.state = msg.state
        self._t_state = self._clock_now_s()

    def _on_safety_status(self, msg):
        """读取执行模式的安全档位，用于恢复归因与对准门控。"""
        if msg.schema_version == GroundSafetyStatus.VERSION:
            prev = self._safety_state
            self._safety_state = msg.state
            self._t_safety = self._clock_now_s()
            if (msg.state in ('PASS', 'SLOW')
                    and self._fsm is not None
                    and self._fsm.clear_safety_stop_latch()):
                self.get_logger().info(
                    '安全层恢复通行（%s → %s）：释放安全拦停锁存' % (prev, msg.state))

    def _on_path(self, msg):
        """收到新路径：**整体替换**，并立刻做一次质量门判定。

 无效路径**不保留**：缓存清空后按"无路径"处理（持续零速），
 以免出现"最后一条能用的路径继续驱动"（ADR-0013 明令禁止）。
        """
        self._path_ever = True
        gate = self._gate(msg)
        if gate.ok:
            self.path = msg
            self._path_reject_reason = ''
            # 绑定**接收时**的领航点版本：此后目标再移动只影响下一次重规划，
            # 不使这条已提交路径失效（否则移动目标下每拍都可能判不一致）。
            self._path_recv_rev = self._goal_rev
            self._path_recv_pilot = (self.goal_x, self.goal_y)
            self._path_progress_s = 0.0
            self.tracker.on_path_changed(self._path_id(), msg)
        else:
            self.path = None
            self._path_reject_reason = gate.reason
            self.tracker.reset('path_rejected')
        self._log_gate(gate.reason)
        if self._tracking_trace is not None:
            stamp = msg.header.stamp
            self._trace_tracking(
                'path', path_id='%d.%09d' % (stamp.sec, stamp.nanosec),
                accepted=gate.ok, reason=gate.reason, goal_rev=self._goal_rev,
                robot_pose=(self.x, self.y, self.yaw),
                points=[(p.pose.position.x, p.pose.position.y, _yaw_from_quat(p.pose.orientation))
                        for p in msg.poses])

    def _path_age_s(self, msg):
        """源 stamp 与**本节点 ROS 时钟当前值**之差（秒）。

        用同一时钟相减，所以"重新打 now()"无法伪造新鲜；仿真 reset 导致 stamp 在未来
 （age<0）时由质量门判为不可信。ROS 时钟不可用 / stamp 为 0 时返回 None。
        """
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            return None
        try:
            now_msg = self.get_clock().now()
        except Exception:                                    # noqa: BLE001 - 时钟不可用即不可算
            return None
        return (now_msg - rclpy.time.Time.from_msg(stamp)).nanoseconds / 1e9

    def _gate(self, msg=None):
        """对当前路径跑五类质量门（`msg` 给定时用它的 age，否则用缓存路径的 age）。"""
        target = msg if msg is not None else self.path
        age = self._path_age_s(target) if target is not None else None
        return path_consumer.check_path_gate(
            target, self.path_frame, age, self.path_max_age_s, self._path_ever)

    def _log_gate(self, reason):
        """拒绝原因变化时才打日志，避免 20 Hz 刷屏；原因本身即证据。"""
        shown = reason if reason else 'ok'
        if shown != self._last_gate_log:
            if reason:
                self.get_logger().warn(
                    'G2 路径质量门拒绝：%s（%s）→ 持续零速'
                    % (reason, path_consumer.REASON_TEXT.get(reason, '')))
            else:
                self.get_logger().info('G2 路径质量门通过')
            self._last_gate_log = shown

    def _publish(self, v, w, **evidence):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = self.base_frame
        cmd.twist.linear.x = float(v)
        cmd.twist.angular.z = float(w)
        self.pub.publish(cmd)
        if self._tracking_trace is not None:
            stamp = cmd.header.stamp
            self._trace_tracking(
                'command', stamp_ns=stamp.sec * 10**9 + stamp.nanosec,
                path_id=self._path_id(), robot_pose=(self.x, self.y, self.yaw),
                body_twist=(self.odom_v, self.odom_w), output=(v, w), **evidence)

    def _fresh(self, t_arrival, limit_s):
        """到达时刻（ROS 仿真时钟域）是否在寿命内；`None` 或负年龄恒为 False。"""
        now_s = self._clock_now_s()
        if t_arrival is None:
            return False
        age = now_s - t_arrival
        return 0.0 <= age <= limit_s

    def _authorized(self):
        """任务授权有效：`GROUND_APPROACH` 且状态消息在授权寿命内。"""
        return (self.state == AgcTaskState.GROUND_APPROACH
                and self._fresh(self._t_state, self.timeouts['task_auth']))

    def _stop(self, reason):
        self.last_action = 0
        self._publish(0.0, 0.0, stop_reason=reason)

    def _path_ready(self):
        """校验路径质量门与领航点绑定；通过返回 path_age_s，否则返回 None。"""
        if self.path is None:
            return None
        gate = self._gate()
        if not gate.ok:
            # 过期是随时间演化的，故逐拍复查；失效即清缓存，不留旧路径。
            self.path = None
            self._path_reject_reason = gate.reason
            self.tracker.reset('path_gate_failed')
            self._log_gate(gate.reason)
            return None
        lidar_only = self._lidar_only()
        now_s = self._clock_now_s()
        if lidar_only and (not self._goal_info_valid or self._goal_info_rx is None or
                           not (0.0 <= now_s - self._goal_info_rx <= 3.0) or
                           self._path_recv_rev is None or self._path_recv_pilot is None):
            self._path_reject_reason = 'goal_info_invalid'
            return None
        allow = float('inf') if lidar_only else self.path_approach_allow_m
        allow_detour = path_consumer.frontier_detour_certified(
            self._frontier_detour_cert, self.path, self._path_recv_pilot,
            self.path_goal_consistency_m, self.path_goal_tol_m)
        if not path_consumer.pilot_binding_ok(
                self._path_recv_rev, self._path_recv_pilot, self.path,
                self.path_goal_consistency_m, allow, allow_detour=allow_detour):
            self._path_reject_reason = 'goal_mismatch'
            self._log_gate('goal_mismatch')
            return None
        return self._path_age_s(self.path)

    # ------------------------------------------------------------ 恢复 FSM 接线
    def _sim_now(self):
        """仿真时间（秒）。暂停时不变 → 动作阶段不会在暂停期间推进。"""
        try:
            ns = self.get_clock().now().nanoseconds
        except Exception:                                    # noqa: BLE001 - 时钟不可用
            return None
        return (ns / 1e9) if ns > 0 else None

    def _path_id(self):
        """当前路径版本（header stamp），用于「请求重算后是否来了新路」的判定。"""
        if self.path is None:
            return ''
        stamp = self.path.header.stamp
        return '%d.%09d' % (stamp.sec, stamp.nanosec)

    def _fresh_safety_state(self):
        """安全档位只在执行模式且消息新鲜时可用。"""
        if self._t_safety is None or not self._fresh(self._t_safety, self.timeouts['safety']):
            return None
        return self._safety_state

    def _fsm_step(self, authorized=True, trusted=True, at_goal=False, path_end=False,
                  cmd_v=0.0, cmd_w=0.0, heading_err=0.0):
        """跑一拍状态机并发布诊断；返回 decision（禁用/无时钟时为 None）。"""
        if self._fsm is None:
            return None
        episode = self._episode_changed
        self._episode_changed = False
        inp = recovery_fsm.RecoveryInput(
            now_s=self._sim_now(), authorized=authorized, inputs_trusted=trusted,
            at_goal=at_goal, path_end=path_end, cmd_v=cmd_v, cmd_w=cmd_w,
            odom_xy=(self.x, self.y), odom_yaw=self.yaw, body_speed_mps=self.odom_v,
            safety_state=self._fresh_safety_state(), heading_err=heading_err,
            path_id=self._path_id(), episode_changed=episode,
            degraded_perception=self._perception_degraded())
        dec = self._fsm.step(inp)
        self._publish_recovery_status(dec, inp)
        return dec

    def _request_replan(self, dec):
        """非命令型请求：让规划器从**当前真实位姿**重算一次（不锚定）。"""
        msg = String()
        msg.data = json.dumps({
            'reason': 'recovery',
            'state': dec.state,
            'classification': dec.classification,
            'attempts': dec.attempts,
            'state_s': None if self._sim_now() is None else round(self._sim_now(), 3),
        })
        self.replan_request_pub.publish(msg)
        self.get_logger().warn(
            '恢复：请求当前位姿重算（%s / 第 %d 次）' % (dec.classification, dec.attempts))

    def _publish_recovery_status(self, dec, inp):
        """恢复诊断：非命令型 JSON（transient_local）。限频但与状态变化同拍。"""
        now = self._sim_now()
        payload = {
            'enabled': self._fsm is not None,
            'safety_enforce': self.recovery_safety_enforce,
            'tracker_algorithm': self.tracker.name,
            'policy_algorithm': self.policy.name,
        }
        if self._last_tracker_fault:
            payload['tracker_fault'] = self._last_tracker_fault
        if dec is not None:
            payload.update(dec.as_dict())
            payload.update({
                'safety_state': None if inp is None else inp.safety_state,
                'cmd_v': None if inp is None else round(float(inp.cmd_v), 4),
                'cmd_w': None if inp is None else round(float(inp.cmd_w), 4),
                'heading_err': None if inp is None else round(float(inp.heading_err), 4),
                'authorized': None if inp is None else bool(inp.authorized),
                'inputs_trusted': None if inp is None else bool(inp.inputs_trusted),
                'at_goal': None if inp is None else bool(inp.at_goal),
                'path_end': None if inp is None else bool(inp.path_end),
                'odom_speed_mps': round(self.odom_v, 4),
            })
            key = '%s/%s/%s' % (dec.state, dec.classification, dec.action)
        else:
            payload['state'] = 'DISABLED'
            payload['classification'] = 'disabled'
            key = 'DISABLED'
        if now is None:
            return
        changed = key != self._last_status_key
        due = (self._last_status_s is None
               or now - self._last_status_s >= 1.0 / max(self.recovery_status_rate_hz, 1e-3))
        if not changed and not due:
            return
        payload['sim_s'] = round(now, 3)
        msg = String()
        msg.data = json.dumps(payload, sort_keys=True)
        self.recovery_status_pub.publish(msg)
        self._last_status_key = key
        self._last_status_s = now

    def _apply_recovery(self, dec, v, w):
        """把动作意图换算成既有 cmd_vel_raw（唯一速度出口不变）。"""
        if dec is None:
            return v, w
        if dec.action == recovery_fsm.ACTION_STOP:
            return 0.0, 0.0
        if dec.action == recovery_fsm.ACTION_REPLAN:
            if dec.replan_request:
                self._request_replan(dec)
            return 0.0, 0.0
        if dec.action == recovery_fsm.ACTION_ALIGN:
            return 0.0, float(dec.align_w)
        return v, w

    def _tick(self):
        # task 授权 / odom / goal / scan 各自**独立寿命与无效语义**；
        # 任一必需输入过期 / 无效 → 输出零速（不延续旧状态）。
        # `path.enabled` 时路径也是**必要输入**——启动从未收到路径即持续零速，
        # 不依赖安全层兜底（ADR-0013、 出口 ③①）。
        # 卡死状态的优先级按 ADR-0054 固定：输入失效 → 安全/目标/路径事实 → 恢复动作。
        if not self._authorized():
            self._fsm_step(authorized=False, trusted=False)
            self._stop('task_unauthorized')
            return
        if not self._fresh(self._t_odom, self.timeouts['odom']):
            self._fsm_step(trusted=False)
            self._stop('odom_stale')
            return
        if not self._fresh(self._t_goal, self.timeouts['goal']):
            self._fsm_step(trusted=False)
            self._stop('goal_stale')
            return
        if not (self.scan_valid and self._fresh(self._t_scan, self.timeouts['scan'])):
            self._fsm_step(trusted=False)
            self._stop('scan_invalid_or_stale')
            return

        dist = math.hypot(self.goal_x - self.x, self.goal_y - self.y)
        finished = False
        path_age_s = None
        if self.path_enabled:
            path_age_s = self._path_ready()
            if path_age_s is None:
                # 路径不是必要输入之外的失效：按"输入不完整"处理，不发恢复动作。
                self._fsm_step(trusted=False)
                self._stop(self._path_reject_reason or 'path_unavailable')
                return

        obs = interface.build_observation(
            self.sectors, self.x, self.y, dist, self.last_action,
            self.num_sectors, self.pose_norm_m, self.track_norm_m)
        forward_clearance_m = interface.forward_clearance(
            self.sectors, self.num_sectors, 1) * self.lidar_max_range

        tracker_out = None
        if self.path_enabled:
            # 先算动作层横向偏置，再交由已注册跟踪器计算控制量（宿主统一守卫输出）。
            action = self.policy.act(obs, self.num_sectors)
            _v_bias, w_bias = interface.action_to_twist(
                action, 0.0, forward_clearance_m, self.control)
            lateral_bias = w_bias / max(self.control['k_lateral'], 1e-9)
            tracker_out = self.tracker.compute(TrackerInput(
                path=self.path,
                path_id=self._path_id(),
                robot_xy=(self.x, self.y),
                robot_yaw=self.yaw,
                odom_v=self.odom_v,
                odom_w=self.odom_w,
                progress_s=self._path_progress_s,
                search_dist_m=self.path_search_m,
                lookahead_m=self.path_lookahead_m,
                goal_tol_m=self.path_goal_tol_m,
                lateral_bias=lateral_bias,
                settled=abs(self.odom_v) <= self.recovery_params.decay_speed_mps,
                dt=1.0 / max(self.rate_hz, 1e-3),
                limits=self.vehicle_limits,
            ))
            if tracker_out.valid:
                self._path_progress_s = max(self._path_progress_s, tracker_out.progress_s)
            finished = tracker_out.finished
            heading_err = tracker_out.heading_err
        else:
            action = self.policy.act(obs, self.num_sectors)
            heading_err = _wrap_pi(
                math.atan2(self.goal_y - self.y, self.goal_x - self.x) - self.yaw)

        at_goal = dist <= self.recovery_goal_reach_m
        path_end = bool(finished) and not at_goal
        if at_goal or path_end:
            dec = self._fsm_step(at_goal=at_goal, path_end=path_end, trusted=True,
                                 heading_err=heading_err)
            self._apply_recovery(dec, 0.0, 0.0)
            self._stop('at_goal' if at_goal else 'path_end')
            return

        self.last_action = action
        if tracker_out is not None and tracker_out.valid:
            v, w, fault = guard_tracker_output(
                tracker_out.v, tracker_out.w, self.vehicle_limits,
                path_age_s=path_age_s, path_max_age_s=self.path_max_age_s,
                life_react_s=self.path_life_react_s,
                life_brake_accel=self.path_life_brake_accel,
                life_margin_m=self.path_life_margin_m)
            self._last_tracker_fault = fault
        else:
            self._last_tracker_fault = ''
            v, w = interface.action_to_twist(
                action, heading_err, forward_clearance_m, self.control)

        dec = self._fsm_step(trusted=True, cmd_v=v, cmd_w=w, heading_err=heading_err)
        guarded = (v, w)
        v, w = self._apply_recovery(dec, v, w)
        if self._tracking_trace is None:
            self._publish(v, w)
            return
        self._publish(
            v, w, path_age_s=path_age_s, guarded=guarded, fault=self._last_tracker_fault,
            action=action, forward_clearance_m=forward_clearance_m, heading_err=heading_err,
            tracker_valid=tracker_out is not None and tracker_out.valid,
            tracker_output=None if tracker_out is None else (tracker_out.v, tracker_out.w),
            tracker=None if tracker_out is None else tracker_out.diagnostics,
            recovery_action=None if dec is None else dec.action)


def main(args=None):
    rclpy.init(args=args)
    node = GroundPolicyRL()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
