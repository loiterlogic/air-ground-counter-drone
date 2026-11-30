"""环境核心；外部采样使用 `command_source:=rl_external`，不启动第二个命令发布者。"""

import math
import os
import threading
import time

import yaml
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor

from agc_control.qos_profiles import (
    QosEventMonitor,
    control_cmd_qos,
    sensor_stream_qos,
    state_latched_qos,
)
from agc_msgs.msg import AgcTaskState, TargetTrackArray
from agc_msgs.srv import SimStep
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from agc_rl import interface
from agc_rl import lockstep
from agc_rl import obs_spec
from agc_rl import seeding
from agc_rl import termination

# action → cmd_vel 映射默认参数（与 `agc_rl/config/rl.yaml` 的 control 段一致，[ADR-0004]）。
DEFAULT_CONTROL = {
    'reference_speed': 1.0, 'fast_speed': 1.3, 'min_offset': 0.3, 'max_offset': 0.65,
    'k_heading': 1.5, 'k_lateral': 0.8, 'max_yaw_rate': 1.0, 'clearance_ref_m': 1.0,
}

# 内置回落默认（`config/*.yaml` 不可读时用）——正常运行以 share 的 `rl.yaml` + `rl_platform.yaml`
# 为**配置文件**（ADR-0020 的 #params）。obs / 控制 / 寿命参数取自 `rl.yaml`（与 agent 共用），
# 平台参数取自 `rl_platform.yaml`。
_ENV_DEFAULTS = {
    'base_frame': 'car/base_link', 'rate_hz': 20.0,
    'odom_topic': '/agc/ground/odom', 'scan_topic': '/agc/ground/scan',
    'goal_topic': '/agc/ground/goal', 'state_topic': '/agc/task/state',
    'clock_topic': '/clock', 'gt_car_topic': '/agc/gt/agc_car',
    'cmd_raw_topic': '/agc/ground/cmd_vel_raw', 'start_service': '/agc/task/start',
    'step_service': '/agc/sim/step', 'use_sim_time': True,
    'num_sectors': 12, 'lidar_max_range': 10.0, 'pose_norm_m': 10.0, 'track_norm_m': 5.0,
    # ：v2 obs 的追加归一（目标相对速度 / 观测年龄）
    'targets_topic': '/agc/targets', 'rel_speed_norm_mps': 2.0, 'obs_age_norm_s': 0.5,
    'input_timeout': {'odom_s': 0.5, 'scan_s': 0.5, 'goal_s': 2.0, 'task_auth_s': 2.0},
}
_W7_DEFAULTS = {'obs_version': obs_spec.OBS_VERSION, 'step_mode': 'realtime', 'control_dt_s': 0.1,
                'physics_dt_s': 0.004, 'step_wait_timeout_s': 15.0,
                'step_wait_for_pipeline': True, 'max_steps': 0,
                'wall_watchdog_s': 150.0, 'obs_noise_sigma': 0.0, 'spawn_randomize': False}


def _load_share_yaml():
    """读 `agc_rl` share 的 `config/rl.yaml` + `config/rl_platform.yaml`（**单一来源**）。

 返回 `(rl_ros_parameters | None, w7 | None)`；未安装 / 缺失 → `(None, None)`（回落内置默认）。
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('agc_rl')
        with open(os.path.join(share, 'config', 'rl.yaml'), encoding='utf-8') as f:
            rl = yaml.safe_load(f) or {}
        with open(os.path.join(share, 'config', 'rl_platform.yaml'), encoding='utf-8') as f:
            w7 = yaml.safe_load(f) or {}
        return (rl.get('ground_policy_rl', {}).get('ros__parameters', {}) or {},
                w7.get('w7', {}) or {})
    except Exception:  # noqa: BLE001
        return None, None


def _yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class _EnvNode(Node):
    """ROS 侧：订阅 obs / 任务态 / 时钟；定频发布 `cmd_vel_raw`（默认零速，保持链路活跃）。"""

    def __init__(self, cfg):
        overrides = [Parameter('use_sim_time', value=bool(cfg.get('use_sim_time', True)))]
        super().__init__('w7_env_adapter', parameter_overrides=overrides)
        self.cfg = cfg

        self.qos_monitor = QosEventMonitor(self)
        sensor_qos = sensor_stream_qos()
        cmd_qos = control_cmd_qos()
        latched_qos = state_latched_qos()

        self.pub = self.create_publisher(
            TwistStamped, cfg['cmd_raw_topic'], cmd_qos,
            event_callbacks=self.qos_monitor.pub_callbacks(cfg['cmd_raw_topic']))
        self.create_subscription(
            Odometry, cfg['odom_topic'], self._on_odom, sensor_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(cfg['odom_topic']))
        self.create_subscription(
            LaserScan, cfg['scan_topic'], self._on_scan, sensor_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(cfg['scan_topic']))
        self.create_subscription(
            PoseStamped, cfg['goal_topic'], self._on_goal, cmd_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(cfg['goal_topic']))
        self.create_subscription(
            AgcTaskState, cfg['state_topic'], self._on_state, latched_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(cfg['state_topic']))
        self.create_subscription(
            Clock, cfg['clock_topic'], self._on_clock, sensor_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(cfg['clock_topic']))
        # ：目标轨（bearing / 相对速度 / 观测年龄）——v2 obs 用
        self.create_subscription(
            TargetTrackArray, cfg['targets_topic'], self._on_target, cmd_qos,
            event_callbacks=self.qos_monitor.sub_callbacks(cfg['targets_topic']))
        self.gt_sub = None
        if cfg.get('gt_car_topic'):
            self.gt_sub = self.create_subscription(
                PoseStamped, cfg['gt_car_topic'], self._on_gt, cmd_qos,
                event_callbacks=self.qos_monitor.sub_callbacks(cfg['gt_car_topic']))
        self.start_cli = self.create_client(Trigger, cfg['start_service'])
        self.step_cli = None
        if cfg.get('step_mode') == 'lockstep_sync':
            self.step_cli = self.create_client(SimStep, cfg['step_service'])

        self.x = self.y = self.yaw = 0.0
        self.goal_x = self.goal_y = 0.0
        self.state = AgcTaskState.IDLE
        self.reason = ''
        self.sectors = [1.0] * cfg['num_sectors']
        self.scan_valid = False
        self.sim_s = None
        self.gt = None
        self.tgt = None            # (x, y, z) 最近目标位姿
        self.tgt_stamp_s = None    # 目标 header.stamp（仿真秒；最后真实观测时刻）
        self.tgt_vel = (0.0, 0.0)  # 目标水平速度（twist；缺则 0）
        self.tgt_rx = None         # 目标到达时刻（单调钟；无 sim 时间时的年龄回退）
        self.car_vel = (0.0, 0.0)  # 车体水平速度（odom twist）
        self._cmd = (0.0, 0.0)
        self._t_odom = None
        self._t_scan = None
        self._t_goal = None
        self._t_state = None

        self.create_timer(1.0 / max(cfg['rate_hz'], 1e-3), self._on_timer)

    def _obs_clock_s(self):
        """业务输入新鲜度时钟：优先使用仿真 /clock，未收到时回退到节点 ROS 时钟。"""
        if self.sim_s is not None:
            return self.sim_s
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, m):
        self.x = m.pose.pose.position.x
        self.y = m.pose.pose.position.y
        self.yaw = _yaw_from_quat(m.pose.pose.orientation)
        self.car_vel = (m.twist.twist.linear.x, m.twist.twist.linear.y)
        self._t_odom = self._obs_clock_s()

    def _on_scan(self, m):
        ranges = list(m.ranges)
        angles = [m.angle_min + i * m.angle_increment for i in range(len(ranges))]
        self.sectors = interface.sectors_from_angles(
            angles, ranges, self.cfg['num_sectors'], self.cfg['lidar_max_range'])
        self.scan_valid = interface.scan_has_valid_reading(ranges)
        self._t_scan = self._obs_clock_s()

    def _on_goal(self, m):
        self.goal_x = m.pose.position.x
        self.goal_y = m.pose.position.y
        self._t_goal = self._obs_clock_s()

    def _on_state(self, m):
        self.state = m.state
        self.reason = m.reason_code
        self._t_state = self._obs_clock_s()

    def _on_clock(self, m):
        new_sim_s = m.clock.sec + m.clock.nanosec * 1e-9
        if self.sim_s is not None and new_sim_s < self.sim_s:
            # 仿真复位导致 /clock 回退：清空上一周期的到达时刻与目标戳缓存。
            self._t_odom = None
            self._t_scan = None
            self._t_goal = None
            self._t_state = None
            self.tgt_rx = None
            self.tgt_stamp_s = None
        self.sim_s = new_sim_s

    def _on_gt(self, m):
        self.gt = (m.pose.position.x, m.pose.position.y, m.pose.position.z)

    def _on_target(self, m):
        if not m.tracks:
            return
        t = m.tracks[0]
        self.tgt = (t.pose.pose.position.x, t.pose.pose.position.y, t.pose.pose.position.z)
        self.tgt_stamp_s = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        self.tgt_vel = (t.twist.twist.linear.x, t.twist.twist.linear.y)
        self.tgt_rx = self._obs_clock_s()

    def publish_cmd_now(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = self.cfg['base_frame']
        cmd.twist.linear.x = float(self._cmd[0])
        cmd.twist.angular.z = float(self._cmd[1])
        self.pub.publish(cmd)

    def _on_timer(self):
        self.publish_cmd_now()

    def set_cmd(self, v, w):
        self._cmd = (float(v), float(w))

    def fresh(self, t_arrival, limit_s):
        if t_arrival is None:
            return False
        age = self._obs_clock_s() - t_arrival
        return 0.0 <= age <= limit_s


class GroundAgcEnv:
    """地面 RL 环境适配层（Gymnasium 兼容；无 gymnasium 依赖）。"""

    metadata = {'render_modes': [], 'spec_version': 1, 'obs_version': obs_spec.OBS_VERSION,
                'action_version': interface.ACTION_VERSION}

    @classmethod
    def describe(cls, scene, obs_version=None, action_version=None, **overrides):
        """Resolve the real environment config and spaces without starting ROS."""
        rl_p, w7_p = _load_share_yaml()
        cfg = dict(_ENV_DEFAULTS)
        w7cfg = dict(_W7_DEFAULTS)
        if isinstance(rl_p, dict):
            for k in ('base_frame', 'rate_hz', 'odom_topic', 'scan_topic', 'goal_topic',
                      'state_topic', 'cmd_raw_topic', 'num_sectors', 'lidar_max_range',
                      'pose_norm_m', 'track_norm_m'):
                if k in rl_p:
                    cfg[k] = rl_p[k]
            if isinstance(rl_p.get('input_timeout'), dict):
                cfg['input_timeout'] = dict(rl_p['input_timeout'])
        if isinstance(w7_p, dict):
            w7cfg.update({k: v for k, v in w7_p.items() if k in w7cfg})
        cfg.update(w7cfg)
        cfg['scene'] = str(scene)
        cfg.update(overrides)
        cfg['step_mode'] = lockstep.validate_step_mode(cfg.get('step_mode', 'realtime'))
        cfg['control'] = dict(
            DEFAULT_CONTROL, **(rl_p.get('control') if isinstance(rl_p, dict) else {}) or {},
            **(overrides.get('control') or {}))
        version = int(w7cfg['obs_version'] if obs_version is None else obs_version)
        action_version = obs_spec.require_action_version(
            interface.ACTION_VERSION if action_version is None else action_version)
        meta = dict(cls.metadata, obs_version=version, action_version=action_version)
        observation = obs_spec.get_obs_spec(
            version, cfg['num_sectors'], lidar_max_range=cfg['lidar_max_range'],
            pose_norm_m=cfg['pose_norm_m'], track_norm_m=cfg['track_norm_m'])
        return cfg, meta, obs_spec.ActionSpaceDescriptor(), observation

    def __init__(self, scene, seed_plan=None, obs_version=None, action_version=None, **overrides):
        cfg, self.metadata, self.action_space, self.observation_space = self.describe(
            scene, obs_version, action_version, **overrides)
        self.cfg = cfg
        self.step_mode = cfg['step_mode']
        self.obs_version = self.metadata['obs_version']
        self.action_version = self.metadata['action_version']
        self.scene = cfg['scene']

        self._seed_plan = seed_plan or seeding.make_seed_plan(0, self.scene)
        self._noise_rng = self._seed_plan.rng('sensor')
        self._steps = 0
        self._ep_idle = None
        self._lockstep = None
        self._lockstep_reset_failure = None
        if self.step_mode == 'lockstep_sync':
            self._lockstep = lockstep.LockstepCoordinator(
                self._call_sim_step,
                control_dt_s=float(cfg['control_dt_s']),
                physics_dt_s=float(cfg['physics_dt_s']),
                wait_timeout_s=float(cfg['step_wait_timeout_s']),
                wait_for_pipeline=bool(cfg['step_wait_for_pipeline']),
            )

        # 若调用方未初始化 rclpy（如被 runner 独立调用），本层自持初始化（close 时对应 shutdown）。
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init()

        self._node = _EnvNode(cfg)
        self._exec = SingleThreadedExecutor()
        self._exec.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._exec.spin, daemon=True)
        self._spin_thread.start()

    # ---------------- 内部 ----------------
    def _spin_until(self, pred, timeout, period=0.01):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            time.sleep(period)
            if pred():
                return True
        return False

    def _fresh_inputs(self, n):
        to = self.cfg['input_timeout']
        return (n.state == AgcTaskState.GROUND_APPROACH
                and n.fresh(n._t_state, to['task_auth_s'])
                and n.fresh(n._t_odom, to['odom_s'])
                and n.fresh(n._t_goal, to['goal_s'])
                and n.scan_valid and n.fresh(n._t_scan, to['scan_s']))

    def _sim_now(self):
        return self._node.sim_s

    def _call_sim_step(self, mode, multi_step, timeout_s, wait_for_pipeline):
        cli = self._node.step_cli
        if cli is None:
            return lockstep.StepResult(False, 'step_client_not_initialized')
        wait_s = max(0.5, float(timeout_s))
        if not cli.service_is_ready():
            if not self._spin_until(lambda: cli.service_is_ready(), wait_s):
                return lockstep.StepResult(False, 'step_service_unavailable_timeout')
        req = SimStep.Request()
        req.mode = int(mode)
        req.multi_step = int(multi_step)
        req.wait_timeout_s = float(wait_s)
        req.wait_for_pipeline = bool(wait_for_pipeline)
        fut = cli.call_async(req)
        rpc_budget_s = wait_s + 2.0
        if not self._spin_until(lambda f=fut: f.done(), rpc_budget_s) or fut.result() is None:
            return lockstep.StepResult(False, 'step_rpc_timeout')
        rep = fut.result()
        sim_s = rep.sim_time.sec + rep.sim_time.nanosec * 1e-9
        return lockstep.StepResult(
            success=bool(rep.success),
            message=str(rep.message),
            sim_s=sim_s,
            steps_executed=int(rep.steps_executed),
            clock_reached=bool(rep.clock_reached),
            odom_ready=bool(rep.odom_ready),
            scan_ready=bool(rep.scan_ready),
            safety_ready=bool(rep.safety_ready),
            wall_elapsed_ms=float(rep.wall_elapsed_ms),
            map_ready=bool(rep.map_ready),
        )

    def _build_obs(self, n):
        dx = n.goal_x - n.x
        dy = n.goal_y - n.y
        dist = math.hypot(dx, dy)
        extra = {}
        if int(self.obs_version) >= 2:
            # ：目标 bearing（车体系）/ 相对速度 / 观测年龄
            if n.tgt is not None:
                dx_t = n.tgt[0] - n.x
                dy_t = n.tgt[1] - n.y
                bearing = math.atan2(dy_t, dx_t) - n.yaw
                bearing = math.atan2(math.sin(bearing), math.cos(bearing))
                rel_speed = math.hypot(n.tgt_vel[0] - n.car_vel[0],
                                       n.tgt_vel[1] - n.car_vel[1])
                if n.tgt_stamp_s is not None and n.sim_s is not None:
                    age = max(n.sim_s - n.tgt_stamp_s, 0.0)
                else:
                    age = max(n._obs_clock_s() - n.tgt_rx, 0.0) if n.tgt_rx is not None else 0.0
                extra = {'target_bearing_rad': bearing, 'rel_speed_mps': rel_speed,
                         'obs_age_s': age,
                         'rel_speed_norm_mps': self.cfg.get('rel_speed_norm_mps', 2.0),
                         'obs_age_norm_s': self.cfg.get('obs_age_norm_s', 0.5)}
        obs = obs_spec.build_obs_vector(
            self.obs_version, n.sectors, n.x, n.y, dist, self._last_action,
            self.cfg['num_sectors'], self.cfg['pose_norm_m'], self.cfg['track_norm_m'], **extra)
        sigma = float(self.cfg['obs_noise_sigma'])
        if sigma > 0.0:
            obs = [v + self._noise_rng.gauss(0.0, sigma) for v in obs]
        return obs, dist

    def _info(self, n, extra=None):
        info = {
            'scene': self.scene, 'obs_version': self.obs_version,
            'action_version': self.action_version,
            'step_mode': self.step_mode,
            'seed_plan': self._seed_plan.to_dict(),
            'reward_defined': False,
            'task_state': n.state, 'reason_code': n.reason,
            'sim_s': n.sim_s, 'steps': self._steps,
            'spawn': n.gt,
        }
        if extra:
            info.update(extra)
        return info

    # ---------------- Gymnasium API ----------------
    def reset(self, *, seed=None, options=None):
        """任务起始事务：`/agc/task/start` → 相位 t=0 → 新鲜门禁（复现 D3 语义）。"""
        options = options or {}
        if seed is not None:
            self._seed_plan = seeding.make_seed_plan(
                int(seed), self.scene, options.get('episode_index', 0),
                options.get('attempt_index', 0))
        self._noise_rng = self._seed_plan.rng('sensor')
        self._steps = 0
        self._last_action = 0
        n = self._node
        n.set_cmd(0.0, 0.0)
        n.publish_cmd_now()

        service_wait_s = float(options.get('service_wait_s', 40.0))
        step_service_ready = True
        unpaused_ok = True
        if self._lockstep is not None:
            step_service_ready = self._spin_until(
                lambda: n.step_cli.service_is_ready(), service_wait_s)
            if step_service_ready:
                unpause_res = self._lockstep.prepare_reset(timeout_s=min(15.0, service_wait_s))
                unpaused_ok = unpause_res.success
            else:
                unpaused_ok = False

        # 本机 DDS：graph 查询不可靠 + 首个服务调用常超时 → 先等就绪、再长超时**重试若干次**。
        cli = n.start_cli
        ready = self._spin_until(lambda: cli.service_is_ready(), service_wait_s)
        ok, msg = False, 'timeout'
        single_start = options.get('single_start_request', False)
        can_start = not single_start or (ready and unpaused_ok)
        start_wait_s = float(options.get('start_wait_s', 20.0))
        for _ in range((1 if single_start else 4) if can_start else 0):
            fut = cli.call_async(Trigger.Request())
            if self._spin_until(lambda f=fut: f.done(), start_wait_s) and fut.result() is not None:
                ok = bool(fut.result().success)
                msg = fut.result().message
                if ok:
                    break
            self._spin_until(lambda: False, 0.5)

        # 新鲜门禁：等四类输入就绪（task 授权 / odom / goal / scan）。
        if ok or not single_start:
            self._spin_until(lambda: self._fresh_inputs(n), float(self.cfg['wall_watchdog_s']))
        fresh = self._fresh_inputs(n)
        paused_at_reset = False
        self._lockstep_reset_failure = None
        if self._lockstep is not None:
            if ok and fresh and step_service_ready and unpaused_ok:
                pause_res = self._lockstep.freeze_after_reset()
                paused_at_reset = pause_res.success
                if not paused_at_reset:
                    self._lockstep_reset_failure = pause_res.message
            else:
                self._lockstep_reset_failure = 'lockstep_reset_not_ready'
        self._t_reset_sim = n.sim_s
        self._ep_wall_start = time.monotonic()   # episode 墙钟起点（看门狗口径，ADR-0016）
        obs, dist = self._build_obs(n)
        info = self._info(n, {'started': ok, 'start_message': msg, 'service_ready': ready,
                              'fresh_gate': fresh, 'reset': True, 'dist_to_goal': dist,
                              'step_service_ready': step_service_ready,
                              'unpaused_for_reset': unpaused_ok,
                              'paused_at_reset': paused_at_reset})
        return (obs, info) if ok and fresh else (obs, info)

    def step(self, action):
        """发布动作 → 推进 `control_dt_s`（仿真时钟）→ 取下一观测与终止判定。

 `terminated` = 任务终态（含超时失败）；`truncated` = **外部截断**（墙钟看门狗 / 训练
 horizon / 输入失效）；回合**进行中**时两者皆 False，`info.outcome=None`（不误判为结束）。
        """
        n = self._node
        self._steps += 1
        dt_sim = float(self.cfg['control_dt_s'])
        wd = float(self.cfg['wall_watchdog_s'])

        if self._lockstep_reset_failure is not None:
            n.set_cmd(0.0, 0.0)
            n.publish_cmd_now()
            obs, dist = self._build_obs(n)
            outcome = lockstep.build_step_failure_outcome(self._lockstep_reset_failure)
            info = self._info(n, {'outcome': outcome, 'dist_to_goal': dist,
                                  'step_message': self._lockstep_reset_failure})
            info['terminal_observation'] = obs
            return obs, 0.0, False, True, info

        if not self._fresh_inputs(n):
            # 输入失效 → 零速（语义），并如实标注（外部截断，非任务终态）
            n.set_cmd(0.0, 0.0)
            obs, dist = self._build_obs(n)
            cls = {'outcome_class': 'input_invalid', 'classification': 'infra',
                   'budget_kind': None, 'counted_as_success': False,
                   'is_task_terminal': False, 'is_truncation': True, 'reason': 'input_invalid'}
            info = self._info(n, {'outcome': cls, 'dist_to_goal': dist, 'input_valid': False})
            info['terminal_observation'] = obs
            return obs, 0.0, False, True, info

        heading_err = _wrap_pi(math.atan2(n.goal_y - n.y, n.goal_x - n.x) - n.yaw)
        forward_clearance_m = interface.forward_clearance(
            n.sectors, self.cfg['num_sectors'], 1) * self.cfg['lidar_max_range']
        v, w = interface.action_to_twist(action, heading_err, forward_clearance_m, self.cfg['control'])
        n.set_cmd(v, w)
        n.publish_cmd_now()
        self._last_action = int(action)

        t0 = n.sim_s
        step_extra = {}
        if self._lockstep is not None:
            remaining_wall = max(0.5, wd - (time.monotonic() - self._ep_wall_start))
            step_res = self._lockstep.advance_step(
                timeout_s=min(float(self.cfg['step_wait_timeout_s']), remaining_wall))
            time_source = 'lockstep_sync'
            sim_end = step_res.sim_s if step_res.sim_s is not None else n.sim_s
            sim_elapsed = None if (t0 is None or sim_end is None) else (sim_end - t0)
            step_extra = {
                'steps_executed': step_res.steps_executed,
                'step_wall_ms': step_res.wall_elapsed_ms,
                'step_message': step_res.message,
                'pipeline_ready': {
                    'clock': step_res.clock_reached,
                    'odom': step_res.odom_ready,
                    'scan': step_res.scan_ready,
                    'safety': step_res.safety_ready,
                    'map': step_res.map_ready,
                },
            }
            if not step_res.success:
                n.set_cmd(0.0, 0.0)
                n.publish_cmd_now()
                obs, dist = self._build_obs(n)
                elapsed_wall = time.monotonic() - self._ep_wall_start
                cls = lockstep.build_step_failure_outcome(step_res.message)
                info = self._info(n, {
                    'outcome': cls, 'dist_to_goal': dist, 'input_valid': True,
                    'time_source': time_source, 'step_sim_elapsed': sim_elapsed,
                    'cmd': [v, w], 'elapsed_wall_s': elapsed_wall, **step_extra,
                })
                info['terminal_observation'] = obs
                return obs, 0.0, False, True, info
        elif t0 is None:
            # 仿真时钟缺席 → 以墙钟近似推进（如实标注 time_source）
            self._spin_until(lambda: False, dt_sim)
            time_source = 'wall_fallback'
            sim_elapsed = None
        else:
            self._spin_until(lambda: (n.sim_s is not None and n.sim_s - t0 >= dt_sim)
                             or (n.state in termination.TERMINALS),
                             wd)
            time_source = 'ros_sim'
            sim_elapsed = (None if n.sim_s is None else (n.sim_s - t0))

        obs, dist = self._build_obs(n)
        elapsed_wall = time.monotonic() - self._ep_wall_start
        state_name = termination.TERMINAL_NAMES.get(n.state, 'ACTIVE')
        terminated = n.state in termination.TERMINALS
        truncated = False
        cls = None                                   # 回合进行中：无结束判定
        if terminated:
            cls = termination.classify_episode_outcome(
                state_name, n.reason, None, None, elapsed_wall, wd)
        elif elapsed_wall >= wd:
            truncated = True                         # 外部截断（墙钟看门狗）
            cls = termination.classify_episode_outcome('ACTIVE', n.reason, None, None, elapsed_wall, wd)
        if (not terminated) and self.cfg['max_steps'] and self._steps >= int(self.cfg['max_steps']):
            truncated = True                         # 外部截断（训练 horizon）
            cls = {'outcome_class': 'training_horizon', 'classification': 'infra',
                   'budget_kind': 'episode_wall_watchdog', 'counted_as_success': False,
                   'is_task_terminal': False, 'is_truncation': True, 'reason': 'training_horizon'}
        info = self._info(n, {'outcome': cls, 'dist_to_goal': dist, 'input_valid': True,
                              'time_source': time_source, 'step_sim_elapsed': sim_elapsed,
                              'cmd': [v, w], 'elapsed_wall_s': elapsed_wall, **step_extra})
        info['terminal_observation'] = obs
        return obs, 0.0, terminated, truncated, info

    def close(self):
        try:
            self._exec.shutdown()
        except Exception:  # noqa: BLE001
            pass
        try:
            self._node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        self._spin_thread.join(timeout=2.0)
        if getattr(self, '_owns_rclpy', False):
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass

    @property
    def seed_plan(self):
        return self._seed_plan

    def robot_pose(self):
        """当前车体位姿（world ENU）——供 runner 记录轨迹 / 分叉边界。"""
        n = self._node
        return (n.x, n.y, n.yaw)

    def noise_sequence(self, n=20):
        """外生 `sensor` 流的前 n 个抽样（供「噪声」证据；确定性可复现）。"""
        rng = self._seed_plan.rng('sensor')
        return [rng.gauss(0.0, 1.0) for _ in range(n)]


def _wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a
