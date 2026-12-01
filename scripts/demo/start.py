#!/usr/bin/env python3
"""`run_demo.sh` 的启动编排：组装 `ros2 launch` → 独立进程组 → 进度呈现 → 跟到终态 → 落 summary。

参数透传给
[`main.launch.py`](../../src/agc_task/launch/main.launch.py)（[ADR-0020](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#top) 的唯一参数化入口）。

常用选项

 | 对外 | 内部 launch 参数 | 默认 |
 |---|---|---|
  | `--map` | `world_map` | `yard` |
  | `--scene` | `scene` | `custom` |
  | `--target-motion` | `target_motion` | 运行配置默认运动 |
  | `--entities` | `entities` | `all` |
  | `--planner` / `--trajectory-tracker` | `planner` / `trajectory_tracker` | 主导航算法 |
  | `--headless` | `gz_args` 去 GUI（加 `-s`） | GUI |
  | `--duration` | 到时触发 stop | 不限（跟终态） |
  | `--backend` | `backend` | `full` |

**脚本固定**（不暴露）：`seed=0`、`command_source=rl`、
`shield=true`、`agent0_port=8888` / `agent1_port=8889`；PX4 启动由就绪门驱动（ADR-0038）。

观测偏航由运行配置决定。实体验证监听目标相位起始，任务运行监听任务终态。

** 呈现层**（[实验产物规范](../../docs/conventions/实验产物规范.md#demo)）：

 | 产物 | 谁写 | 内容 |
 |---|---|---|
 | 终端 2 Hz 面板 | [`panel.Panel`](panel.py) | 状态 / 说明 / 原因 / 目标距离 / 观测年龄 / 控制者 / 已用时 |
 | `panel.txt` | 同上（同一渲染） | 终端被关掉后的复核副本 |
 | `timeline.txt` | [`timeline.Timeline`](timeline.py) | 状态跳变 + 生命周期节点（人读，不替代 summary） |
 | `terminal_explanation.txt` | [`verdict.explain`](verdict.py) | 终态判定说明（指标只来自 summary，阈值只来自 params_applied） |

三者**只读**既有数据：`/agc/task/state`、`metrics/summary.json`、`config/params_applied.yaml`。
文案统一走 [`status_map`](status_map.py)（唯一映射， 表述红线在此实现并自检）。

**不做**：不写 `/agc/ground/cmd_vel`、不写模型位姿、不发任务目标
（唯一执行口 [execution-port](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#execution-port)）。任务启动只用
`/agc/task/start`（既有服务）与 `/agc/task/state`（既有话题）。
"""

import json
import os
import secrets
import sys
import signal
import time

import common
import dds_transport
import panel
import status_map
import timeline as timeline_mod
import verdict

sys.path.insert(0, os.path.join(common.ROOT, 'scripts', 'lib'))
from startup_timeline import StartupTimeline
from summary_schema import SummarySchemaError, load_summary
from simulation import (
    ProcessScope, SimulationConfig, gazebo_args, launch_values, spawn as spawn_simulation, unused_run_dir,
)

# 预检门槛（与 episode_runner 同源的现场经验，见 docs/conventions/整链排障速查.md#uxrce-participant-long-tail）
GT_FRESH_S = 1.0
AIR_FRESH_S = 1.0
CMD_FRESH_S = 1.0
# 任务终态：**配置文件** `status_map.TERMINAL_NAMES`（与 `agc_rl.termination.TERMINALS` 同口径）。
# 前这里是本文件自己的一份副本；现在收敛到映射模块，避免"两处终态集合"漂移。
TERMINALS = status_map.TERMINAL_NAMES

def expected_terminal_for_scene(scene):
    """读取场景登记的期望终态；缺失时保守回退跟踪成功。"""
    try:
        import yaml
        path = os.path.join(common.ROOT, 'src', 'agc_task', 'config', 'scenarios.yaml')
        with open(path, encoding='utf-8') as f:
            doc = yaml.safe_load(f) or {}
        return ((doc.get('scenes') or {}).get(scene) or {}).get(
            'expected_terminal', 'TRACKING_SUCCESS')
    except Exception:
        return 'TRACKING_SUCCESS'


# PX4 启动的**提示窗口**（秒，仅用于进度文案；不是 launch 的等待时长）。
# ADR-0038 起 PX4 由就绪门驱动（实体就绪 → 己方 PX4 → 己方 air odom 新鲜 → 目标机 PX4），
# 实测整段落在 20–40 s 量级；超过这个窗口仍未就绪就该提示"在等什么"，而不是以为卡死。
PX4_OWN_HINT_S = 25.0
PX4_INTRUDER_HINT_S = 35.0


def gz_args(headless):
    """`gz_args`：GUI = `-r -v 3 <world>`；headless = `-s -r -v 3 <world>`。

 `-s` 是 gz sim 的**服务端（无渲染客户端）**开关——这是 GUI / headless 的**唯一**结构性区别。

    **刻意不提供 `--gui-config` 开关**（2026-10-31 移除，理由见下）：
    gz-gui 在加载 `--gui-config` 之后**还会再加载** `~/.gz/sim/<ver>/gui.config` 并**覆盖**
 同名属性——用户私有配置里的 `camera_pose` 会把本仓 SDF 的**正俯视**换成 3/4 斜视
    （实测 skyband 0.2848 vs 俯视 0.06）。于是"带 `--gui-config` 取到的图"**不代表用户所见**。
 α（SDF `<gui>` 块自带 `Screenshot` 插件）落地后，自然运行即可取帧，该开关的唯一理由消失，
 留着只会静默改变视角 → 属脚枪，故移除（审查裁定）。
 需要取证时用 `scripts/demo/gui_capture.py`（自然运行下即可，见其文件头）。
    """
    # **`--headless-rendering`（2026-11-08 修复）**：`-s` 只关掉渲染**客户端**，
    # 传感器仍要在服务端渲染（rgbd + segmentation 各一个 pass）。不加这个 flag 时
    # gz 走的是另一条（慢）路径 —— 实测 2048²@30Hz 双传感器：
    #   无 flag: RTF **0.022**（仿真比实时慢 45 倍 → 起飞超时）
    #   有 flag: RTF **1.000**
    # 症状是 `air_hover_timeout`：仿真太慢，悬停在墙钟时限内没到位。
    # 注意这不是"加速渲染"，而是**选对了渲染路径**；画质与像素结果不变。
    return gazebo_args(common.WORLD_SDF, headless)


def viz_enabled(headless, viz=None):
    """GUI 默认开启语义叠加；headless 默认不启动 RViz，可显式开启。"""
    return not headless if viz is None else viz


def _launch_config(*, backend, scene, world_map, headless, extra=(), px4_run_root=None,
                   gui_render_backend='auto', spawn_verify_timeout_s=None,
                   startup_reset_max_attempts=None, startup_reset_timeout_s=None,
                   entities=None, target_motion=None, planner=None, trajectory_tracker=None,
                   air_follower=None, air_controller=None,
                   evidence_config_dir=None, safety_enforce=None, viz=None, core_replay_trace_path=None,
                   safety_trace_path=None, fidelity_args=None):
    fidelity_args = fidelity_args or {}
    arguments = [('viz', 'true' if viz_enabled(headless, viz) else 'false')]
    for name, value, fmt in (
        ('spawn_verify_timeout_s', spawn_verify_timeout_s, lambda v: '%g' % float(v)),
        ('startup_reset_max_attempts', startup_reset_max_attempts, lambda v: '%d' % int(v)),
        ('startup_reset_timeout_s', startup_reset_timeout_s, lambda v: '%g' % float(v)),
    ):
        if value is not None:
            arguments.append((name, fmt(value)))
    # An omitted map lets the scene registry select its map instead of forcing yard.
    arguments.extend(launch_values(
        px4_run_root=px4_run_root, world_map=world_map, entities=entities, target_motion=target_motion,
        planner=planner, trajectory_tracker=trajectory_tracker, air_follower=air_follower,
        air_controller=air_controller, evidence_config_dir=evidence_config_dir,
        core_replay_trace_path=core_replay_trace_path, safety_trace_path=safety_trace_path,
        safety_enforce='false' if safety_enforce is False else None))
    arguments.extend((name, value) for name, value in fidelity_args.items() if name != 'gz_args')
    return SimulationConfig.resolve(
        root=common.ROOT, scene=scene, seed=common.DEFAULT_SEED, backend=backend, headless=headless,
        gui_render_backend=gui_render_backend, world_sdf=common.WORLD_SDF,
        gz_args=fidelity_args.get('gz_args'), arguments=arguments, extra=extra)


def launch_argv(**options):
    return _launch_config(**options).argv()


def launch_env(base=None):
    """启动环境：显式补齐两处**会直接抛异常**的前置（不覆盖使用者已设的值）。

 DDS 发现范围 / 传输按本机能力探测（配置文件 `dds_transport`）：原先无条件写死
 `LOCALHOST`，在 `lo` 无 IFF_MULTICAST 的机器上（本机 WSL2 即如此）整链零送达。
    """
    env = dict(base or os.environ)
    dds_transport.apply(env)
    if 'ROS_DOMAIN_ID' not in env:
        env['ROS_DOMAIN_ID'] = '0'
    # world_bringup 用 `EnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH')` 做追加，未定义即抛错
    # （MAP_DESIGN_PLAYBOOK 14.2）。脚本先补正确路径，避免"必须记得 export"。
    cur = env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    if common.GZ_PLUGIN_DIR not in cur:
        env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = (
            common.GZ_PLUGIN_DIR + (':' + cur if cur else ''))
    return env


# --------------------------------------------------------------------------------------
# 进度呈现
# --------------------------------------------------------------------------------------

class Progress:
    """分段进度 + 同时写 `progress.log`（证据）与终端（给人看）。

与 2 Hz 面板**共用终端**。面板用 `\\r` 原地重绘方框，进度行若直接 `print`，
 会插在框中间把版面撕开 —— 故 `Progress` 持一个可选的 `panel` 引用，写终端前先
    `panel.erase()`，写完由下一帧面板自己重画（`progress.log` 内容不受影响）。
    """

    def __init__(self, log_path, stream=None, panel=None):
        import sys
        self.log_path = log_path
        self.stream = stream or sys.stdout
        self.panel = panel
        self.t0 = time.monotonic()
        common.ensure_dir(os.path.dirname(log_path))
        self.fh = open(log_path, 'a', buffering=1)

    def elapsed(self):
        return time.monotonic() - self.t0

    def line(self, text):
        stamp = '%02d:%02d' % (int(self.elapsed()) // 60, int(self.elapsed()) % 60)
        s = '[%s] %s' % (stamp, text)
        if self.panel is not None:
            self.panel.erase()
        try:
            print(s, file=self.stream, flush=True)
        except (OSError, ValueError):
            pass
        self.fh.write(s + '\n')

    def boot_stage(self, name, state, retries=0, reason=''):
        """写统一的启动阶段事件；阶段耗时由调用方提供在 reason 中。"""
        self.line('[boot stage=%s state=%s elapsed_s=%.3f retries=%d reason=%s]' % (
            name, state, self.elapsed(), retries, reason or '-'))

    def block(self, lines):
        """整块输出（终态判定说明这种**有对齐**的文本），不加时间戳前缀。"""
        if self.panel is not None:
            self.panel.erase()
        text = '\n'.join(lines)
        try:
            print(text, file=self.stream, flush=True)
        except (OSError, ValueError):
            pass
        self.fh.write(text + '\n')

    def raw(self, text):
        """只写日志（供长输出，不刷屏）。"""
        self.fh.write(text.rstrip('\n') + '\n')

    def step(self, title, status, note=''):
        """`[00:05] 启动仿真世界 ......... OK` 形式的对齐行。"""
        dots = '.' * max(3, 30 - len(title) - len(status))
        self.line('%s %s %s%s' % (title, dots, status,
                                  (' (%s)' % note) if note else ''))

    def close(self):
        try:
            self.fh.close()
        except OSError:
            pass


# --------------------------------------------------------------------------------------
# 启动
# --------------------------------------------------------------------------------------

def start(argv, env, log_path):
    """`simulation.spawn` 使用 `start_new_session=True` 创建独立进程组并立即取 PGID。"""
    common.ensure_dir(os.path.dirname(log_path))
    fh = open(log_path, 'w')
    fh.write('# run_demo start %s\n' % common.now_iso())
    fh.write('# argv: %s\n' % ' '.join(argv))
    fh.write('# cwd: %s\n' % common.ROOT)
    fh.flush()
    try:
        proc, pgid = spawn_simulation(argv, cwd=common.ROOT, env=env, stdout=fh)
    except BaseException:
        fh.close()
        raise
    return proc, pgid, fh


def launch_log_path(run_dir):
    return os.path.join(run_dir, 'launch.log')


# --------------------------------------------------------------------------------------
# 状态跟随（只读既有话题，不造状态）
# --------------------------------------------------------------------------------------

class TaskMonitor:
    """轻量订阅：`/agc/task/state` + 就绪所需的新鲜度信号 + `/clock`。

 数据源全部是**既有**话题（状态呈现数据源口径）：
 `/agc/task/state`（`AgcTaskState`）、`/clock`、真值旁路、`/agc/ground/cmd_vel`、
    `/agc/ground/odom_valid`、`/agc/air/odom`。**不**用 `ros2 topic echo` 起子进程（省一次 DDS 发现）。
    """

    def __init__(self, entities='all', run_id=None):
        import rclpy
        from rclpy.node import Node
        from agc_control.qos_profiles import (
            QosEventMonitor,
            control_cmd_qos,
            sensor_stream_qos,
            state_latched_qos,
        )
        from agc_msgs.msg import AgcTaskState
        from rosgraph_msgs.msg import Clock
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool, String
        from std_srvs.srv import Trigger

        self.rclpy = rclpy
        self.node = Node('run_demo_monitor')
        self.entities = entities
        self.validation_run_id = run_id
        self.validation_epoch = None
        self.state = None
        self.state_name = ''
        self.state_rx = None
        self.workbench_observer = None
        self.cancelled = lambda: False
        self.reason = ''
        self.dist_m = None
        # 面板直接呈现的**既有** `AgcTaskState` 字段（不新增任何字段 / 话题）
        self.obs_age_s = None
        self.air_controller = ''
        self.ground_controller = ''
        self.milestone = False
        self.sim = None
        self.gt_car = None
        self.gt_tgt = None
        self.cmd = None
        self.cmd_v = None          # `/agc/ground/cmd_vel` 的线速度（m/s）——**命令**，不是实测
        self.cmd_w = None          # 同上，角速度（rad/s）
        self.odom_speed = None     # `/agc/ground/odom` 的车体系速度模长（m/s）——**实测**
        self.odom_vx = None        # 同源的纵向分量（m/s，带符号；倒车为负）
        self.odom_speed_rx = None
        self.odom_speed_max = None # 实测速度峰值（本次运行至今）
        self.odom_valid = None
        self.odom_valid_rx = None
        self.map_valid = None      # ADR-0038：/agc/map/valid（感知知识时效就绪项）
        self.map_valid_rx = None
        self.air = None
        self.terminal_wall = None
        self.qos_monitor = QosEventMonitor(self.node)
        sensor_qos = sensor_stream_qos()
        cmd_qos = control_cmd_qos()
        latched_qos = state_latched_qos()
        self.node.create_subscription(Clock, '/clock', self._on_clock, sensor_qos,
                                      event_callbacks=self.qos_monitor.sub_callbacks('/clock'))
        self.node.create_subscription(PoseStamped, '/agc/gt/target_uav', self._on_gt_tgt, cmd_qos,
                                      event_callbacks=self.qos_monitor.sub_callbacks('/agc/gt/target_uav'))
        if entities != 'target':
            self.node.create_subscription(Odometry, '/agc/air/odom', self._on_air, sensor_qos,
                                          event_callbacks=self.qos_monitor.sub_callbacks('/agc/air/odom'))
        if entities == 'all':
            self.node.create_subscription(AgcTaskState, '/agc/task/state', self._on_state, latched_qos,
                                          event_callbacks=self.qos_monitor.sub_callbacks('/agc/task/state'))
            self.node.create_subscription(PoseStamped, '/agc/gt/agc_car', self._on_gt_car, cmd_qos,
                                          event_callbacks=self.qos_monitor.sub_callbacks('/agc/gt/agc_car'))
            self.node.create_subscription(TwistStamped, '/agc/ground/cmd_vel', self._on_cmd, cmd_qos,
                                          event_callbacks=self.qos_monitor.sub_callbacks('/agc/ground/cmd_vel'))
            self.node.create_subscription(Odometry, '/agc/ground/odom', self._on_ground_odom, sensor_qos,
                                          event_callbacks=self.qos_monitor.sub_callbacks('/agc/ground/odom'))
            self.node.create_subscription(Bool, '/agc/ground/odom_valid', self._on_odom_valid, cmd_qos,
                                          event_callbacks=self.qos_monitor.sub_callbacks('/agc/ground/odom_valid'))
            # 与 ground_costmap 的 StateLatchedQoS 匹配，晚启动也能收到最近一帧。
            self.node.create_subscription(Bool, '/agc/map/valid', self._on_map_valid, latched_qos,
                                          event_callbacks=self.qos_monitor.sub_callbacks('/agc/map/valid'))
            self.cli = self.node.create_client(Trigger, '/agc/task/start')
        else:
            self.node.create_subscription(String, '/agc/sim/validation_epoch',
                                          self._on_validation_epoch, latched_qos,
                                          event_callbacks=self.qos_monitor.sub_callbacks('/agc/sim/validation_epoch'))

    # -- 回调 --
    def _on_state(self, m):
        self.state = m.state
        self.state_name = m.state_name
        self.state_rx = time.monotonic()
        self.reason = m.reason_code
        try:
            d = float(m.target_xy_distance_m)
            self.dist_m = d if d == d else None           # NaN → None
        except (TypeError, ValueError):
            self.dist_m = None
        try:
            a = float(m.target_obs_age_s)
            self.obs_age_s = a if a == a else None        # NaN → None（无观测）
        except (TypeError, ValueError):
            self.obs_age_s = None
        self.air_controller = m.air_controller or ''
        self.ground_controller = m.ground_controller or ''
        self.milestone = bool(m.tracking_milestone_met)
        bb = getattr(self, 'blackbox_observer', None)
        if bb is not None:
            bb.note_task_state(m.state_name, m.reason_code)
        if m.state_name in TERMINALS and self.terminal_wall is None:
            self.terminal_wall = time.monotonic()

    def _on_clock(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9
        startup = getattr(self, 'startup_observer', None)
        if startup is not None:
            startup.safe('clock', startup.clock, self.sim)

    def _on_gt_car(self, _m):
        self.gt_car = time.monotonic()

    def _on_gt_tgt(self, _m):
        self.gt_tgt = time.monotonic()

    def _on_cmd(self, m):
        self.cmd = time.monotonic()
        self.cmd_v = float(m.twist.linear.x)
        self.cmd_w = float(m.twist.angular.z)

    def _on_ground_odom(self, m):
        """实测速度：`/agc/ground/odom` 由真值差分而来（ground_odom_adapter）。

        车体系 `twist` 已经是 m/s，取模长（含侧向）作为"跑多快"；面板另给纵向分量。
        这里**不做**低通：显示的就是最近一帧实测，滤波会把停车那一刻抹平。
        """
        t = m.twist.twist
        speed = (t.linear.x ** 2 + t.linear.y ** 2) ** 0.5
        self.odom_speed = float(speed)
        self.odom_vx = float(t.linear.x)
        self.odom_speed_rx = time.monotonic()
        if self.odom_speed_max is None or speed > self.odom_speed_max:
            self.odom_speed_max = speed

    def _on_odom_valid(self, m):
        self.odom_valid = bool(m.data)
        self.odom_valid_rx = time.monotonic()

    def _on_map_valid(self, m):
        self.map_valid = bool(m.data)
        self.map_valid_rx = time.monotonic()
        startup = getattr(self, 'startup_observer', None)
        if startup is not None:
            startup.safe('map_valid', startup.map_valid, self.map_valid)

    def _on_air(self, _m):
        self.air = time.monotonic()

    def _on_validation_epoch(self, msg):
        try:
            event = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(event, dict) and event.get('run_id') == self.validation_run_id:
            self.validation_epoch = event.get('epoch')

    # -- 就绪判据（与 episode_runner.wait_ready 同口径） --
    def _fresh(self, t):
        return t is not None and (time.monotonic() - t) < GT_FRESH_S

    def ready_report(self, require_air):
        if getattr(self, 'entities', 'all') != 'all':
            checks = {'gt_target_fresh': self._fresh(self.gt_tgt),
                      'target_motion_started': self.validation_epoch is not None}
            if require_air:
                checks['air_odom_fresh'] = self._fresh(self.air)
            return checks
        checks = {
            'start_service': self.cli.service_is_ready(),
            'gt_car_fresh': self._fresh(self.gt_car),
            'gt_target_fresh': self._fresh(self.gt_tgt),
            'cmd_vel_fresh': self.cmd is not None and (time.monotonic() - self.cmd) < CMD_FRESH_S,
            'odom_valid': bool(self.odom_valid) and self._fresh(self.odom_valid_rx),
            # ADR-0038：感知知识时效。少了它，任务会在首帧有效地图之前启动，
            # 安全层逐拍 MAP_INVALID、规划器逐拍拒绝——那是启动时序，不是任务结论。
            'map_valid': bool(self.map_valid) and self._fresh(self.map_valid_rx),
        }
        if require_air:
            checks['air_odom_fresh'] = (self.air is not None
                                       and (time.monotonic() - self.air) < AIR_FRESH_S)
        return checks

    def spin(self, timeout=0.1):
        self.rclpy.spin_once(self.node, timeout_sec=timeout)
        if self.workbench_observer is not None:
            self.workbench_observer(self)

    def wait_ready(self, timeout_s, require_air, progress, on_wait=None, process=None):
        t0 = time.monotonic()
        last = None
        while time.monotonic() - t0 < timeout_s and not self.cancelled():
            # launch leader 先退出通常意味着 world/spawn/PX4 阶段已经失败。
            # 必须在这里短路；否则监督器会把真实根因掩盖成“整链就绪超时”。
            if process is not None:
                exit_code = process.poll()
                if exit_code is not None:
                    rep = self.ready_report(require_air)
                    rep['_launch_exit_code'] = exit_code
                    return False, rep
            self.spin()
            rep = self.ready_report(require_air)
            ok = all(rep.values())
            if ok:
                return True, rep
            key = tuple(sorted(rep.items()))
            if key != last and on_wait is not None:
                last = key
                on_wait(rep)
        return False, self.ready_report(require_air)

    def start_task(self, timeout=90.0):
        """调 `/agc/task/start`（**既有**服务；不新增命令者）。返回 `(ok, message)`。"""
        from std_srvs.srv import Trigger
        startup = getattr(self, 'startup_observer', None)
        if startup is not None:
            startup.safe('start_service_wait', startup.begin, 'start_transaction', timeout)
        if not self.cli.wait_for_service(timeout_sec=timeout):
            return False, 'service unavailable'
        if startup is not None:
            startup.safe('start_request', startup.request, timeout)
        fut = self.cli.call_async(Trigger.Request())
        if self.workbench_observer is None:
            self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        else:
            deadline = time.monotonic() + timeout
            while not fut.done() and not self.cancelled() and time.monotonic() < deadline:
                self.spin(min(0.1, max(0.0, deadline - time.monotonic())))
        if not fut.done():
            return False, 'timeout'
        res = fut.result()
        return bool(res.success), res.message

    def wait_terminal(self, timeout_s, on_state=None):
        t0 = time.monotonic()
        last_name = None
        while time.monotonic() - t0 < timeout_s:
            self.spin()
            if self.state_name != last_name:
                last_name = self.state_name
                if on_state is not None:
                    on_state(self)
            if self.state_name in TERMINALS:
                return True
        return self.state_name in TERMINALS

    def destroy(self):
        try:
            self.node.destroy_node()
        except Exception:      # noqa: BLE001
            pass


# --------------------------------------------------------------------------------------
# summary / run_id 校验
# --------------------------------------------------------------------------------------

def find_summary(campaign_root, run_id):
    """只读取本次 launch 传给记录器的 run ID。"""
    if not run_id:
        return None, None, '本次未启动记录器'
    path = os.path.join(campaign_root, run_id, 'metrics', 'summary.json')
    if not os.path.isfile(path):
        return None, None, '未找到本 run 的 metrics/summary.json（%s）' % path
    try:
        doc = load_summary(path)
    except SummarySchemaError:
        raise
    except (OSError, ValueError) as exc:
        return None, None, 'summary.json 无法读取：%s：%s' % (path, exc)
    if doc.get('run_id') != run_id:
        return None, None, 'summary.json 的 run_id 与本次启动不符：%s' % path
    return path, doc, ''


# 演示关心的 summary 字段（不做第二套判定，只做**呈现 + 一致性核对**）
SUMMARY_KEYS = (
    'schema_version', 'run_id', 'episode_id', 'seed', 'scenario', 'terminal_state',
    'terminal_state_latched', 'terminal_reason_code', 'reason_code',
    'duration_s', 'duration_kind', 'sim_start_s', 'sim_end_s', 'rtf',
    'odom_valid_ratio', 'cmd_vel_rate_hz', 'reset_retries', 'reset_failed', 'startup_reset',
    'shield_infeasible_rate', 'reset_failure_rate', 'ticks_total', 'ticks_triggered',
    'collision_count', 'contact_msgs_received', 'visibility_metrics', 'episode_window_metrics',
    'command_attribution', 'ground_motion_metrics', 'resource_metrics',
    'git_commit', 'not_applicable', 'evaluation_applicable', 'fidelity',
)


def summary_slice(doc):
    return {k: doc.get(k) for k in SUMMARY_KEYS if k in (doc or {})}


# --------------------------------------------------------------------------------------
# 单个演示回合（start 子命令的主体）
# --------------------------------------------------------------------------------------

class DemoRun:
    """一次完整演示：预检 → 启动 → 等待 → 呈现 → 终态 → 收尾 → 证据。

 生命周期与 `run_demo.sh stop` / `Ctrl-C` 解耦：本对象只在**前台监督进程**里存在，
 `stop` 通过 `experiments/demo/.run/current.json` 的 PGID 在另一个终端回收它。
    """

    def __init__(self, opts, stream=None):
        import sys
        from workbench_status import STATUS_ENV, WorkbenchStatus
        self.opts = opts
        self.entities = opts.get('entities', 'all')
        self.validation = self.entities != 'all'
        self.stream = stream or sys.stdout
        self.stamp = common.stamp_dir()
        self.run_dir = os.path.join(common.DEMO_ROOT, self.stamp)
        self.progress = None
        self.proc = None
        self.pgid = None
        self.process_scope = None
        self.launch_config = None
        self.sim_env = None
        self.cleanup_expected = None
        self.log_fh = None
        self.lock_fd = None
        self.monitor = None
        # 呈现层三件套（`panel` 只画、`timeline` 只记、`verdict` 只解释，均不造数据）
        self.panel = None
        self.timeline = None
        self._last_panel_state = None
        self.expected_terminal = None if self.validation else expected_terminal_for_scene(opts.get('scene'))
        self.result = {
            'schema': 'demo-run-v1',
            'stamp': self.stamp,
            'run_dir': self.run_dir,
            'started_at': common.now_iso(),
            'options': dict(opts),
            'mode': 'headless' if opts.get('headless') else 'gui',
            'backend': opts.get('backend'),
            'entities': self.entities,
            'task_applicable': not self.validation,
            'expected_terminal': self.expected_terminal,
            'scene': opts.get('scene'),
            'world_map': opts.get('map'),
            'seed': common.DEFAULT_SEED,
            'observe_yaw_mode': None,
            'exit_reason': None,
            'phases': {},
        }
        self._stop_signal = None
        self._renderer_snapshot = None
        self._ev_running = None
        self._disabled = set()
        self.startup_observer = None
        status_path = os.environ.pop(STATUS_ENV, '')
        self.workbench = WorkbenchStatus(status_path, self.result) if status_path else None

    # -- 呈现层 --
    def _open_presentation(self):
        """开面板 + 时间线（**只读**呈现，不改任何起停语义；**失败只降级不终止**）。"""
        self._safe('timeline_open', self._open_timeline)
        if not self.validation:
            self._safe('panel_open', self._open_panel)

    def _open_timeline(self):
        self.timeline = timeline_mod.Timeline(
            os.path.join(self.run_dir, 'timeline.txt'))     # 只落盘：终端已有面板 + 进度行
        self.timeline.note('run_demo 启动：%s' % ' '.join(self.opts.get('_argv') or []))
        self.timeline.note('形态 %s / 后端 %s / 配置 %s / 地图 %s / 实体 %s / seed %s'
                           % ('headless' if self.opts.get('headless') else 'GUI',
                              self.opts.get('backend'), self.opts.get('scene'),
                              self.opts.get('map') or '预设默认', self.entities, common.DEFAULT_SEED))

    def _open_panel(self):
        self.panel = panel.Panel(self.stream,
                                 snapshot_path=os.path.join(self.run_dir, 'panel.txt'))

    def _panel_fields(self, monitor=None):
        """面板 / 时间线共同的数据视图——**全部来自** `/agc/task/state` 与跟随计时。"""
        mon = monitor if monitor is not None else self.monitor
        if mon is None:
            return {'state_name': 'IDLE', 'reason_code': '', 'distance_m': None,
                    'obs_age_s': None, 'elapsed_s': self._follow_elapsed()}
        return {
            'state_name': mon.state_name or 'IDLE',
            'reason_code': mon.reason,
            'distance_m': mon.dist_m,
            'obs_age_s': mon.obs_age_s,
            'air_controller': mon.air_controller,
            'ground_controller': mon.ground_controller,
            'tracking_milestone_met': mon.milestone,
            'elapsed_s': self._follow_elapsed(),
        }

    def _follow_elapsed(self):
        """「已用时」= 自演示启动（时间线起点）的墙钟秒数；无起点返回 0.0（不猜）。"""
        t0 = getattr(self.timeline, 't0', None)
        return 0.0 if t0 is None else max(0.0, time.monotonic() - t0)

    def _paint(self, monitor=None, force=False):
        """到 2 Hz 节拍画一帧面板（未到节拍直接返回，不阻塞跟随循环）。"""
        if self.panel is None:
            return False
        return bool(self._safe('panel', lambda: self.panel.render(
            self._panel_fields(monitor), force=force)))

    def _timeline(self, text):
        """时间线写入的统一入口（降级 + 单点实现），避免各处裸调再漏 try。"""
        if self.timeline is None:
            return
        self._safe('timeline', lambda: self.timeline.event(text))

    def _safe(self, what, fn):
        """呈现层降级执行：异常记进 `result['presentation_errors']` 并**继续运行**。

 为什么不 `raise`：面板 / 时间线 / 判定说明都是**旁路**产物，它们的缺陷不该
 让一次已经跑起来的真实实验白跑（实测踩过）。错误如实记账，不静默吞掉。
        """
        try:
            return fn()
        except Exception as e:                     # noqa: BLE001 —— 旁路失败必须降级
            err = {'component': what, 'error': '%s: %s' % (type(e).__name__, e),
                   'at': common.now_iso()}
            self.result.setdefault('presentation_errors', []).append(err)
            if what not in self._disabled:
                self._disabled.add(what)
                self.progress and self.progress.line(
                    '呈现层降级（%s 出错，演示继续）：%s: %s' % (what, type(e).__name__, e))
            return None

    # -- 生命周期 --
    def install_signal_handlers(self):
        """Ctrl-C 走**与 stop 相同的回收路径**（进程组 SIGINT → 轮询 → SIGKILL），不靠 shell 默认行为。"""
        def _handler(signum, _frame):
            self._stop_signal = signal.Signals(signum).name
            self.progress and self.progress.line(
                '收到 %s → 回收进程组（与 ./run_demo.sh stop 同一路径）' % self._stop_signal)
        signal.signal(signal.SIGINT, _handler)
        signal.signal(signal.SIGTERM, _handler)

    def _workbench_stage(self, stage):
        if self.workbench is not None:
            self._safe('workbench', lambda: self.workbench.publish(stage))

    def run(self):
        self.result['wall_start_unix'] = time.time()
        self.install_signal_handlers()
        self._open_presentation()
        self.progress = Progress(os.path.join(self.run_dir, 'progress.log'), self.stream,
                                 panel=self.panel)
        self.progress.line('run_demo 启动：%s' % ' '.join(self.opts.get('_argv') or []))
        self._workbench_stage('world')
        try:
            self.progress.boot_stage('preflight', 'start', reason='阻断性预检已通过')
            self.progress.step('环境预检', 'OK', '由 run_demo.sh doctor 项复用，详见 doctor.log')
            self.progress.boot_stage('preflight', 'ready', reason='doctor checks passed')
            self._timeline('环境预检 OK（阻断性检查由 run_demo.sh doctor 项复用）')
            self.progress.boot_stage('world', 'start')
            self._safe('startup_timeline_init', self._begin_startup_observation)
            self._phase_launch()
            self.progress.boot_stage('world', 'ready', reason='launch process started')
            self.progress.boot_stage('readiness', 'start')
            self._workbench_stage('readiness')
            self._phase_wait_ready()
            self._verify_startup_renderer()
            self.progress.boot_stage('readiness', 'ready', reason='all freshness checks passed')
            if self.workbench is not None:
                self.workbench.pending = []
            if not self.validation:
                self.progress.boot_stage('task', 'start')
                self._workbench_stage('task')
                self._phase_start_task()
                self.progress.boot_stage('task', 'ready', reason='task start service accepted')
            self._workbench_stage('running')
            self._run_observation_window()
            self._workbench_stage('finishing')
            self._phase_collect()
        except common.DemoError as e:
            code = e.exit_code
            if self.workbench is not None and self._stop_signal:
                self.result['exit_reason'] = 'interrupted(%s)' % self._stop_signal
                code = 130
            elif self.result.get('exit_reason') == 'follow_timeout':
                self.result['failure_stage'] = 'follow'
            else:
                self.result['exit_reason'] = 'demo_error'
                self.result['failure_stage'] = 'readiness' if '就绪' in e.message or '启动编排' in e.message else 'task'
            self.result['error'] = {'message': e.message, 'hint': e.hint}
            self.progress.line('失败：%s' % e.message)
            for h in (e.hint or []):
                self.progress.line('  → %s' % h)
            if self.timeline is not None:
                self._timeline('演示失败（未达终态）：%s' % e.message)
            self._workbench_stage('finishing')
            if self.startup_observer is not None:
                self.startup_observer.finish_open(e.message, 'stopped' if self._stop_signal or code == 0 else 'failed')
            self._teardown('error')
            return self._finalize(exit_code=code)
        except Exception as exc:
            if self.startup_observer is not None:
                self.startup_observer.finish_open(str(exc), 'failed')
            self._safe('teardown', lambda: self._teardown('error'))
            self._safe('finalize', lambda: self._finalize(exit_code=3))
            raise
        finally:
            if self.monitor is not None:
                self.monitor.destroy()
                self.monitor = None
        if self.validation:
            code = 0
        elif (self.result.get('exit_reason') or '').startswith('interrupted'):
            code = 130          # 128 + SIGINT：用户主动中断，**不是**任务失败
        elif self.result.get('exit_reason') == 'duration_limit':
            code = 0 if self.result.get('terminal_state') in TERMINALS else 3
        else:
            code = 0 if self.result.get('terminal_state') == self.expected_terminal else 2
        return self._finalize(exit_code=code)

    def _begin_startup_observation(self):
        if self.opts.get('dry_run'):
            return
        self.startup_observer = StartupTimeline(
            self.run_dir, launch_log_path(self.run_dir), self.opts['backend'], self.entities)
        self.startup_observer.begin('bringup', self.opts['ready_timeout_s'])

    def _run_observation_window(self):
        startup = self.startup_observer
        duration = self.opts.get('duration')
        limit = duration if self.validation or duration is not None else self.opts['follow_timeout_s']
        if startup is not None:
            startup.safe('observation_begin', startup.begin, 'observation', limit)
        if self.validation:
            self._phase_observe()
        else:
            self._phase_follow()
        if startup is not None:
            rc = startup.safe('launch_exit_status', self.proc.poll) if self.proc is not None else None
            reason = self.result.get('exit_reason')
            startup.safe('observation_end', startup.end, 'observation',
                         'failed' if rc is not None else ('stopped' if self._stop_signal else 'passed'),
                         f'launch exited (code={rc})' if rc is not None else reason)

    def _save_startup_observation(self):
        startup = self.startup_observer
        if startup is not None:
            path = self._safe('startup_timeline_write', startup.save)
            if path:
                self.result['startup_timeline_path'] = path
            if startup.errors:
                self.result.setdefault('presentation_errors', []).extend(startup.errors)

    def _replay_trace_paths(self):
        metrics = os.path.join(self.run_dir, 'metrics')
        paths = {}
        if self.opts.get('task_replay_trace') and not self.validation:
            paths['core_replay_trace_path'] = os.path.join(metrics, 'core_replay.trace')
        if self.opts.get('safety_replay_trace') and not self.validation and self.opts['backend'] == 'full':
            paths['safety_trace_path'] = os.path.join(metrics, 'safety_trace.jsonl')
        if paths:
            common.ensure_dir(metrics)
        return paths

    # -- 各阶段 --
    def _phase_launch(self):
        # Only probe headless logs with a private container HOME; a host log can belong to a parallel run.
        if not self.opts['headless'] or os.environ.get('AGC_IN_CONTAINER') == '1':
            try:
                import evidence
                self._renderer_snapshot = evidence.snapshot_renderer_log()
            except Exception:                       # noqa: BLE001
                self._renderer_snapshot = None
        # PX4 每实例可写运行根固定落本 run 目录：own(0)/target(1)/warmup(3) 各占独立 `-w`
        # 目录，不再共用共享 build 的 `rootfs/`（否则 parameters.bson 互相覆写 → EKF 失锁 →
        # 目标机不 ARM）。见 common.px4_run_root 的证据说明。
        config = _launch_config(
            backend=self.opts['backend'], scene=self.opts['scene'], world_map=self.opts['map'],
            headless=self.opts['headless'], extra=self.opts.get('extra') or (),
            px4_run_root=common.px4_run_root(self.run_dir),
            gui_render_backend=self.opts.get('gui_render_backend') or 'auto',
            spawn_verify_timeout_s=self.opts.get('spawn_verify_timeout_s'),
            startup_reset_max_attempts=self.opts.get('startup_reset_max_attempts'),
            startup_reset_timeout_s=self.opts.get('startup_reset_timeout_s'),
            entities=self.entities, target_motion=self.opts.get('target_motion'),
            planner=self.opts.get('planner'), trajectory_tracker=self.opts.get('trajectory_tracker'),
            air_follower=self.opts.get('air_follower'), air_controller=self.opts.get('air_controller'),
            safety_enforce=self.opts.get('safety_enforce'),
            evidence_config_dir=os.path.join(self.run_dir, 'config'),
            viz=self.opts.get('viz'), fidelity_args=self.opts.get('fidelity_args'),
            **self._replay_trace_paths())
        launch_params = config.parameters
        date, clock = time.strftime('%Y%m%d-%H%M%S').split('-')
        run_id = launch_params.get('run_id_override') or '%s-%s-%s-%s-%04d' % (
            date, launch_params['scene'], launch_params['seed'], clock, secrets.randbelow(10000))
        campaign_root = os.path.join(launch_params['agc_root'], 'experiments', 'mission-eval')
        try:
            unused_run_dir(campaign_root, run_id, demo=True)
        except ValueError as exc:
            raise common.DemoError('无效的记录器 run ID：%r' % run_id) from exc
        except FileExistsError as exc:
            raise common.DemoError('记录器 run ID 已存在：%s' % run_id) from exc
        self.launch_config = config if launch_params.get('run_id_override') else config.with_run_id(run_id)
        self.result.update(self.launch_config.record())
        self.px4_run_root = self.result['px4_run_root']
        argv = self.result['launch_argv']
        env = self.sim_env = launch_env()
        self.result['launch_env'] = {
            k: v for k, v in env.items()
            if k in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_DOMAIN_ID', 'ROS_DISCOVERY_SERVER',
                     'AGC_DDS_TRANSPORT_POLICY', 'AGC_DDS_DISCOVERY_UDP_ONLY',
                     'AGC_WORKER_SHM_ISOLATED', 'GZ_PARTITION', 'GZ_SIM_SYSTEM_PLUGIN_PATH', 'DISPLAY')}
        # 先登记实例（含运行目录 / 监督 PID），再 Popen —— 保证 stop / Ctrl-C 一定能按 PGID 找到
        self.lock_fd, _doc = common.acquire_instance(
            self.run_dir, mode=self.result['mode'], backend=self.result['backend'],
            scene=self.result['scene'], world_map=self.result['world_map'],
            seed=self.result['seed'], observe_yaw_mode=None)
        t0 = time.monotonic()
        # 预览模式（--dry-run / 故障注入用）：只写证据，不起进程
        if self.opts.get('dry_run'):
            self.progress.step('启动仿真世界', 'SKIP', 'dry-run：只落参数与证据')
            self.result['phases']['launch'] = {'dry_run': True, 'wall_s': 0.0,
                                               'argv': argv}
            raise common.DemoError('dry-run 完成（未启动任何进程）',
                                   ['去掉 --dry-run 即为真实演示'], exit_code=0)
        if not env.get('AGC_WORKER_SHM_ISOLATED') and env.get('AGC_IN_CONTAINER') != '1':
            def save_dds_debug_env():
                path = dds_transport.write_debug_env(self.run_dir, env)
                if path is not None:
                    self.result['dds_debug_env'] = str(path)
                    self.progress.line(f'DDS 排障环境（本 run 私有）：{path}')
            self._safe('dds_debug_env', save_dds_debug_env)
        env = dict(env)
        worker = env.get('AGC_WORKER_ID') or None
        if worker is None:
            env.pop('AGC_WORKER_ID', None)
        self.cleanup_expected = {'AGC_DEMO_OWNER': common.ROOT, 'AGC_DEMO_RUN': _doc['instance_id'],
                                 'AGC_WORKER_ID': worker}
        env.update({key: value for key, value in self.cleanup_expected.items() if value is not None})
        try:
            scope = self.process_scope = ProcessScope.prepare(common, argv, env, worker_id=worker, run_id=run_id)
        except (RuntimeError, ValueError) as exc:
            raise common.DemoError(str(exc)) from exc
        lifecycle = scope.record()
        self.result.update(lifecycle)
        common.update_instance(dict(lifecycle, worker_id=worker, run_id=run_id))
        self.progress.line('%s: %s' % (lifecycle['scope_unit'] or 'WARN fallback ' + scope.backend, scope.reason))
        if self._stop_signal:
            raise common.DemoError('启动前已收到停止信号', exit_code=130)
        try:
            self.proc, self.pgid, self.log_fh = start(scope.command, scope.env, launch_log_path(self.run_dir))
        except OSError as exc:
            raise common.DemoError(f'仿真进程未能启动：{exc}') from exc
        if self.startup_observer is not None:
            self.startup_observer.safe('launch_spawned', self.startup_observer.mark, 'launch_spawned')
        self.result['run_id'] = run_id
        if not self.validation:
            self.result['logger_run_id'] = run_id
            self._logger_campaign_root = campaign_root
        common.update_instance({'state': 'running', 'launch_pid': self.proc.pid,
                                'launch_pgid': self.pgid,
                                'launch_start_ticks': (common.read_stat(self.proc.pid) or {}).get('start_ticks')})
        self.result['launch_pid'] = self.proc.pid
        self.result['launch_pgid'] = self.pgid
        self.result['phases']['launch'] = {'argv': argv, 'pid': self.proc.pid,
                                          'pgid': self.pgid, 'wall_s': round(time.monotonic() - t0, 3)}
        self.progress.step('启动仿真世界', 'OK', 'pgid %s' % self.pgid)
        self._safe('blackbox_start', lambda: self._start_blackbox(run_id))
        if self.timeline is not None:
            self._timeline('启动仿真世界（后端 %s / 场景 %s / 地图 %s，pgid %s）'
                           % (self.result['backend'], self.result['scene'],
                              self.result['world_map'], self.pgid))
        if self.result['backend'] == 'full':
            self.progress.raw('# PX4 就绪门：实体就绪 → own → own air odom 新鲜 → target'
                              '（ADR-0038；典型 20–40 s）')

    def _uses_unapproved_software(self, renderer):
        from perf_profile import allow_software_from_env, is_software_renderer

        return is_software_renderer(renderer) and not allow_software_from_env(
            gui_render_backend=self.opts.get('gui_render_backend', 'auto'))

    def _verify_startup_renderer(self):
        if not self._renderer_snapshot:
            return
        import evidence

        observed = evidence.renderer_probe(self._renderer_snapshot, self.run_dir, 'ready')
        self.result['renderer_at_readiness'] = observed
        if self._uses_unapproved_software(observed.get('renderer')):
            self.result['exit_reason'] = 'unapproved_software_renderer'
            raise common.DemoError('OGRE 使用未获允许的软件渲染器：%s' % observed['renderer'], exit_code=8)

    def _phase_wait_ready(self):
        self.monitor = TaskMonitor(self.entities, self.result['run_id']) if self.validation else TaskMonitor()
        self.monitor.cancelled = lambda: bool(self._stop_signal)
        startup = self.startup_observer
        if startup is not None:
            self.monitor.startup_observer = startup
            startup.safe('subscriptions', startup.attach, self.monitor.node)
        if getattr(self, '_blackbox', None) is not None:
            self.monitor.blackbox_observer = self._blackbox
        if self.workbench is not None:
            self._safe('workbench_subscription', lambda: self.workbench.attach(self.monitor))
            self.monitor.workbench_observer = lambda monitor: self._safe(
                'workbench', lambda: self.workbench.tick(monitor))
        require_air = self.result['backend'] == 'full' and self.entities != 'target'
        t0 = time.monotonic()
        announced = {'px4_own': False, 'px4_target': False}

        def on_wait(rep):
            el = time.monotonic() - t0
            # 就绪门窗口必须**显式提示**（在等什么），否则使用者以为卡死
            if require_air and el > 3 and not announced['px4_own']:
                announced['px4_own'] = True
                self.progress.step('PX4 己方实例', '等待中',
                                   '等实体就绪门（ADR-0038，不是固定延时）')
            if require_air and el > PX4_OWN_HINT_S and not announced['px4_target']:
                announced['px4_target'] = True
                self.progress.step('PX4 目标机实例', '等待中',
                                   '仍在等 air odom / gt 新鲜（ADR-0038 就绪门）')
            pending = [k for k, v in rep.items() if not v]
            if self.workbench is not None:
                self.workbench.pending = pending
            if pending:
                self.progress.raw('  [%.1fs] 未就绪：%s' % (el, ', '.join(pending)))

        ok, rep = self.monitor.wait_ready(self.opts['ready_timeout_s'], require_air,
                                           self.progress, on_wait, process=self.proc)
        self.result['phases']['ready'] = {'ok': ok, 'checks': rep,
                                         'wall_s': round(time.monotonic() - t0, 3),
                                         'ready_timeout_s': self.opts['ready_timeout_s']}
        if startup is not None:
            launch_exit = rep.get('_launch_exit_code')
            why = ('launch exited (code=%s)' % launch_exit if launch_exit is not None else 'readiness timeout')
            startup.safe('bringup_end', startup.end, 'bringup',
                         'stopped' if self._stop_signal else ('passed' if ok else 'failed'),
                         None if ok else why, rep)
            startup.detach(self.monitor.node)
        if self._stop_signal:
            raise common.DemoError('启动过程中收到停止请求', exit_code=130)
        if not ok:
            launch_exit = rep.get('_launch_exit_code')
            missing = [k for k, v in rep.items() if not v and k != '_launch_exit_code']
            if launch_exit is not None:
                message = '启动编排进程提前退出（exit_code=%s）' % launch_exit
                hints = [
                    '失败阶段：world/entities/PX4 启动编排（launch 已退出）',
                    '未就绪项：%s' % (', '.join(missing) or '无（launch 自身失败）'),
                    '最近日志：%s' % launch_log_path(self.run_dir),
                ]
            else:
                message = '整链就绪超时（%.0f s）' % self.opts['ready_timeout_s']
                hints = [
                    '未就绪项：%s' % ', '.join(missing),
                    'PX4 由就绪门驱动（ADR-0038）：典型 20–40 s 就绪；若超 90 s 仍未就绪，'
                    '看日志里 startup_gate 报的"未就绪"项：%s' % launch_log_path(self.run_dir),
                    '常见原因：残留进程 / DDS 段过多 / 端口被占 → ./run_demo.sh doctor',
                ]
            raise common.DemoError(message, hints, exit_code=5,
                                   detail={'ready': rep})
        if require_air:
            self.progress.step('PX4 己方实例', 'OK', 'air odom 新鲜（就绪门通过）')
            self.progress.step('PX4 目标机实例', 'OK', '就绪门通过（own 链路已建立）')
        if self.validation:
            self.result['validation_epoch'] = self.monitor.validation_epoch
            self.progress.step('目标运动就绪', 'OK', '已从起始相位开始运行')
        else:
            self.progress.step('任务层就绪', 'OK', '/agc/task/start 可用且 gt/cmd/odom 新鲜')
        if self.timeline is not None:
            self._timeline('运行就绪：%s' % ', '.join(
                k for k, v in rep.items() if v))
        self._read_runtime_config()

    def _phase_observe(self):
        duration = self.opts.get('duration')
        start = time.monotonic()
        sim_start = self.monitor.sim
        deadline = start + float(duration) if duration else None
        while not self._stop_signal and (deadline is None or time.monotonic() < deadline):
            if self.proc.poll() is not None:
                raise common.DemoError('验证运行中启动编排进程退出', exit_code=5)
            self.monitor.spin(0.1)
        self.result['exit_reason'] = 'stopped' if self._stop_signal else 'duration_limit'
        self.result['phases']['observe'] = {
            'wall_s': round(time.monotonic() - start, 3),
            'sim_start_s': sim_start,
            'sim_end_s': self.monitor.sim,
            'duration_limit_s': duration,
        }
        self._timeline('验证结束（%s）' % self.result['exit_reason'])

    def _phase_start_task(self):
        t0 = time.monotonic()
        ok, msg = self.monitor.start_task(timeout=self.opts['start_timeout_s'])
        self.result['phases']['start'] = {'ok': ok, 'message': msg,
                                          'wall_s': round(time.monotonic() - t0, 3)}
        startup = self.startup_observer
        if startup is not None:
            startup.safe('start_end', startup.end, 'start_transaction',
                         'stopped' if self._stop_signal else ('passed' if ok else 'failed'), None if ok else msg)
        if self.workbench is not None and self._stop_signal:
            raise common.DemoError('任务启动过程中收到停止请求', exit_code=130)
        if not ok:
            raise common.DemoError(
                '/agc/task/start 被拒绝：%s' % msg,
                ['该服务是既有入口，拒绝原因来自 task_manager 的门控（例如 air_hover_timeout）',
                 '看日志：%s' % launch_log_path(self.run_dir)],
                exit_code=6, detail={'start_message': msg})
        self.progress.step('任务启动', 'OK', msg or '/agc/task/start')
        if self.timeline is not None:
            self._timeline('任务启动（既有服务 /agc/task/start）：%s'
                           % (msg or 'success'))

    def _phase_follow(self):
        duration = self.opts.get('duration')
        limit = float(duration) if duration else self.opts['follow_timeout_s']
        t0 = time.monotonic()
        states = []

        def on_state(mon):
            states.append({'t_s': round(time.monotonic() - t0, 2),
                           'state': mon.state_name, 'reason': mon.reason,
                           'dist_m': None if mon.dist_m is None else round(mon.dist_m, 3)})
            dist = '' if mon.dist_m is None else '  目标距离 %.1f m' % mon.dist_m
            if self.panel is not None:
                self.panel.erase()                 # 进度行不能插进方框里
            self.progress.line('当前状态：%s（%s）%s'
                               % (mon.state_name or '?',
                                  status_map.state_by_name(mon.state_name)['text'], dist))
            # 时间线：只在**状态跳变**时记（同一状态刷新不记，避免刷屏）
            # 实测教训：呈现层缺陷曾把整场演示打断（TypeError 冒到 run 外，
            # 进程组仍在跑）。呈现是**旁路**，失败只允许"该产物缺失"，绝不允许终止任务。
            self._safe('timeline', lambda: self.timeline.state(
                mon.state_name, mon.reason, mon.dist_m,
                at=time.monotonic() - self.timeline.t0))
            self._paint(mon, force=True)           # 跳变当帧立刻刷新面板

        def _deadline_hit():
            return duration is not None and (time.monotonic() - t0) >= float(duration)

        while not _deadline_hit():
            self.monitor.spin(0.1)
            if self.monitor.state_name != (states[-1]['state'] if states else None):
                on_state(self.monitor)
            self._paint()                          # 2 Hz 节拍；未到节拍为空操作
            if self._stop_signal:
                break
            if self.monitor.state_name in TERMINALS:
                break
            if time.monotonic() - t0 >= limit:
                break
        reached = self.monitor.state_name in TERMINALS
        self.result['terminal_state'] = self.monitor.state_name or 'ACTIVE'
        self.result['terminal_reason_code'] = self.monitor.reason
        self.result['terminal_reached'] = reached
        self.result['phase1_states'] = states
        self.result['phases']['follow'] = {
            'wall_s': round(time.monotonic() - t0, 3),
            'duration_limit_s': duration,
            'follow_timeout_s': self.opts['follow_timeout_s'],
            'terminal_reached': reached,
            'states_observed': len(states)}
        if self._stop_signal:
            self.result['exit_reason'] = 'interrupted(%s)' % self._stop_signal
            self.progress.line('已被 %s 中断（非终态退出）' % self._stop_signal)
            if self.timeline is not None:
                self._timeline('用户中断（%s）—— 非终态退出，本次不作为成功证据'
                               % self._stop_signal)
            return
        if not reached and _deadline_hit():
            self.result['exit_reason'] = 'duration_limit'
            self.result['duration_branch_taken'] = True
            self.progress.line('已到 --duration %.1fs，主动停止' % float(duration))
            if self.timeline is not None:
                self._timeline('已到 --duration %.1fs 主动停止（exit_reason=duration_limit，'
                               '当前状态 %s，**非终态**）'
                               % (float(duration), self.monitor.state_name or '?'))
            return
        if duration is not None:
            # 终态先于 --duration 到达：**duration_limit 分支未触达**，如实记账
            self.result['duration_branch_taken'] = False
            self.result['duration_not_reached_note'] = (
                '--duration %.1fs 未触达：任务在 %.2fs 先达终态（%s）；'
                '本次**不能**作为 duration_limit 分支的证据'
                % (float(duration), time.monotonic() - t0, self.monitor.state_name))
        if not reached:
            self.result['exit_reason'] = 'follow_timeout'
            raise common.DemoError(
                '等待终态超时（%.0f s），当前状态 %s' % (limit, self.monitor.state_name),
                ['--duration 未设置时的跟随上限是 %.0f s；可用 --duration 延长或 --follow-timeout 调整'
                 % limit,
                 '看日志：%s' % launch_log_path(self.run_dir)],
                exit_code=7)
        self.result['exit_reason'] = 'terminal'
        self.progress.step('终态', self.monitor.state_name,
                           self.monitor.reason or '-')
        self._paint(self.monitor, force=True)

    def _phase_collect(self):
        """在进程组还活着时拍证据，再回收进程组。"""
        t0 = time.monotonic()
        common.update_instance({'state': 'terminating'})
        # 给 run_logger 一小段落 summary + 让 renderer 日志写完（不改变任何判定）
        deadline = time.monotonic() + 3.0
        while not self.validation and time.monotonic() < deadline and self.monitor is not None:
            self.monitor.spin(0.1)
        try:
            import evidence
            self._ev_running = evidence.collect_running(
                self.run_dir, self.result, self.pgid, self._renderer_snapshot)
        except Exception as e:                      # noqa: BLE001 —— 取证不得掩盖主结论
            self._ev_running = {'error': '%s: %s' % (type(e).__name__, e)}
        if self.monitor is not None and self.entities == 'all':
            planner_node = 'hybrid_astar_se2_planner'
            tracker_node = 'ground_policy_rl'
            try:
                from main import ground_algorithm_catalog
                raw = ground_algorithm_catalog()['raw']
                p_key = (self.opts.get('planner') or '').strip() or raw['defaults']['planner']
                t_key = ((self.opts.get('trajectory_tracker') or '').strip()
                         or raw['defaults']['trajectory_tracker'])
                p_spec = raw['planners'].get(p_key) or {}
                t_spec = raw['trajectory_trackers'].get(t_key) or {}
                if p_spec.get('mode') == 'standalone_node' and p_spec.get('executable'):
                    planner_node = str(p_spec['executable']).strip()
                if t_spec.get('mode') == 'standalone_node' and t_spec.get('executable'):
                    tracker_node = str(t_spec['executable']).strip()
            except Exception:                       # noqa: BLE001
                pass
            self.result['runtime_params_evidence'] = self._safe('runtime_params_evidence', lambda:
                evidence.snapshot_node_params(self.monitor, self.run_dir, (
                    'ground_safety_filter', planner_node, 'map_adapter',
                    'scan_self_filter', tracker_node, 'gt_adapter', 'nadir_projection',
                    'ground_odom_adapter', 'ground_drive_relay')))
        reap = self._teardown('validation' if self.validation else 'terminal')
        self.result['phases']['collect'] = {'reap': reap,
                                            'wall_s': round(time.monotonic() - t0, 3)}

    def _teardown(self, reason):
        if self.proc is None:
            return None
        # 失败 / 中断路径也要**先**在进程组还活着时拍证据（否则只剩 launch.log）
        if self._ev_running is None:
            try:
                import evidence
                self._ev_running = evidence.collect_running(
                    self.run_dir, self.result, self.pgid, self._renderer_snapshot)
            except Exception as e:                  # noqa: BLE001
                self._ev_running = {'error': '%s: %s' % (type(e).__name__, e)}
        if self.progress is not None:
            self.progress.line('回收进程组 %s（SIGINT → 轮询 → SIGKILL）' % self.pgid)

        def on_tick(n, t):
            self.progress and self.progress.line(
                '  仍在退出：%d 个进程（%.1fs）' % (n, t))

        if self.startup_observer is not None:
            self._safe('startup_before_teardown', self.startup_observer.before_teardown)
        reap = self.process_scope.reap(
            self.proc, self.pgid, owner=self.cleanup_expected, on_tick=on_tick,
            orphan_cleanup=lambda: common.reap_orphan_processes(
                expected=self.cleanup_expected, keep_pgids={os.getpgrp()}))
        self.result['reap'] = reap
        if self.log_fh is not None:
            self.log_fh.flush()
            self.log_fh.close()
            self.log_fh = None
        common.update_instance({'state': 'reaped' if reap['confirmed'] else 'leaked',
                                'reap_confirmed': reap['confirmed']})
        if self.progress is not None:
            self.progress.step('回收进程组', 'OK' if reap['confirmed'] else 'FAIL',
                               '已清理 %d 个进程，剩余 %d 个（%.1fs）'
                               % (reap['cleaned_count'], len(reap['members_after']),
                                  reap['wall_s']))
        return reap

    # -- 证据落盘 --
    def _read_runtime_config(self):
        path = os.path.join(self.run_dir, 'config', 'scene_manifest.json')
        manifest = common.read_json(path)
        if not manifest:
            return
        effective = manifest.get('effective_params', {})
        runtime = manifest.get('runtime', {})
        self.result.update(
            world_map=effective.get('world_map'),
            target_motion=(effective.get('target_driver') or {}).get('motion'),
            observe_yaw_mode=(effective.get('observe_yaw_mode') or {}).get('effective'),
            runtime=runtime,
            scene_manifest_path=path)
        if isinstance(manifest.get('fidelity'), dict):
            self.result['fidelity'] = manifest['fidelity']
        if self.lock_fd is not None:
            common.update_instance({'world_map': self.result['world_map'],
                                    'observe_yaw_mode': self.result['observe_yaw_mode']})

    def _finalize(self, exit_code):
        code = exit_code
        reap_failed = self.result.get('reap', {}).get('confirmed') is False
        if reap_failed and code == 0:
            code = 3
            self.result['exit_reason'] = 'cleanup_unconfirmed'
        self._read_runtime_config()
        # 1) 进程/渲染/窗口证据（GUI 形态必须齐；headless 如实标 not_applicable）
        try:
            import evidence
            ev = evidence.collect_final(self.run_dir, self.result,
                                        getattr(self, '_ev_running', None),
                                        getattr(self, '_renderer_snapshot', None))
            self.result['evidence'] = ev
            renderer = (ev.get('renderer') or {}).get('renderer')
            if code == 0 and self._uses_unapproved_software(renderer):
                code = 8
                self.result['exit_reason'] = 'unapproved_software_renderer'
            unexpected = ev['launch_log'].get('unexpected_child_exits', [])
            if unexpected and code == 0:
                code = 8
                self.result['exit_reason'] = 'unexpected_child_exit'
        except Exception as e:                     # noqa: BLE001 —— 取证不得掩盖主结论
            self.result['evidence'] = {'error': '%s: %s' % (type(e).__name__, e)}
        # 2) summary
        path, doc, why = (None, None, None)
        summary_incompatible = False
        if not self.validation:
            try:
                path, doc, why = find_summary(getattr(self, '_logger_campaign_root', None),
                                              self.result.get('logger_run_id'))
            except SummarySchemaError as exc:
                why = str(exc)
                summary_incompatible = True
                if code == 0:
                    code = 8
                    self.result['exit_reason'] = 'summary_schema_mismatch'
                if self.progress is not None:
                    self.progress.line(f'摘要版本不兼容：{why}')
        self.result['summary_path'] = path
        self.result['summary_error'] = why or None
        if doc is not None:
            self.result['summary'] = summary_slice(doc)
            if self.result.get('fidelity') is not None and doc.get('fidelity') != self.result['fidelity']:
                self.result['summary_error'] = 'summary fidelity does not match this run’s scene manifest'
                if code == 0:
                    code = 8
                    self.result['exit_reason'] = 'summary_fidelity_mismatch'
            src = os.path.join(self.run_dir, 'run-artifacts')
            common.ensure_dir(src)
            import shutil
            for sub in ('metrics', 'config'):
                s = os.path.join(os.path.dirname(os.path.dirname(path)), sub)
                d = os.path.join(src, sub)
                if os.path.isdir(s) and not os.path.isdir(d):
                    shutil.copytree(s, d)
            self.result['run_artifacts'] = os.path.join(self.run_dir, 'run-artifacts')
        # 3) 复现信息 + 结果（先落退出码，判定说明的脚注要引用它）
        self.result['finished_at'] = common.now_iso()
        self.result['exit_code'] = code
        # 4) 终态判定说明（**指标只来自 summary，阈值只来自本 run 的 params_applied.yaml**）
        if self.validation:
            self.result['verdict'] = 'not_applicable'
            if self.timeline is not None:
                self.result['timeline'] = self._safe('timeline', lambda: self.timeline.close())
            if self.panel is not None:
                self.result['panel'] = self._safe('panel', lambda: self.panel.finish())
        else:
            self._final_explanation(path, doc, code)
            self.result['verdict'] = (self.expected_terminal
                                      if not summary_incompatible and
                                      self.result.get('terminal_state') == self.expected_terminal
                                      else 'not_met')
        if self.workbench is not None:
            self.result['workbench_modules'] = self.workbench.modules()
        self._save_startup_observation()
        self._safe('blackbox_finalize', lambda: self._finalize_blackbox(doc, code))
        common.write_json(os.path.join(self.run_dir, 'result.json'), self.result)
        if self.workbench is None:
            self._write_markdown(code)
        if self.lock_fd is not None:
            final_state = 'leaked' if reap_failed else ('finished' if code == 0 else 'failed')
            common.release_instance(self.lock_fd, final_state=final_state)
            self.lock_fd = None
        if self.progress is not None:
            if self.result.get('summary_path'):
                self.progress.line('结果：%s' % os.path.relpath(
                    self.result['summary_path'], common.ROOT))
            self.progress.line('证据：%s' % os.path.relpath(self.run_dir, common.ROOT))
            self.progress.close()
        return code

    def _final_explanation(self, summary_path, summary_doc, exit_code=None):
        """打印 + 落盘终态判定说明；并把时间线的摘要补充说明与面板收尾一次做完。"""
        config_path = None
        if summary_path:
            config_path = os.path.join(os.path.dirname(os.path.dirname(summary_path)),
                                       'config', 'params_applied.yaml')
        try:
            thresholds = verdict.load_thresholds(config_path)
            explained = verdict.explain(
                summary_doc, thresholds,
                terminal_state=self.result.get('terminal_state'),
                terminal_reason=self.result.get('terminal_reason_code'),
                summary_path=summary_path, expected_terminal=self.expected_terminal)
            text = '\n'.join(explained['lines'])
            with open(os.path.join(self.run_dir, 'terminal_explanation.txt'), 'w',
                      encoding='utf-8') as f:
                f.write(text + '\n')
            self.result['terminal_explanation'] = {
                'path': os.path.join(self.run_dir, 'terminal_explanation.txt'),
                'fields': explained['fields']}
            self.progress.block(explained['lines'])
            if self.timeline is not None:
                for note in timeline_mod.summary_notes(summary_doc):
                    self._safe('timeline', lambda n=note: self.timeline.summary_note(n))
        except Exception as e:                     # noqa: BLE001 —— 解释失败不得掩盖主结论
            self.result['terminal_explanation'] = {
                'error': '%s: %s' % (type(e).__name__, e),
                'note': '判定说明生成失败（如实记账，不伪造解释）'}
            self.progress.line('判定说明生成失败：%s: %s'
                               % (type(e).__name__, e))
        finally:
            if self.timeline is not None:
                self.result['timeline'] = self._safe('timeline', lambda: self.timeline.close(extra={
                    '终态': self.result.get('terminal_state') or '-',
                    '退出码': exit_code if exit_code is not None
                    else self.result.get('exit_code', '待定'),
                    'summary': os.path.relpath(summary_path, common.ROOT) if summary_path else '无',
                }))
            if self.panel is not None:
                self.result['panel'] = self._safe('panel', lambda: self.panel.finish(extra={
                    '终态': self.result.get('terminal_state') or '-',
                }))

    def _start_blackbox(self, run_id):
        lib_dir = os.path.join(common.ROOT, 'scripts', 'lib')
        if lib_dir not in sys.path:
            sys.path.insert(0, lib_dir)
        import blackbox as agc_blackbox

        mode = agc_blackbox.parse_blackbox_mode(self.opts.get('blackbox_mode'), default='ring')
        if mode == 'off':
            self._blackbox = None
            return
        window_s = self.opts.get('blackbox_window_s')
        grids = self.opts.get('blackbox_include_grids', False)
        params = self.launch_config.parameters
        step_mode = params.get('step_mode', self.opts.get('step_mode', 'realtime'))
        rec = agc_blackbox.BlackboxRecorder(
            mode=mode,
            bag_name=run_id,
            ring_window_s=(window_s if window_s is not None
                           else agc_blackbox.DEFAULT_RING_WINDOW_S),
            env=self.sim_env, include_grids=grids, step_mode=step_mode,
            command_source=params.get('command_source', 'rl'),
            direct_output_dir=(os.path.join(self.run_dir, 'bags', run_id)
                               if mode == 'always' else None),
        )
        info = rec.start()
        self._blackbox = rec
        self.result['blackbox_start'] = info

    def _finalize_blackbox(self, summary_doc, exit_code):
        lib_dir = os.path.join(common.ROOT, 'scripts', 'lib')
        if lib_dir not in sys.path:
            sys.path.insert(0, lib_dir)
        import blackbox as agc_blackbox

        rec = getattr(self, '_blackbox', None)
        ev = self.result.get('evidence') or {}
        unexpected = (ev.get('launch_log') or {}).get('unexpected_child_exits', []) if isinstance(ev, dict) else []
        if rec is not None:
            bag_report = rec.finish(
                os.path.join(self.run_dir, 'bags'),
                terminal_state=self.result.get('terminal_state'),
                reason_code=self.result.get('terminal_reason_code'),
                exit_code=exit_code,
                unexpected_child_exits=unexpected, metrics_dir=os.path.join(self.run_dir, 'metrics'),
                summary_doc=summary_doc,
            )
            self._blackbox = None
        else:
            bag_report = {'mode': 'off', 'persisted': False, 'bag_dir': None,
                          'mcap_files': [], 'total_bytes': 0, 'trigger_reasons': []}
        ulog_report = agc_blackbox.collect_px4_ulogs(
            os.path.join(self.run_dir, 'px4_logs'),
            agc_root=common.ROOT,
            px4_run_root=getattr(self, 'px4_run_root', None),
            wall_start_unix_s=float(self.result.get('wall_start_unix') or 0.0),
        )
        if bag_report.get('persisted') or ulog_report.get('count', 0) > 0:
            self.result['blackbox'] = agc_blackbox.write_blackbox_manifest(
                self.run_dir,
                bag_report=bag_report,
                ulog_report=ulog_report,
                scene=str(self.opts.get('scene') or ''),
                seed=common.DEFAULT_SEED,
                terminal_state=self.result.get('terminal_state'),
                reason_code=self.result.get('terminal_reason_code'),
            )
        else:
            self.result['blackbox'] = {'bag': bag_report, 'px4_ulogs': ulog_report}

    def _write_markdown(self, code):
        from report import write_report

        write_report(self.result, code)
