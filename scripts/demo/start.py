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

**脚本固定**（不暴露）：`seed=0`、`viz:=true`、`command_source=rl`、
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
import re
import secrets
import signal
import subprocess
import time

import common
import dds_transport
import panel
import status_map
import timeline as timeline_mod
import verdict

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
    prefix = '-s -r -v 3 --headless-rendering ' if headless else '-r -v 3 '
    return prefix + common.WORLD_SDF


def viz_enabled(headless):
    """RViz 语义叠加层：GUI 与 headless **都起**（固定、不暴露开关）。

  语义层（viz_markers + rviz2 + static_tf）是 `/agc/obstacles` / `/agc/map` 等感知产物的
  唯一可视化载体；headless 只是不给 gz 渲染客户端（`-s`），RViz 作为独立窗口照常工作。
  代价：纯服务器无 DISPLAY 时 RViz 会空转/报错，且多占约 350 MB —— 用户明确接受，
  不提供 `--viz` 之类开关（避免路线分支与产物口径歧义）。
    """
    return True


def launch_argv(*, backend, scene, world_map, headless, extra=(), px4_run_root=None,
                gui_render_backend='auto', spawn_verify_timeout_s=None,
                startup_reset_max_attempts=None, startup_reset_timeout_s=None,
                entities=None, target_motion=None, planner=None, trajectory_tracker=None,
                air_follower=None, air_controller=None,
                evidence_config_dir=None, safety_enforce=None):
    """组装 `ros2 launch agc_task main.launch.py …`（**不改**任何参数语义，只透传）。

 `px4_run_root`：PX4 每实例可写运行根（[ADR-0020 (d)](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#top)）。
 demo 传入本 run 的 `<run_dir>/px4`，让 own / target 各占独立 `-w` 目录；缺省 `None`
 时**不传**该参数，保持既有命令行逐字不变（`scripts/tools/episode_runner.py` 等调用方不受影响）。

    `gui_render_backend`：GUI 渲染后端（[ADR-0021](../../docs/adr/0021-gui-headless-equivalence.md#top)(d)），
 透传 `main.launch.py` 的同名参数。2026-11-05 前此处**写死 `auto`**，导致 `run_demo.sh`
 **无任何途径**切换后端——既不能做渲染对照，出问题也不能回退 software 让演示可见。
    """
    argv = ['ros2', 'launch', 'agc_task', 'main.launch.py',
            'backend:=%s' % backend,
            'scene:=%s' % scene,
            'seed:=%d' % common.DEFAULT_SEED,
            'gz_args:=%s' % gz_args(headless),
            # 的 RViz 叠加能力（GUI 纯场景 + RViz 语义层）；headless 不需要 → false
            'viz:=%s' % ('true' if viz_enabled(headless) else 'false'),
            'gui_render_backend:=%s' % gui_render_backend,
            'agc_root:=%s' % common.ROOT]
    # **只在用户显式指定地图时才传 `world_map`**（2026-11-11 实测 bug）。
    #
    # `main.launch.py` 的地图解析是**两级**（`scene_loader.load_scene`）：
    #   launch 显式非空 > 场景登记(`scenarios.yaml` 的 `world_map:`) > 缺省空地。
    # 改造前这里**无条件**传 `world_map:=yard`（`common.DEFAULT_MAP`），
    # 于是"显式"永远成立 ⇒ **场景登记的地图永远不生效**，而且没有任何提示。
    # 实测后果：`--scene dense_scene`（登记 `world_map: dense_map`）实际跑在 `yard` 上，
    # 感知帧数 0、地图 occupied=0，而场景名与期望终态看起来都"正常"。
    # 这与"路线分支治理"要防的静默漂移是同一类：配置写了、运行时不生效。
    #
    # 现在空串 ⇒ **不传该参数**，让场景登记生效；非空 ⇒ 用户显式覆盖（优先级不变）。
    # 世界 spawn 门限（数值，非路线分支）：只在调用方**显式**给出时才传，
    # 否则沿用 main.launch.py 的 60 s 默认值（既有行为不变）。
    if spawn_verify_timeout_s is not None:
        argv.append('spawn_verify_timeout_s:=%g' % float(spawn_verify_timeout_s))
    # 复位就绪门的上界（数值，非路线分支）：只在显式给出时才传。
    if startup_reset_max_attempts is not None:
        argv.append('startup_reset_max_attempts:=%d' % int(startup_reset_max_attempts))
    if startup_reset_timeout_s is not None:
        argv.append('startup_reset_timeout_s:=%g' % float(startup_reset_timeout_s))
    if px4_run_root:
        argv.append('px4_run_root:=%s' % px4_run_root)
    if world_map:
        argv.append('world_map:=%s' % world_map)
    for name, value in (('entities', entities), ('target_motion', target_motion),
                        ('planner', planner), ('trajectory_tracker', trajectory_tracker),
                        ('air_follower', air_follower), ('air_controller', air_controller),
                        ('evidence_config_dir', evidence_config_dir)):
        if value:
            argv.append(f'{name}:={value}')
    # 安全层**执行开关**（ADR-0045 (k)）：只有**显式关闭**时才传，保证默认命令行逐字不变。
    if safety_enforce is False:
        argv.append('safety_enforce:=false')
    argv.extend(extra)
    return argv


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
    """`start_new_session=True` → 独立进程组；Popen 后**立即**取 PGID（防 leader 先死）。"""
    common.ensure_dir(os.path.dirname(log_path))
    fh = open(log_path, 'w')
    fh.write('# run_demo start %s\n' % common.now_iso())
    fh.write('# argv: %s\n' % ' '.join(argv))
    fh.write('# cwd: %s\n' % common.ROOT)
    fh.flush()
    proc = subprocess.Popen(argv, cwd=common.ROOT, env=env,
                            stdout=fh, stderr=subprocess.STDOUT,
                            start_new_session=True)
    try:
        pgid = os.getpgid(proc.pid)
    except ProcessLookupError:
        pgid = None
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
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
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
        self.node.create_subscription(Clock, '/clock', self._on_clock, 1)
        self.node.create_subscription(PoseStamped, '/agc/gt/target_uav', self._on_gt_tgt, 10)
        if entities != 'target':
            self.node.create_subscription(Odometry, '/agc/air/odom', self._on_air, 10)
        if entities == 'all':
            self.node.create_subscription(AgcTaskState, '/agc/task/state', self._on_state, 20)
            self.node.create_subscription(PoseStamped, '/agc/gt/agc_car', self._on_gt_car, 10)
            self.node.create_subscription(TwistStamped, '/agc/ground/cmd_vel', self._on_cmd, 20)
            self.node.create_subscription(Odometry, '/agc/ground/odom', self._on_ground_odom, 30)
            self.node.create_subscription(Bool, '/agc/ground/odom_valid', self._on_odom_valid, 10)
            # latched 发布端（map_adapter 用 transient_local），订阅端同为 transient_local 才收得到首帧。
            self.node.create_subscription(
                Bool, '/agc/map/valid', self._on_map_valid,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE))
            self.cli = self.node.create_client(Trigger, '/agc/task/start')
        else:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.node.create_subscription(
                String, '/agc/sim/validation_epoch', self._on_validation_epoch, qos)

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
        if m.state_name in TERMINALS and self.terminal_wall is None:
            self.terminal_wall = time.monotonic()

    def _on_clock(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9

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
        if not self.cli.wait_for_service(timeout_sec=timeout):
            return False, 'service unavailable'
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
    doc = common.read_json(path)
    if not isinstance(doc, dict):
        return None, None, 'summary.json 存在但无法解析：%s' % path
    if doc.get('run_id') != run_id:
        return None, None, 'summary.json 的 run_id 与本次启动不符：%s' % path
    return path, doc, ''


# 演示关心的 summary 字段（不做第二套判定，只做**呈现 + 一致性核对**）
SUMMARY_KEYS = (
    'run_id', 'episode_id', 'seed', 'scenario', 'terminal_state',
    'terminal_state_latched', 'terminal_reason_code', 'reason_code',
    'duration_s', 'duration_kind', 'sim_start_s', 'sim_end_s', 'rtf',
    'odom_valid_ratio', 'cmd_vel_rate_hz', 'reset_retries', 'reset_failed', 'startup_reset',
    'shield_infeasible_rate', 'reset_failure_rate', 'ticks_total', 'ticks_triggered',
    'collision_count', 'contact_msgs_received', 'visibility_metrics', 'episode_window_metrics',
    'command_attribution', 'ground_motion_metrics', 'resource_metrics',
    'git_commit', 'not_applicable', 'evaluation_applicable',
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
            self._phase_launch()
            self.progress.boot_stage('world', 'ready', reason='launch process started')
            self.progress.boot_stage('readiness', 'start')
            self._workbench_stage('readiness')
            self._phase_wait_ready()
            self.progress.boot_stage('readiness', 'ready', reason='all freshness checks passed')
            if self.workbench is not None:
                self.workbench.pending = []
            if not self.validation:
                self.progress.boot_stage('task', 'start')
                self._workbench_stage('task')
                self._phase_start_task()
                self.progress.boot_stage('task', 'ready', reason='task start service accepted')
            self._workbench_stage('running')
            if self.validation:
                self._phase_observe()
            else:
                self._phase_follow()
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
            self._teardown('error')
            self._finalize(exit_code=code)
            return code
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
        self._finalize(exit_code=code)
        return code

    # -- 各阶段 --
    def _phase_launch(self):
        # GUI 形态：**启动之前**拍 renderer 日志快照（逐 run 有界证据的起点）
        if not self.opts['headless']:
            try:
                import evidence
                self._renderer_snapshot = evidence.snapshot_renderer_log()
            except Exception:                       # noqa: BLE001
                self._renderer_snapshot = None
        # PX4 每实例可写运行根固定落本 run 目录：own(0)/target(1)/warmup(3) 各占独立 `-w`
        # 目录，不再共用共享 build 的 `rootfs/`（否则 parameters.bson 互相覆写 → EKF 失锁 →
        # 目标机不 ARM）。见 common.px4_run_root 的证据说明。
        self.px4_run_root = common.px4_run_root(self.run_dir)
        argv = launch_argv(backend=self.opts['backend'], scene=self.opts['scene'],
                          world_map=self.opts['map'], headless=self.opts['headless'],
                          extra=self.opts.get('extra') or (),
                          px4_run_root=self.px4_run_root,
                          gui_render_backend=self.opts.get('gui_render_backend') or 'auto',
                          spawn_verify_timeout_s=self.opts.get('spawn_verify_timeout_s'),
                          startup_reset_max_attempts=self.opts.get('startup_reset_max_attempts'),
                          startup_reset_timeout_s=self.opts.get('startup_reset_timeout_s'),
                          entities=self.entities, target_motion=self.opts.get('target_motion'),
                          planner=self.opts.get('planner'),
                          trajectory_tracker=self.opts.get('trajectory_tracker'),
                          air_follower=self.opts.get('air_follower'),
                          air_controller=self.opts.get('air_controller'),
                          safety_enforce=self.opts.get('safety_enforce'),
                          evidence_config_dir=os.path.join(self.run_dir, 'config'))
        launch_params = dict(arg.split(':=', 1) for arg in argv[4:] if ':=' in arg)
        date, clock = time.strftime('%Y%m%d-%H%M%S').split('-')
        run_id = launch_params.get('run_id_override') or '%s-%s-%s-%s-%04d' % (
            date, launch_params['scene'], launch_params['seed'], clock, secrets.randbelow(10000))
        if re.fullmatch(r'[A-Za-z0-9_-]+', run_id) is None:
            raise common.DemoError('无效的记录器 run ID：%r' % run_id)
        campaign_root = os.path.join(launch_params['agc_root'], 'experiments', 'mission-eval')
        if os.path.lexists(os.path.join(campaign_root, run_id)):
            raise common.DemoError('记录器 run ID 已存在：%s' % run_id)
        if not launch_params.get('run_id_override'):
            argv.append('run_id_override:=%s' % run_id)
        self.result['launch_argv'] = argv
        self.result['px4_run_root'] = self.px4_run_root
        self.result['launch_env'] = {
            k: v for k, v in launch_env().items()
            if k in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_DOMAIN_ID',
                     'GZ_SIM_SYSTEM_PLUGIN_PATH', 'DISPLAY')}
        # 先登记实例（含运行目录 / 监督 PID），再 Popen —— 保证 stop / Ctrl-C 一定能按 PGID 找到
        self.lock_fd, _doc = common.acquire_instance(
            self.run_dir, mode=self.result['mode'], backend=self.opts['backend'],
            scene=self.opts['scene'], world_map=self.opts['map'],
            seed=common.DEFAULT_SEED, observe_yaw_mode=None)
        t0 = time.monotonic()
        # 预览模式（--dry-run / 故障注入用）：只写证据，不起进程
        if self.opts.get('dry_run'):
            self.progress.step('启动仿真世界', 'SKIP', 'dry-run：只落参数与证据')
            self.result['phases']['launch'] = {'dry_run': True, 'wall_s': 0.0,
                                               'argv': argv}
            raise common.DemoError('dry-run 完成（未启动任何进程）',
                                   ['去掉 --dry-run 即为真实演示'], exit_code=0)
        self.proc, self.pgid, self.log_fh = start(
            argv, launch_env(), launch_log_path(self.run_dir))
        self.result['run_id'] = run_id
        if not self.validation:
            self.result['logger_run_id'] = run_id
            self._logger_campaign_root = campaign_root
        common.update_instance({'state': 'running', 'launch_pid': self.proc.pid,
                                'launch_pgid': self.pgid})
        self.result['launch_pid'] = self.proc.pid
        self.result['launch_pgid'] = self.pgid
        self.result['phases']['launch'] = {'argv': argv, 'pid': self.proc.pid,
                                          'pgid': self.pgid, 'wall_s': round(time.monotonic() - t0, 3)}
        self.progress.step('启动仿真世界', 'OK', 'pgid %s' % self.pgid)
        if self.timeline is not None:
            self._timeline('启动仿真世界（后端 %s / 场景 %s / 地图 %s，pgid %s）'
                           % (self.opts['backend'], self.opts['scene'],
                              self.opts['map'], self.pgid))
        if self.opts['backend'] == 'full':
            self.progress.raw('# PX4 就绪门：实体就绪 → own → own air odom 新鲜 → target'
                              '（ADR-0038；典型 20–40 s）')

    def _phase_wait_ready(self):
        self.monitor = TaskMonitor(self.entities, self.result['run_id']) if self.validation else TaskMonitor()
        self.monitor.cancelled = lambda: bool(self._stop_signal)
        if self.workbench is not None:
            self._safe('workbench_subscription', lambda: self.workbench.attach(self.monitor))
            self.monitor.workbench_observer = lambda monitor: self._safe(
                'workbench', lambda: self.workbench.tick(monitor))
        require_air = self.opts['backend'] == 'full' and self.entities != 'target'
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

        reap = common.reap_process_group(self.pgid, on_tick=on_tick, proc=self.proc)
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
        if self.lock_fd is not None:
            common.update_instance({'world_map': self.result['world_map'],
                                    'observe_yaw_mode': self.result['observe_yaw_mode']})

    def _finalize(self, exit_code):
        code = exit_code
        self._read_runtime_config()
        # 1) 进程/渲染/窗口证据（GUI 形态必须齐；headless 如实标 not_applicable）
        try:
            import evidence
            ev = evidence.collect_final(self.run_dir, self.result,
                                        getattr(self, '_ev_running', None),
                                        getattr(self, '_renderer_snapshot', None))
            self.result['evidence'] = ev
            unexpected = ev['launch_log'].get('unexpected_child_exits', [])
            if unexpected and code == 0:
                code = 8
                self.result['exit_reason'] = 'unexpected_child_exit'
        except Exception as e:                     # noqa: BLE001 —— 取证不得掩盖主结论
            self.result['evidence'] = {'error': '%s: %s' % (type(e).__name__, e)}
        # 2) summary
        path, doc, why = (None, None, None)
        if not self.validation:
            path, doc, why = find_summary(getattr(self, '_logger_campaign_root', None),
                                          self.result.get('logger_run_id'))
        self.result['summary_path'] = path
        self.result['summary_error'] = why or None
        if doc is not None:
            self.result['summary'] = summary_slice(doc)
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
                                      if self.result.get('terminal_state') == self.expected_terminal
                                      else 'not_met')
        if self.workbench is not None:
            self.result['workbench_modules'] = self.workbench.modules()
        common.write_json(os.path.join(self.run_dir, 'result.json'), self.result)
        if self.workbench is None:
            self._write_markdown(code)
        if self.lock_fd is not None:
            common.release_instance(self.lock_fd,
                                    final_state='finished' if code == 0 else 'failed')
            self.lock_fd = None
        if self.progress is not None:
            if self.result.get('summary_path'):
                self.progress.line('结果：%s' % os.path.relpath(
                    self.result['summary_path'], common.ROOT))
            self.progress.line('证据：%s' % os.path.relpath(self.run_dir, common.ROOT))
            self.progress.close()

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

    def _write_markdown(self, code):
        from report import write_report

        write_report(self.result, code)
