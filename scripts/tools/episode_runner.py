#!/usr/bin/env python3
"""episode_runner —— 整链评估 runner。

对每个 `(scene, seed)`：起 `main.launch.py backend:=lightweight scene:=<scene> seed:=<seed>` → 调
`/agc/task/start` → 追踪 `/agc/task/state` 至终态或超时 → SIGINT 拆除（令 run_logger 落
`summary.json`）。汇总每回合 `metrics/summary.json` 为 campaign 报告（含 两指标），
落 `experiments/<campaign>/<run_id>/`（实验产物规范）。

`task_manager` 只做单 episode；批量由本 runner 驱动。

区分三类时间口径（互不冒充）—— mission_sim_budget（task_manager 的仿真时钟
超时）/ episode_wall_watchdog（本 runner 墙钟看门狗，超时判 infra、不算成功）/
process_wall_duration（run_logger 进程时长）；并以 RTF（仿真增量 / 墙钟增量）与起止事件
记录 run 证据，供不同 RTF 的成功率 / 耗时可比。

用法：
  python3 scripts/tools/episode_runner.py --scenes custom,timeout_check --seeds 0
  python3 scripts/tools/episode_runner.py --all --seeds 0,1
"""

import argparse
import errno
import json
import math
import os
import signal
import socket
import sys
import time
from datetime import datetime
from uuid import uuid4

import yaml
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry

from agc_msgs.msg import AgcTaskState, GroundSafetyStatus
from std_srvs.srv import Trigger
from std_msgs.msg import Bool
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# P0（T3）：GUI renderer 证据按 run 有界（snapshot + probe），不再读共享日志“最近一次”。
import gui_renderer_evidence  # noqa: E402

# P0-3：黑盒 MCAP 环形录包 + 双机 PX4 `.ulg` 自动回收 + PlotJuggler 联合清单
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'lib'))
import blackbox as agc_blackbox  # noqa: E402
import runtime_envelope  # noqa: E402
from simulation import (  # noqa: E402
    LAUNCH_FILE as LAUNCH, ProcessScope, SimulationConfig, launch_values, spawn as spawn_simulation,
    unused_run_dir, validate_run_id,
)
from startup_timeline import PATH_ENV, StartupTimeline  # noqa: E402
from summary_schema import load_summary  # noqa: E402

# DDS 发现范围 / 传输的**配置文件**（2026-11-04）：原先写死 LOCALHOST，在 `lo` 无组播的
# 机器上整链零送达。判据见 docs/conventions/整链排障速查.md#dds-transport。
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'demo'))
import common as lifecycle  # noqa: E402
import dds_transport as demo_dds  # noqa: E402
from evidence import launch_log_evidence_at  # noqa: E402
import worker_isolation  # noqa: E402

from agc_sim.render_fidelity import (  # noqa: E402
    COMPAT_FIDELITY_PRESET, EVALUATION_PRESETS, FIDELITY_PRESETS, resolve_fidelity_preset,
)

# episode 结束判定 / 预算口径的**配置文件** = `agc_rl.termination`
# （训练 adapter 与评估 adapter 共用同一判定，判据：摘要与 adapter end/reason 一致）。
from agc_rl.termination import (  # noqa: E402
    TERMINALS,
    TIME_BUDGETS,
    classify_episode_outcome,
    classify_acceptance_layers,
    summarize_metrics,
    build_time_evidence,
)

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))

# 就绪门槛用到的真值旁路话题（与 scenario_reset 默认一致）与新鲜窗口。
GT_CAR_TOPIC = '/agc/gt/agc_car'
GT_TARGET_TOPIC = '/agc/gt/target_uav'
GT_FRESH_S = 1.0
# ADR-0027：整链就绪门——own PX4 的 `/agc/air/odom` 必须在 start 前流动。
# own PX4 错峰到 25 s 后，若仍按地面门 start，task_manager 的 `air/reset_phase`
# 会在空中 lifecycle 就绪前被调用 → `service unavailable` → 状态保持 IDLE（cold-02 实测）。
AIR_ODOM_TOPIC = '/agc/air/odom'
AIR_FRESH_S = 1.0

# / 取证：地面里程计有效位——task_manager 的 start 门**要求** `odom_valid==true`；
# full 链下它由 ground_odom_adapter 晚到（实测曾被 task_manager 以 `odom_invalid` 拒 start）。
ODOM_VALID_TOPIC = '/agc/ground/odom_valid'

# ADR-0038：感知地图的**知识时效**也是启动就绪判据。
# `/agc/map/valid` 在首帧有效地图到达前恒为 false（`publishValid(geometry_ok_ && knowledge_current())`，
# map_adapter.cpp:1650）。若不等它，任务会在"感知尚未产出任何地图"时启动，安全层随后
# 逐拍落 `MAP_INVALID`（实测一轮 10.2 s / 222 拍），规划器也逐拍拒绝 —— 那是**启动时序**
# 问题，不该以"运行期失效"的形态进入任务窗口。同样只观察事实，不猜秒数。
MAP_VALID_TOPIC = '/agc/map/valid'

# 命令链回环门槛——`/agc/ground/cmd_vel`（唯一执行口输出）新鲜即命令链已活。
CMD_TOPIC = '/agc/ground/cmd_vel'
CMD_FRESH_S = 1.0

# 受限进程组回收的时间预算（SIGINT 优雅 → SIGKILL 强杀，各步 wait 确认退出）。
REAP_SIGINT_S = 8.0
REAP_SIGKILL_S = 4.0


def _num_str(v):
    """数值 / not_applicable（None 或字符串）统一格式化，避免 %.3f 对 None 抛异常。"""
    return ('%.3f' % v) if isinstance(v, (int, float)) else 'n/a'

# 缺省轻量后端；实际标注一律取 episode / CLI 的 backend，不能用该常量冒充 full 链。
BACKEND = 'lightweight'

# PASS 只绑定 episode 的明确命题；轻量 PASS ≠ 整链 / GUI 验收。
def full_chain_note(backend):
    if backend == 'full':
        return ('本报告 backend=full（main.launch.py 双 PX4 整链）；pass 仅绑定本报告的明确命题，'
                'headless 结果**不代表** GUI 验收（契约 #hc-3）。')
    return ('本报告 backend=lightweight（main.launch.py 轻量栈：m0_skeleton+link_loss_gate+link_loss_monitor，'
            '无 PX4/空中链路）；pass 仅绑定本报告的明确命题，**不代表**整链 / GUI 验收（契约 #hc-3）。')


FULL_CHAIN_NOTE = full_chain_note(BACKEND)


def build_proposition(backend, mode, scene, expected_terminal, expected_reason):
    """由 expected_terminal/expected_reason/backend 生成**明确验收命题**（pass 与命题强绑定）。"""
    if backend == BACKEND:
        head = '轻量栈（m0_skeleton+link_loss_gate+link_loss_monitor，%s）' % mode
        tail = '（非整链 / 非 GUI 验收）'
    else:
        head = '整链 main.launch.py backend:=full（双 PX4，%s）' % mode
        tail = ''
    term = expected_terminal or '?'
    if expected_reason:
        term = '%s(%s)' % (term, expected_reason)
    return '%s在 %s 达 %s%s' % (head, scene, term, tail)


def build_coverage(mode, episodes, backend=None):
    """coverage 汇总块——逐轴给 value + evidence（出处）。未覆盖轴如实标注。"""
    started = [e for e in episodes if e.get('started')]
    motions = sorted({e.get('target_motion') for e in episodes if e.get('target_motion')})
    terminals = sorted({e.get('terminal_state') for e in episodes if e.get('terminal_state')})
    if backend is None:
        backends = sorted({e.get('backend') for e in episodes if e.get('backend')})
        if len(backends) != 1:
            raise ValueError('混合 backend campaign 须显式逐臂分组，不得合并成单一覆盖标注')
        backend = backends[0]
    full = backend == 'full'
    return {
        'backend': {'value': backend,
                    'evidence': 'episode_runner 起 main.launch.py backend:=%s（%s）' % (
                        backend, '双 PX4 / 空中链路' if full else 'm0_skeleton+link_loss_gate+link_loss_monitor；无 PX4/空中链路')},
        'gui': {'value': mode, 'evidence': '--mode（headless / gui）'},
        'task_start': {'value': '%d/%d episodes started' % (len(started), len(episodes)),
                       'evidence': '每 episode /agc/task/start Trigger 响应（started + start_message）'},
        'own_takeover': {'value': 'covered' if full else 'not_applicable',
                         'evidence': ('整链含 takeoff_controller / /agc/air/release_control'
                                      if full else '轻量栈不含空中链路：无 takeoff_controller / '
                                      '/agc/air/release_control（本轴 N/A，未覆盖）')},
        'target_motion': {'value': motions,
                          'evidence': 'scenarios.yaml 场景登记轴 axes.target_motion'},
        'real_terminal': {'value': terminals,
                          'evidence': '每 episode terminal_state（/agc/task/state 观测）'},
        'research_arm': {
            'value': sorted({e.get('research_arm') for e in episodes
                             if e.get('research_arm')}) or [''],
            'evidence': '--research-arm（coop=共享地面里程计；noncoop=独立跟随；空=常规运行）'},
    }


def summarize_mission_opportunity(episodes):
    """Equal-weight per-episode identification bounds; never drop missing runs."""
    def probability(value):
        return type(value) in (int, float) and 0 <= value <= 1

    lows, highs = [], []
    computed = bounded = 0
    for episode in episodes:
        record = episode.get('mission_opportunity_v1')
        low, high = 0.0, 1.0
        if (episode.get('classification') == 'mission' and episode.get('same_run_verified')
                and episode.get('state_run_verified') and isinstance(record, dict)
                and record.get('definition_version') == 'mission_opportunity_v1'
                and type(record.get('episode_id')) is int
                and record['episode_id'] == episode.get('episode_id')):
            point = record.get('mission_opportunity_fraction')
            lower, upper = record.get('lower_bound'), record.get('upper_bound')
            if record.get('status') == 'computed' and probability(point) and point == lower == upper:
                low = high = point
                computed += 1
            elif (record.get('status') == 'bounded' and point is None
                  and probability(lower) and probability(upper) and lower <= upper):
                low, high = lower, upper
                bounded += 1
        lows.append(low)
        highs.append(high)
    n = len(episodes)
    return {'n_episodes': n, 'computed': computed, 'bounded': bounded,
            'not_computable': n - computed - bounded,
            'mission_opportunity_fraction': math.fsum(lows) / n if n and computed == n else None,
            'lower_bound': math.fsum(lows) / n if n else None,
            'upper_bound': math.fsum(highs) / n if n else None}


def build_perception_evidence(summary, run_dir=None):
    """感知层的**两条独立命题**（ADR-0018 (a) 修订）。

    **为什么必须拆开**：`perception_path` 恒为 `truth` 之后，`/agc/targets` 由 `gt_adapter`
    单源给出（ADR-0009 (a2)），而 `/agc/map` 的障碍来自 nadir 分割 + 深度。两者是**不同的
    链路**，"感知层通过"这句话对它们各自成立与否**不能合并**。合并的结果就是本轮：
    报告写"三层通过"，而目标链路根本没被检测算法验证过、障碍链路的质量也从没被量过。

    本条按 ADR-0018 (g) 的 `not_carried` 纪律**如实登记**，不把"没测"记成"通过"：
    * `target_link`：真值通道的**时序契约**（交付延迟 / 丢包），有数就报数；
      但 `detection` 恒为 `not_carried` —— 本仓不做目标识别（ADR-0009）。
    * `obstacle_map`：只要 `summary` 里没有证据层的重建质量量（`set_iou_p50` /
      `boundary_jitter_p90_m` / `instance_drift_p50_m`），就记 `not_carried`，
      **不**拿 `/agc/map` 的帧数或 occupied 数冒充质量。
    """
    sm = summary or {}
    ev = {'definition_version': 'perception_evidence_v1'}

    tel = ((sm.get('tracking_error_metrics') or {}).get('target_obs_latency_s') or {})
    ev['target_link'] = {
        'source': 'gt_adapter（真值通道，ADR-0009 (a2)：视觉目标路径已退役）',
        'detection': 'not_carried',       # 本仓无目标检测算法，不得记 passed
        'latency_s': ({k: tel.get(k) for k in ('p50', 'p95', 'max')}
                      if tel.get('applicable') else None),
        'note': '本项只回答"真值链路的时序与丢包是否如声明"，不回答"能否看见目标"。',
    }

    # 障碍链路的**质量**量只可能来自证据层评估产物；summary 本身不携带。
    quality = None
    if run_dir:
        qpath = os.path.join(run_dir, 'metrics', 'perception_quality.json')
        if os.path.exists(qpath):
            try:
                with open(qpath) as f:
                    quality = json.load(f)
            except (OSError, ValueError):
                quality = None
    obst = ((sm.get('input_freshness_v1') or {}).get('obstacles') or {})
    if quality:
        ev['obstacle_map'] = {
            'quality': 'carried',
            'set_iou_p50': quality.get('set_iou_p50'),
            'boundary_jitter_p90_m': quality.get('boundary_jitter_p90_m'),
            'instance_drift_p50_m': quality.get('instance_drift_p50_m'),
            'note': '证据层口径（ADR-0035 / ADR-0060）；须与 /agc/map 规划层区分。',
        }
    else:
        ev['obstacle_map'] = {
            'quality': 'not_carried',   # 无质量产物 → 如实登记，不以帧数/占据数冒充
            'source_msgs': obst.get('msgs'),
            'gap_p50_s': obst.get('gap_p50_s'),
            'gap_max_s': obst.get('gap_max_s'),
            'note': ('本轮只观测到障碍源的**到达节拍**，未评估重建质量；'
                     '据 ADR-0018 (g) 记 not_carried，不得据此宣称感知可用。'),
        }
    return ev


def summarize_layers(episodes):
    """三层验收汇总——逐层通过计数 + 完整性失败场景 / 缺 summary 场景（不含 unsupported）。"""
    def _fail(scene_of):
        return [e['scene'] for e in episodes
                if not scene_of(e) and not e.get('unsupported')]
    return {
        'layer_integrity_count': sum(1 for e in episodes if e.get('layer_integrity')),
        'layer_proposition_count': sum(1 for e in episodes if e.get('layer_proposition')),
        'layer_metrics_count': sum(1 for e in episodes if e.get('layer_metrics')),
        'integrity_failures': _fail(lambda e: e.get('layer_integrity')),
        'summary_missing_episodes': _fail(lambda e: e.get('summary_present')),
    }


def _registry():
    with open(os.path.join(ROOT, 'src/agc_task/config/scenarios.yaml')) as f:
        return yaml.safe_load(f)['scenes']


def _carriers():
    with open(os.path.join(ROOT, 'src/agc_task/config/scenario_carriers.yaml')) as f:
        return yaml.safe_load(f)['axes']


def axis_coverage(scene, registry, carriers, backend=BACKEND):
    """逐轴覆盖账本——unsupported（无承载者）/ not_carried（轻量栈缺承载）/ covered。

 **如实标注**，绝不以登记命名冒充已执行；轻量栈的运动轴（无 PX4/target_driver）与
 感知轴（无空中链路）标 not_carried。
 ⚠ 修正（2026-10-20 自查）：`backend` 原为模块常量（永远按轻量栈判）→ 整链（`full`）episode 的
 空中依赖轴被误标 `not_carried`。改为**按实际 backend 判定**（缺省保持既有轻量栈行为）。
    """
    sc = registry.get(scene, {})
    axes = sc.get('axes') or {}
    support_status = sc.get('support_status', 'supported')
    ledger = {}
    for ax, val in axes.items():
        ent = (carriers.get(ax) or {}).get(val)
        if ent is None or not ent.get('supported', False):
            ledger[ax] = {'value': val, 'status': 'unsupported',
                          'carrier': (ent or {}).get('carrier'),
                          'reason': (ent or {}).get('reason', '无承载者登记')}
        elif ent.get('requires_air_link') and backend == 'lightweight':
            ledger[ax] = {'value': val, 'status': 'not_carried',
                          'carrier': ent.get('carrier'),
                          'reason': '轻量栈无 PX4 / 空中链路（承载者不生效）'}
        else:
            ledger[ax] = {'value': val, 'status': 'covered',
                          'carrier': ent.get('carrier'), 'reason': ''}
    return support_status, ledger


def skipped_result(scene, seed, registry, carriers, backend=BACKEND):
    """unsupported 场景**拒绝运行**并如实记账（不启动 launch、不产出可用评价）。"""
    sc = registry.get(scene, {})
    support_status, ledger = axis_coverage(scene, registry, carriers, backend)
    return {
        'scene': scene, 'seed': seed,
        'scenario': (sc.get('params') or {}).get('run_logger', {}).get('scenario', scene),
        'expected_terminal': sc.get('expected_terminal'),
        'expected_reason': sc.get('expected_reason'),
        'started': False, 'executed': False, 'unsupported': True,
        'terminal_state': None, 'reason_code': '',
        'support_status': support_status, 'axis_coverage': ledger,
        'outcome_class': 'unsupported', 'classification': 'unsupported',
        'budget_kind': None, 'counted_as_success': False, 'expected_match': False,
        'backend': backend, 'launch': LAUNCH,
        'target_motion': (sc.get('axes') or {}).get('target_motion'),
        # unsupported 回合不产出可用评价——三层全 false（未运行，无完整性 / 命题 / 指标）
        'layer_integrity': False, 'layer_proposition': False, 'layer_metrics': False,
        'summary_present': False, 'proc_exit_confirmed': False, 'state_run_verified': False,
        'pass': False,
        'proposition': 'unsupported（%s）：无承载者，launch 拒绝运行' % support_status,
        'classification_reason': '声明轴无承载者 → 拒绝运行',
    }


def build_axis_ledger(episodes):
    """campaign 级覆盖账本——逐轴汇总 status（covered / not_carried / unsupported）+ 场景数。"""
    ledger = {}
    for e in episodes:
        for ax, cell in (e.get('axis_coverage') or {}).items():
            row = ledger.setdefault(ax, {'statuses': {}, 'values': []})
            st = cell.get('status')
            row['statuses'][st] = row['statuses'].get(st, 0) + 1
            if cell.get('value') not in row['values']:
                row['values'].append(cell.get('value'))
    return ledger


class Monitor(Node):
    def __init__(self):
        super().__init__('w6_episode_monitor')
        self.state = None
        self.state_name = ''
        self.reason = ''
        self.sim = None
        self.sim_first = None
        self.terminal_wall = None   # 首个终态观测的墙钟时刻（用于同 episode 关联）
        self.gt_car_rx = None       # 车/目标真值旁路最近接收墙钟（就绪门槛用）
        self.gt_target_rx = None
        self.cmd_rx = None          # /agc/ground/cmd_vel 回环最近接收墙钟
        self.odom_valid = None      # /agc/ground/odom_valid 最近值（None=未收到）
        self.odom_valid_rx = None
        self.air_rx = None          # ADR-0027：/agc/air/odom 最近接收墙钟（整链就绪门）
        self.map_valid = None       # ADR-0038：/agc/map/valid 最近值（感知知识时效门）
        self.map_valid_rx = None
        self.sim_at_start = None    # start 调用时刻的仿真钟（ADR-0022）（固定观测时长基准）
        self.safety_triggers = []   # P0-3：在线捕捉到的 BUDGET_EXCEEDED / EMERGENCY_STOP 触发
        self.blackbox_recorder = None
        self.startup_observer = None
        from agc_control.qos_profiles import (
            QosEventMonitor,
            control_cmd_qos,
            sensor_stream_qos,
            state_latched_qos,
        )
        self.qos_monitor = QosEventMonitor(self)
        latched = state_latched_qos()
        sensor = sensor_stream_qos()
        cmd = control_cmd_qos()
        self.create_subscription(
            AgcTaskState, '/agc/task/state', self._on, latched,
            event_callbacks=self.qos_monitor.sub_callbacks('/agc/task/state'))
        self.create_subscription(
            Clock, '/clock', self._on_clock, sensor,
            event_callbacks=self.qos_monitor.sub_callbacks('/clock'))
        self.create_subscription(
            PoseStamped, GT_CAR_TOPIC, self._on_gt_car, cmd,
            event_callbacks=self.qos_monitor.sub_callbacks(GT_CAR_TOPIC))
        self.create_subscription(
            PoseStamped, GT_TARGET_TOPIC, self._on_gt_target, cmd,
            event_callbacks=self.qos_monitor.sub_callbacks(GT_TARGET_TOPIC))
        self.create_subscription(
            TwistStamped, CMD_TOPIC, self._on_cmd, cmd,
            event_callbacks=self.qos_monitor.sub_callbacks(CMD_TOPIC))
        self.create_subscription(
            Bool, ODOM_VALID_TOPIC, self._on_odom_valid, cmd,
            event_callbacks=self.qos_monitor.sub_callbacks(ODOM_VALID_TOPIC))
        self.create_subscription(
            GroundSafetyStatus, '/agc/ground/safety_status', self._on_safety_status, latched,
            event_callbacks=self.qos_monitor.sub_callbacks('/agc/ground/safety_status'))
        self.create_subscription(
            Bool, MAP_VALID_TOPIC, self._on_map_valid, latched,
            event_callbacks=self.qos_monitor.sub_callbacks(MAP_VALID_TOPIC))
        self.create_subscription(
            Odometry, AIR_ODOM_TOPIC, self._on_air, sensor,
            event_callbacks=self.qos_monitor.sub_callbacks(AIR_ODOM_TOPIC))
        self.cli = self.create_client(Trigger, '/agc/task/start')

    def _on(self, m):
        self.state = m.state
        self.state_name = m.state_name
        self.reason = m.reason_code
        if self.blackbox_recorder is not None:
            self.blackbox_recorder.note_task_state(m.state_name, m.reason_code)
        if m.state in TERMINALS and self.terminal_wall is None:
            self.terminal_wall = time.monotonic()

    def _on_safety_status(self, m):
        if m.schema_version != GroundSafetyStatus.VERSION:
            return
        status = {'state': m.state, 'budget_ms': m.budget_ms}
        for trig in agc_blackbox.parse_safety_status_triggers(status):
            if trig not in self.safety_triggers:
                self.safety_triggers.append(trig)
        if self.blackbox_recorder is not None:
            self.blackbox_recorder.note_safety_status(status)

    def _on_clock(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9
        if self.sim_first is None:
            self.sim_first = self.sim
        if self.startup_observer is not None:
            self.startup_observer.safe('clock', self.startup_observer.clock, self.sim)

    def _on_gt_car(self, m):
        self.gt_car_rx = time.monotonic()

    def _on_gt_target(self, m):
        self.gt_target_rx = time.monotonic()

    def _on_cmd(self, m):
        self.cmd_rx = time.monotonic()

    def _on_odom_valid(self, m):
        self.odom_valid = bool(m.data)
        self.odom_valid_rx = time.monotonic()

    def _on_air(self, _m):
        self.air_rx = time.monotonic()

    def _on_map_valid(self, m):
        self.map_valid = bool(m.data)
        self.map_valid_rx = time.monotonic()
        if self.startup_observer is not None:
            self.startup_observer.safe('map_valid', self.startup_observer.map_valid, self.map_valid)

    def map_valid_ok(self):
        """ADR-0038：`/agc/map/valid` 已收到且为 true（感知知识时效已建立）。

        判据是**事实**（地图有效性），不是"等 N 秒"。它挡的是"任务在感知产出首帧
        有效地图之前就启动"，而那段窗口里的 `MAP_INVALID` 属于启动期噪声、
        不属于任务拍（本轮实测 `invalid_total_s=10.248`、`flips=1`，全部在首帧之前）。
        """
        return bool(self.map_valid) and self.map_valid_rx is not None and \
            (time.monotonic() - self.map_valid_rx) < GT_FRESH_S

    def air_fresh(self):
        """ADR-0027：own PX4 的 `/agc/air/odom` 是否在新鲜窗口内（整链 start 前置）。"""
        return self.air_rx is not None and (time.monotonic() - self.air_rx) < AIR_FRESH_S

    def odom_valid_ok(self):
        """`/agc/ground/odom_valid` 已收到且为 true（task_manager 的 start 门要求项）。"""
        return bool(self.odom_valid) and self.odom_valid_rx is not None and \
            (time.monotonic() - self.odom_valid_rx) < GT_FRESH_S

    def gt_fresh(self):
        """车 / 目标真值旁路是否**均在新鲜窗口内**（scenario_reset 复位前置：gt 新鲜）。"""
        t = time.monotonic()
        car_ok = self.gt_car_rx is not None and (t - self.gt_car_rx) < GT_FRESH_S
        tgt_ok = self.gt_target_rx is not None and (t - self.gt_target_rx) < GT_FRESH_S
        return bool(car_ok and tgt_ok)

    def cmd_fresh(self):
        """`/agc/ground/cmd_vel` 回环是否在新鲜窗口内（命令链已活）。"""
        return self.cmd_rx is not None and (time.monotonic() - self.cmd_rx) < CMD_FRESH_S

    def ground_command_publishers(self):
        return sorted(
            f'{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}'
            for endpoint in self.get_publishers_info_by_topic(CMD_TOPIC)
        )

    def sim_span(self):
        return (self.sim_first, self.sim)

    def start(self, timeout=20.0):
        deadline = time.monotonic() + timeout
        while not self.cli.service_is_ready():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False, 'service unavailable'
            rclpy.spin_once(self, timeout_sec=min(0.1, remaining))
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return False, 'start budget exhausted before request'
        if self.startup_observer is not None:
            self.startup_observer.safe('start_request', self.startup_observer.request, remaining)
        if time.monotonic() >= deadline:
            return False, 'start budget exhausted before request'
        fut = self.cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=max(0.0, deadline - time.monotonic()))
        self.sim_at_start = self.sim   # ADR-0022：固定观测时长基准（start 时刻的仿真钟）
        if not fut.done():
            return None, 'timeout'  # 服务端可能仍在完成已发出的事务。
        response = fut.result()
        return response.success, response.message

    def wait_terminal(self, timeout, launch_proc):
        deadline = time.monotonic() + timeout
        while (remaining := deadline - time.monotonic()) > 0.0:
            if launch_proc.poll() is not None:
                return False
            rclpy.spin_once(self, timeout_sec=min(0.1, remaining))
            if self.state in TERMINALS:
                return True
        return self.state in TERMINALS


def wait_ready(mon, timeout_s, require_air=False, require_map_valid=False, *, launch_proc=None):
    """就绪门槛 = `/agc/task/start` 服务就绪 **且** 车/目标真值旁路**新鲜**。

 仅看服务存在不足以复位成功（scenario_reset 复位前置要求 gt 新鲜，年龄 ≤ 0.5 s）；故就绪须等
 **真值数据在流动**，**不**以固定 `sleep` 代就绪（避免 start 早于 gt/桥就绪 → gt_stale → 假 infra）。

 ADR-0027：整链（`backend=full`）另要求 `/agc/air/odom` 在新鲜窗口内——own PX4 错峰后
 若仍按地面门 start，task_manager 会在空中 lifecycle 就绪前调 `air/reset_phase`。

 ADR-0038：地面在场时另要求 `/agc/map/valid` **已为 true**——感知首帧有效地图到达之前
 启动，安全层会逐拍落 `MAP_INVALID`、规划器逐拍拒绝，那是启动时序而不是任务结论。
    """
    def _ok():
        base = (mon.cli.service_is_ready() and mon.gt_fresh()
                and mon.cmd_fresh() and mon.odom_valid_ok())
        if require_map_valid:
            base = base and mon.map_valid_ok()
        return base and (mon.air_fresh() if require_air else True)

    deadline = time.monotonic() + timeout_s
    while (remaining := deadline - time.monotonic()) > 0.0:
        if launch_proc is not None and launch_proc.poll() is not None:
            return False
        rclpy.spin_once(mon, timeout_sec=min(0.1, remaining))
        if _ok():
            return True
    return _ok()


# ADR-0027（2026-10-20）：**运行前清场**——防"上次 run 的残留 / 逃逸孤儿"污染本 run。
#
# 实测链条：上次 run 被**外部终止**（网络中断 / toolhost 只杀到 leader）时，launch 的子进程
# （`ros_gz_bridge` 的 `parameter_bridge`、`tf2_ros` 的 `static_transform_publisher`，
# 均为 `/opt/ros/jazzy/lib/...`，**不**含 `install/agc_` 字样）会逃逸成孤儿（被收割者收养），
# 继续持有 Fast DDS 参与者与 `/dev/shm` 段 → 后续 run 的 uXRCE agent 侧 participant 创建从
# **0.67 s 恶化到 1.5–2.7 s**，超过 PX4 客户端硬编码 1 s 预算 → `create entities failed:
# participant: 255` → 无 `/fmu/out/*` writer → 整链 infra（实测一条命令连试 4 次全失败；
# 清场后同一命令 **0.67 s** 成功）。
#
# 纪律（对齐 ）：只匹配**本项目**特征（`install/agc_*` / agent / PX4 / `agc_world`·`agc_car`
# 的桥与 tf / `agc_world.sdf` 的 gz），**不**按裸名匹配、**不**碰非 AGC 进程；在 Popen **之前**调用
# → 本 run 进程尚未创建，故命中者必为上次 run 的残留。
#
# 匹配口径（2026-10-20 诱饵测试修正）：以 **`argv[0]`（被调起的程序路径）** 为准，**不**扫整条命令行
# 子串——否则任何"命令行里提到这些字符串"的进程（如调试用的父 shell `bash -c '... agc_decoy ...'`、
# 或 `ps | grep MicroXRCEAgent` 的管道）都会被误杀（诱饵测试实测命中父 shell）。守卫（`agc_world` /
# `agc_car` / `agc_world.sdf`）仍取自整条命令行（它们是**参数**，且足够特异）。
_SHELL_EXES = ('/bin/bash', '/bin/sh', '/bin/dash', '/usr/bin/bash', '/usr/bin/sh')
STALE_PROCESS_RULES = (
    # (argv[0] 必须包含, 附加守卫：整条命令行需同时含其一；空元组 = 无守卫)
    ('/install/agc_', ()),
    ('MicroXRCEAgent', ()),
    ('px4_sitl_default/bin/px4', ()),
    ('ros_gz_bridge/parameter_bridge', ('agc_world',)),
    ('tf2_ros/static_transform_publisher', ('agc_car', 'car/')),
    ('gz sim', ('agc_world.sdf',)),   # gz sim 的 argv[0] 是 ruby，故本规则按整条命令行匹配
)


def _same_process_owner(pid, own_net, worker_id):
    """Unreadable ownership, another network namespace, or another worker: never reap."""
    try:
        if lifecycle.process_scope(pid) is not None:
            return False
        if os.readlink('/proc/%s/ns/net' % pid) != own_net:
            return False
        with open('/proc/%s/environ' % pid, 'rb') as stream:
            env = stream.read().split(b'\0')
        workers = {v for v in env if v.startswith(b'AGC_WORKER_ID=')}
        owners = {v for v in env if v.startswith(b'AGC_EPISODE_OWNER=')}
        expected_worker = {f'AGC_WORKER_ID={worker_id}'.encode()} if worker_id is not None else set()
        return owners == {os.fsencode(f'AGC_EPISODE_OWNER={ROOT}')} and workers == expected_worker
    except OSError:
        return False


def sweep_stale_processes(log_path=None, worker_id=None):
    """ADR-0027/0077：运行前清场。返回被 SIGKILL 的 `[(pid, cmdline), ...]`（并追加到 run 日志作审计）。

 仅清本网络命名空间、同 worker 归属的进程；单实例不清任何 worker。
    """
    if not hasattr(os, 'pidfd_open') or not hasattr(signal, 'pidfd_send_signal'):
        return []
    me = os.getpid()
    try:
        own_net = os.readlink('/proc/self/ns/net')
    except OSError:
        return []
    killed = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit() or int(entry) == me:
            continue
        try:
            with open('/proc/%s/cmdline' % entry, 'rb') as f:
                raw = f.read().decode('utf-8', 'replace').split('\x00')
        except (OSError, IOError):
            continue
        argv0 = raw[0].strip() if raw else ''
        cmd = ' '.join(x for x in raw if x).strip()
        if not argv0:
            continue
        try:
            exe = os.readlink('/proc/%s/exe' % entry)
        except OSError:
            exe = ''
        # 规则：argv[0] 命中（`gz sim` 例外——其 argv[0] 为 ruby，改按命令行匹配且**排除 shell**）
        hit = False
        for pat, guard in STALE_PROCESS_RULES:
            if guard and pat == 'gz sim':
                # ruby 脚本 `gz sim ...`：命令行需含 `gz sim` 与守卫，且本体不是 shell
                if 'gz sim' in cmd and any(g in cmd for g in guard) and \
                        exe not in _SHELL_EXES and argv0 not in _SHELL_EXES:
                    hit = True
                    break
                continue
            if pat in argv0 or pat in exe:
                if not guard or any(g in cmd for g in guard):
                    hit = True
                    break
        if not hit:
            continue
        try:
            pidfd = os.pidfd_open(int(entry))
            try:
                if not _same_process_owner(entry, own_net, worker_id):
                    continue
                signal.pidfd_send_signal(pidfd, signal.SIGKILL)
            finally:
                os.close(pidfd)
        except OSError:
            continue
        killed.append((int(entry), cmd))
    if killed and log_path:
        with open(log_path, 'a') as f:
            f.write('=== ADR-0027 运行前清场：清理残留进程 %d 个 ===\n' % len(killed))
            for pid, cmd in killed:
                f.write('  - pid %d: %s\n' % (pid, cmd))
    return killed


def load_owned_summary(path, run_id, launch_instance_id, scenario, seed):
    summary = load_summary(path)
    if type(summary.get('seed')) is not int or (
            summary.get('run_id'), summary.get('launch_instance_id'), summary.get('scenario'),
            summary.get('seed')) != (run_id, launch_instance_id, scenario, seed):
        raise ValueError(f'{path}: summary run/launch/scenario/seed identity mismatch')
    return summary


def renderer_log_source(mode, env):
    if mode == 'gui':
        return ('gui_ogre_log', gui_renderer_evidence.DEFAULT_LOG_PATH)
    # Compose workers have a private tmpfs HOME. Never borrow a native shared log for headless evidence.
    if env.get('AGC_IN_CONTAINER') == '1' and env.get('HOME') == '/tmp/agc-home':
        return ('container_headless_ogre_log', '/tmp/agc-home/.gz/rendering/ogre2.log')
    return (None, None)


def verify_fidelity(summary, manifest, expected):
    actual = summary.get('fidelity')
    if actual != manifest.get('fidelity') or (actual is not None and not isinstance(actual, dict)):
        raise ValueError('logger and manifest fidelity provenance differ')
    if expected is not None:
        # Launch also sees execution variants and can downgrade—but never upgrade—the resolved tier.
        if actual is None or actual != {**expected, 'acceptance_tier': actual.get('acceptance_tier')} or (
                actual['acceptance_tier'] not in (expected['acceptance_tier'], 'non_acceptance')):
            raise ValueError('logger fidelity differs from the resolved configuration')
    return actual


def validate_reuse_count(count, seeds):
    if type(count) is not int or count < 1:
        raise ValueError('--reuse-launch must be at least 1')
    if count > 1:
        if len(set(seeds)) > 1:
            raise ValueError('--reuse-launch cannot change startup seeds in place')
        raise ValueError('--reuse-launch > 1 is unavailable: no verified isolation of simulator '
                         'state and retained control state between episodes; use --reuse-launch 1')


def run_episode(scene, seed, registry, mode, wall_watchdog_s, out_dir, carriers, ready_timeout_s,
                command_source='rl', shield='true', backend='lightweight', target_source='',
                research_arm='', log_tag='', obs_horizon_s=0.0, goal_follow_target='',
                own_px4_delay_s=None, px4_warmup=None, target_px4_delay_s=None,
                worker_id=None, start_timeout_s=20.0, px4_run_root=None,
                agent0_port=None, agent1_port=None, step_mode='realtime', sim_rtf='auto',
                gui_render_backend='auto', px4_sim_model='', world_map='', target_motion='',
                planner='', trajectory_tracker='', air_follower='', air_controller='',
                safety_enforce=True, blackbox_mode='off', blackbox_window_s=None,
                blackbox_include_grids=False, task_replay_trace=False, safety_replay_trace=False,
                episode_run_id=None, fidelity_preset=None, fidelity_overrides=None,
                fidelity_expected=None, target_gate=None):
    if target_motion:
        declared = registry[scene]
        registry = dict(registry)
        registry[scene] = dict(declared, axes=dict(declared['axes'], target_motion=target_motion))
    logger_params = registry[scene].get('params', {}).get('run_logger', {})
    scenario = scene  # scene_loader sets the effective run_logger scenario to the registry key.
    logger_campaign = validate_run_id(logger_params.get('campaign', 'mission-eval'))
    logger_run_id = episode_run_id if episode_run_id is not None else (
        f'{datetime.now():%Y%m%d}-{scenario}-{seed}-{uuid4().hex}')
    logger_run_dir = unused_run_dir(os.path.join(ROOT, 'experiments', logger_campaign), logger_run_id)
    summary_path = os.path.join(logger_run_dir, 'metrics', 'summary.json')
    launch_instance_id = uuid4().hex
    # 臂配对：同一 (scene, seed) 会被**多个臂**各跑一次 → 日志名须带臂标识（否则后跑臂覆盖先跑臂，
    # 丢失同 run 证据）；缺省空 = 既有单臂调用不变。
    bb_bag_name = 'ep_%s%s_%d' % ((log_tag + '_') if log_tag else '', scene, seed)
    log = os.path.join(out_dir, 'log', bb_bag_name + '.log')
    startup_dir = os.path.join(out_dir, 'episodes', bb_bag_name)
    os.makedirs(startup_dir, exist_ok=False)
    metrics_dir = os.path.join(startup_dir, 'metrics')
    os.makedirs(os.path.dirname(log), exist_ok=True)
    stale_swept = []
    if fidelity_overrides is None:
        fidelity_overrides = dict(launch_values(
            backend=backend, step_mode=step_mode if step_mode != 'realtime' else None,
            px4_sim_model=px4_sim_model))
    fidelity_args = list(fidelity_overrides.items())
    if fidelity_preset is not None:
        fidelity_args.insert(0, ('fidelity_preset', fidelity_preset))
    effective_backend = fidelity_overrides.get('backend', backend)
    # （ADR-0020）：PX4 每实例可写运行根与独立端口
    effective_px4_run_root = px4_run_root
    if effective_backend == 'full' and not effective_px4_run_root:
        effective_px4_run_root = os.path.join(out_dir, 'px4', '%s%s_%d' % (log_tag, scene, seed))
    px4_build_dir = os.path.join(ROOT, 'toolchain', 'PX4-Autopilot', 'build', 'px4_sitl_default')
    px4_before_snapshot = None
    if effective_backend == 'full' and os.path.isdir(px4_build_dir):
        px4_before_snapshot = worker_isolation.snapshot_px4_build(px4_build_dir)
    if worker_id is not None and (agent0_port is None or agent1_port is None):
        ports = worker_isolation.worker_ports(worker_id)
        if agent0_port is None:
            agent0_port = ports['agent0_port']
        if agent1_port is None:
            agent1_port = ports['agent1_port']
    trace_paths = launch_values(
        core_replay_trace_path=os.path.join(metrics_dir, 'core_replay.trace') if task_replay_trace else None,
        safety_trace_path=os.path.join(metrics_dir, 'safety_trace.jsonl')
        if safety_replay_trace and effective_backend == 'full' else None)
    if trace_paths:
        os.makedirs(metrics_dir, exist_ok=True)
    config = SimulationConfig.resolve(
        root=ROOT, scene=scene, seed=seed, backend=backend, headless=mode != 'gui',
        gui_render_backend=gui_render_backend, launch_backend=False, arguments=(
            ('command_source', command_source), *fidelity_args, *trace_paths,
            *launch_values(world_map=world_map, target_motion=target_motion, planner=planner,
                           trajectory_tracker=trajectory_tracker, air_follower=air_follower,
                           air_controller=air_controller, target_source=target_source,
                           target_gate=target_gate,
                           research_arm=research_arm, safety_enforce='false' if not safety_enforce else None,
                           goal_follow_target=goal_follow_target, px4_run_root=effective_px4_run_root,
                           sim_rtf=sim_rtf if sim_rtf and str(sim_rtf) != 'auto' else None),
            *((name, value) for name, value in (
                ('own_px4_delay_s', own_px4_delay_s), ('px4_warmup', px4_warmup),
                ('target_px4_delay_s', target_px4_delay_s), ('agent0_port', agent0_port),
                ('agent1_port', agent1_port)) if value is not None),
        )).with_run_id(logger_run_id)
    launch_record = config.record()
    params = launch_record['launch_params']
    # Use the resolved launch inputs for readiness, artifact checks and labels too.
    backend, mode = launch_record['backend'], launch_record['mode']
    logger_run_id = params['run_id_override']
    effective_px4_run_root = launch_record['px4_run_root']
    # 整链 / 轻量栈都经 world_bringup 追加 `GZ_SIM_SYSTEM_PLUGIN_PATH`（该 launch 以
    # `EnvironmentVariable` 读取，**未导出即抛异常**）；此处按 archive 脚本先例显式导出，
    # 使 run 不依赖调用方 shell 环境（本机 gz 插件路径前提）。
    launch_env = dict(os.environ, AGC_EPISODE_OWNER=params['agc_root'], AGC_EPISODE_RUN=launch_instance_id)
    lifecycle_path = os.path.join(startup_dir, 'lifecycle.json')
    # DDS 发现范围 / 传输：按本机能力探测（配置文件 `scripts/demo/dds_transport.py`）。
    # 当处于隔离 mount ns（私有 `/dev/shm` tmpfs）或容器内时，多 worker 保持 FastDDS SHM
    # （16 MB 段 + 零拷贝），不再退化为 UDPv4；仅未隔离宿主回退时才清理 SHM profile 并降级。
    try:
        if worker_id is not None:
            resolved_policy, worker_warn = worker_isolation.apply_worker_dds_env(
                launch_env, worker_id, demo_dds)
            launch_env['AGC_DDS_POLICY_USED'] = resolved_policy
            if worker_warn:
                print('[episode_runner] WARN: %s' % worker_warn, flush=True)
        else:
            launch_env['AGC_DDS_POLICY_USED'] = demo_dds.apply(launch_env)
    except ValueError as exc:
        raise SystemExit('[episode_runner] DDS 传输策略非法：%s' % exc) from exc
    plugin_dir = os.path.join(ROOT, 'install', 'agc_sim', 'lib')
    launch_env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = plugin_dir + (
        ':' + launch_env['GZ_SIM_SYSTEM_PLUGIN_PATH']
        if launch_env.get('GZ_SIM_SYSTEM_PLUGIN_PATH') else '')
    renderer_source, renderer_log = renderer_log_source(mode, launch_env)
    # Snapshot just before spawning, after resource admission and any stale-process sweep.
    renderer_snapshot = renderer_startup_probe = renderer_final_probe = None
    bb_mode = agc_blackbox.parse_blackbox_mode(blackbox_mode, default='off')
    startup = StartupTimeline(startup_dir, log, backend, allow_path_override=not log_tag)
    # Build the monitor before launch so it can observe /clock from startup.
    mon = Monitor()
    wall_start_s = time.monotonic()
    # 就绪 / start / 观测共用同一墙钟预算：阶段等待不得各自重置或突破总预算。
    deadline_s = wall_start_s + max(float(wall_watchdog_s), 0.0)

    def remaining_budget_s():
        return max(deadline_s - time.monotonic(), 0.0)
    # Epoch seconds are only used for independent PX4 ULog recovery, not summary ownership.
    wall_start_unix_s = time.time()
    startup.safe('bringup_begin', startup.begin, 'bringup',
                 min(ready_timeout_s, remaining_budget_s()))
    mon.startup_observer = startup
    startup.safe('subscriptions', startup.attach, mon)
    try:
        scope = ProcessScope.prepare(lifecycle, launch_record['launch_argv'], launch_env,
                                     worker_id=worker_id, run_id=bb_bag_name)
        if scope.backend == 'pgid':
            stale_swept = sweep_stale_processes(worker_id=worker_id)
        scope_record = dict(
            scope.record(), launch_instance_id=launch_instance_id, logger_run_id=logger_run_id,
            expected_summary_path=summary_path, launch_params=params,
            process_owner={'AGC_EPISODE_OWNER': params['agc_root'], 'AGC_EPISODE_RUN': launch_instance_id,
                           'AGC_WORKER_ID': scope.env.get('AGC_WORKER_ID')})
        lifecycle.write_json(lifecycle_path, scope_record)
        if renderer_log is not None:
            renderer_snapshot = gui_renderer_evidence.snapshot(renderer_log)
        with open(log, 'x') as launch_log:
            if scope.identity is None:
                launch_log.write(f'[episode_runner] WARN fallback {scope.backend}: {scope.reason}\n')
                launch_log.flush()
            proc, pgid = spawn_simulation(scope.command, env=scope.env, stdout=launch_log)
    except (OSError, ValueError, RuntimeError) as exc:
        startup.finish_open(str(exc), 'failed')
        startup.safe('startup_timeline_write', startup.save)
        startup.safe('destroy_monitor', mon.destroy_node)
        raise
    scope_record['launch_pgid'] = pgid
    bb_recorder = None
    result = {**launch_record, 'scenario': scenario,
              'command_source': params['command_source'], 'shield': shield,
              'ground_safety_enforce': params.get('safety_enforce', 'true') != 'false',
              'target_source': params.get('target_source') or None,
              # 视觉定位路径已于 2026-11-04 退役：report 两键**保留、值固定**（schema 不漂移）。
              'perception_path': 'truth',
              'detector_backend': 'none',
              'px4_sim_model': params.get('px4_sim_model') or None,
              'research_arm': params.get('research_arm') or None,
              'goal_follow_target': params.get('goal_follow_target') or None,
              'expected_terminal': registry[scene].get('expected_terminal'),
              'expected_reason': registry[scene].get('expected_reason'),
              # ADR-0027：运行前清场证据（本次清掉了哪些残留 / 孤儿；空 = 环境本就干净）
              'stale_swept_pids': [p for p, _ in stale_swept],
              'stale_swept_cmds': [c for _, c in stale_swept]}
    try:
        startup.safe('launch_spawned', startup.mark, 'launch_spawned')
        lifecycle.write_json(lifecycle_path, scope_record)
        if bb_mode != 'off':
            bb_recorder = agc_blackbox.BlackboxRecorder(
                mode=bb_mode, bag_name=bb_bag_name,
                ring_window_s=(blackbox_window_s if blackbox_window_s is not None
                               else agc_blackbox.DEFAULT_RING_WINDOW_S),
                env=launch_env, include_grids=blackbox_include_grids,
                step_mode=params.get('step_mode', step_mode), command_source=params['command_source'],
                direct_output_dir=(os.path.join(out_dir, 'bags', bb_bag_name)
                                   if bb_mode == 'always' else None),
            )
            bb_recorder.start()
            if hasattr(mon, 'blackbox_recorder'):
                mon.blackbox_recorder = bb_recorder
        ready = wait_ready(mon, min(ready_timeout_s, remaining_budget_s()),
                           require_air=(backend == 'full'),
                           require_map_valid=True, launch_proc=proc)
        result['ready'] = ready
        # ADR-0038：感知知识时效也是就绪判据（地面在场时）。单独记账，便于把
        # "地图迟迟不有效"与其它就绪项区分开（否则只能从 MAP_INVALID 拍数反推）。
        result['ready_checks'] = {
            'start_service': bool(mon.cli.service_is_ready()),
            'gt_fresh': bool(mon.gt_fresh()),
            'cmd_fresh': bool(mon.cmd_fresh()),
            'odom_valid': bool(mon.odom_valid_ok()),
            'map_valid': bool(mon.map_valid_ok()),
            'air_odom_fresh': (bool(mon.air_fresh()) if backend == 'full' else None),
        }
        launch_exit = proc.poll()
        startup.safe('bringup_end', startup.end, 'bringup', 'passed' if ready else 'failed',
                     None if ready else (f'launch exited (code={launch_exit})' if launch_exit is not None
                                         else 'readiness timeout'), result['ready_checks'])
        startup.detach(mon)
        if renderer_snapshot is not None:
            renderer_startup_probe = gui_renderer_evidence.probe(renderer_snapshot)
        # 有界稳定窗口（收集 /clock 起点），非固定 18 s 就绪依赖
        t_settle = min(deadline_s, time.monotonic() + 2.0)
        while ready and proc.poll() is None and (remaining := t_settle - time.monotonic()) > 0.0:
            rclpy.spin_once(mon, timeout_sec=min(0.1, remaining))
        t_start_wall = time.monotonic()   # start 调用时刻（用于 state 同 episode 关联）
        launch_exit = proc.poll()
        publishers = mon.ground_command_publishers() if ready and launch_exit is None else None
        result['ground_command_publishers'] = publishers
        topology_ok = publishers == ['/ground_safety_filter']
        if ready:
            startup.safe('start_begin', startup.begin, 'start_transaction',
                         min(start_timeout_s, remaining_budget_s()))
        if not ready or launch_exit is not None:
            ok = False
            if launch_exit is not None:
                msg = f'launch exited before start (returncode={launch_exit})'
            elif remaining_budget_s() <= 0.0:
                msg = 'readiness timeout: wall watchdog budget exhausted'
            else:
                msg = 'readiness timeout'
        elif not topology_ok:
            ok = False
            msg = (f'{CMD_TOPIC} must have exactly one endpoint owned by '
                   f'/ground_safety_filter; found {publishers!r}')
        else:
            start_budget = min(start_timeout_s, remaining_budget_s())
            if start_budget <= 0.0:
                ok, msg = False, 'start budget exhausted before request'
            else:
                ok, msg = mon.start(timeout=start_budget)
        startup.safe('start_end', startup.end, 'start_transaction', 'passed' if ok else 'failed',
                     None if ok else msg)
        result['started'] = bool(ok)
        result['start_message'] = msg
        if ok is False:
            reached = mon.terminal_wall is not None and mon.terminal_wall >= t_start_wall
            result['start_failure'] = msg or 'start rejected'
        else:
            remaining = remaining_budget_s()
            startup.safe('observation_begin', startup.begin, 'observation', remaining)
            reached = mon.wait_terminal(remaining, proc)
        # ADR-0022：终态后**不立即拆除**——继续采到**固定观测时长**（自 start 起、按仿真钟），使
        # `visibility_metrics`（window_fixed_v1）的分母不随"早成功"截断（消除饱和 / 选择效应）。
        # 上限仍受墙钟看门狗约束（仿真不推进时如实早停）。
        if ok is not False and obs_horizon_s > 0 and mon.sim_at_start is not None:
            while (mon.sim is not None and (mon.sim - mon.sim_at_start) < obs_horizon_s
                   and proc.poll() is None and (remaining := remaining_budget_s()) > 0.0):
                rclpy.spin_once(mon, timeout_sec=min(0.2, remaining))
            result['obs_horizon_s'] = obs_horizon_s
            result['obs_horizon_reached'] = bool(
                mon.sim is not None and (mon.sim - mon.sim_at_start) >= obs_horizon_s)
        wall_end_s = time.monotonic()
        rc = proc.poll()
        result['launch_exit_code'] = rc
        result['terminal_state'] = mon.state_name if reached or ok is False else 'ACTIVE'
        result['reason_code'] = mon.reason
        result['terminal_reached'] = reached
        observation_failed = rc is not None or not reached or not result.get('obs_horizon_reached', True)
        why = (f'launch exited (code={rc})' if rc is not None else 'observation timeout')
        startup.safe('observation_end', startup.end, 'observation',
                     'failed' if observation_failed else 'passed', why if observation_failed else None)
    except BaseException as exc:
        result['interrupted'] = isinstance(exc, KeyboardInterrupt)
        result['episode_exception'] = str(exc)
        startup.finish_open(str(exc), 'stopped' if result['interrupted'] else 'failed')
        raise
    finally:
        if mon is not None:
            startup.safe('destroy_monitor', mon.destroy_node)
        # 受限进程组回收（SIGINT 优雅 → wait → SIGKILL → wait），各步确认退出。
        # 独占 scope 整体回收；否则只清理归属可验证的本回合进程（含脱组子进程）。
        try:
            startup.safe('before_teardown', startup.before_teardown)
            result.update(scope_record)
            cleanup = scope.reap(proc, pgid, owner=scope_record['process_owner'],
                                 sigint_s=REAP_SIGINT_S, sigkill_s=REAP_SIGKILL_S,
                                 include_detached=True)
            cleanup_key = 'scope_cleanup' if scope.owns_scope else 'launch_cleanup'
            result[cleanup_key] = cleanup
            result['proc_exit_confirmed'] = cleanup['confirmed']
            result['proc_returncode'] = cleanup['returncode']
            lifecycle.write_json(lifecycle_path, dict(
                scope_record, confirmed=result['proc_exit_confirmed'],
                scope_cleanup=result.get('scope_cleanup'),
                launch_cleanup=result.get('launch_cleanup')))
        finally:
            path = startup.safe('startup_timeline_write', startup.save)
            if path:
                result['startup_timeline_path'] = path
            if startup.errors:
                result.setdefault('presentation_errors', []).extend(startup.errors)
            if bb_recorder is not None and 'episode_exception' in result:
                startup.safe('blackbox_failure_export', bb_recorder.finish,
                             os.path.join(out_dir, 'bags'), force_persist=True,
                             classification='infra', metrics_dir=metrics_dir)
        # P0（T3）：结束探测——须在进程组确认退出之后（避免读到仍在写的日志）。
        if renderer_snapshot is not None and result['proc_exit_confirmed']:
            renderer_final_probe = gui_renderer_evidence.probe(renderer_snapshot)

    result['summary_present'] = False
    result['same_run_verified'] = False
    sm = None
    run_carriers = None
    result['fidelity'] = None
    result['fidelity_status'] = 'not_verified'
    try:
        sm = load_owned_summary(summary_path, logger_run_id, launch_instance_id, scenario, seed)
    except FileNotFoundError:
        result['summary_missing'] = summary_path
    except (OSError, ValueError) as exc:
        result['summary_error'] = str(exc)
        print('[episode_runner] summary: %s' % exc, file=sys.stderr)
    if sm is not None:
        for k in ('schema_version', 'run_id', 'episode_id', 'rtf', 'shield_infeasible_rate', 'reset_failure_rate',
                  'reset_retries', 'reset_failed', 'startup_reset', 'duration_s', 'odom_valid_ratio',
                  'cmd_vel_rate_hz', 'git_commit', 'command_attribution', 'resource_metrics'):
            result[k] = sm.get(k)
        opportunity = sm.get('mission_opportunity_v1')
        if isinstance(opportunity, dict):
            result['mission_opportunity_v1'] = {k: opportunity.get(k) for k in (
                'definition_version', 'episode_id', 'status', 'reason',
                'mission_opportunity_fraction', 'lower_bound', 'upper_bound')}
        result['summary_path'] = summary_path
        result['summary_present'] = True
        result['perception_evidence'] = build_perception_evidence(sm, run_dir=logger_run_dir)
        manifest_path = os.path.join(logger_run_dir, 'config', 'scene_manifest.json')
        try:
            with open(manifest_path, encoding='utf-8') as f:
                manifest = json.load(f)
            if (manifest['scene'], manifest['seed'], manifest['backend']) != (scene, seed, backend):
                raise ValueError('manifest scene/seed/backend identity mismatch')
            actual_fidelity = verify_fidelity(sm, manifest, fidelity_expected)
            if isinstance(actual_fidelity, dict):
                result['fidelity'] = actual_fidelity
                result['fidelity_status'] = 'verified_configuration'
            result['same_run_verified'] = True
            run_carriers = manifest.get('carriers')
        except (OSError, ValueError, KeyError, TypeError) as exc:
            result['manifest_error'] = str(exc)

    # `/agc/task/state` 同 episode 关联——终态须在**本次 start 之后**观测（越窗终态=旧回合污染）。
    if result.get('terminal_reached'):
        result['state_run_verified'] = bool(
            mon.terminal_wall is not None and mon.terminal_wall >= t_start_wall and sm is not None
            and (not result['started'] or (type(sm.get('episode_id')) is int and sm['episode_id'] >= 0))
            and sm.get('terminal_state_latched') is True
            and sm.get('terminal_state') == result['terminal_state']
            and sm.get('terminal_reason_code') == result['reason_code'])
    else:
        result['state_run_verified'] = False

    # 合并时间证据（起止事件 + RTF）与看门狗预算
    result.update(build_time_evidence(wall_start_s, wall_end_s, *mon.sim_span()))
    result['wall_watchdog_s'] = wall_watchdog_s
    # episode 结束判定唯一来源
    exp_t, exp_r = result['expected_terminal'], result['expected_reason']
    result.update(classify_episode_outcome(
        result['terminal_state'], result['reason_code'], exp_t, exp_r,
        result['wall_elapsed_s'], wall_watchdog_s, start_failure=result.get('start_failure'),
        launch_exit_code=result.get('launch_exit_code')))
    exits = launch_log_evidence_at(log).get('unexpected_child_exits', ())
    crashes = [item for item in exits if item['exit_code'] < 0]
    result['unexpected_child_crashes'] = crashes
    # A teardown crash invalidates a mission pass, but is not the cause of an
    # already recorded start/readiness/watchdog failure.
    if crashes and (result['classification'] == 'mission' or
                    any(not item['during_shutdown'] for item in crashes)):
        result.update(outcome_class='unexpected_child_signal', classification='infra',
                      counted_as_success=False, expected_match=False,
                      reason='unplanned signal exit during run or shutdown')
    elif result['classification'] == 'mission':
        if (not result['proc_exit_confirmed'] or not result['same_run_verified']
                or not result['state_run_verified'] or not result.get('obs_horizon_reached', True)
                or result.get('reset_failed') is True):
            result.update(outcome_class='episode_evidence_invalid', classification='infra',
                          counted_as_success=False, expected_match=False,
                          reason='unverified terminal, cleanup, reset or observation horizon')
    result['gui'] = launch_record['mode']
    result['gui_render_backend'] = params['gui_render_backend']
    combined = (gui_renderer_evidence.combine(renderer_startup_probe, renderer_final_probe)
                if renderer_source else None)
    result['renderer_evidence'] = ({'source': renderer_source, **combined} if combined else None)
    if mode == 'gui':
        result['gui_renderer'] = combined.get('renderer')
        result['gui_renderer_status'] = combined.get('status')
        result['gui_renderer_evidence'] = combined
    else:
        result['gui_renderer'] = None
        result['gui_renderer_status'] = 'not_applicable'
        result['gui_renderer_evidence'] = None
    fidelity = result['fidelity']
    result['headless_sensor_renderer_status'] = (
        'not_applicable' if mode == 'gui' or (fidelity or {}).get('nadir_active') is False
        else combined['status'] if combined else 'unverified')
    result['target_motion'] = (registry[scene].get('axes') or {}).get('target_motion')
    # 逐轴覆盖账本（如实标注 not_carried / unsupported / covered）
    result['support_status'], registry_coverage = axis_coverage(scene, registry, carriers, backend)
    result['axis_coverage'] = run_carriers or registry_coverage
    result['proposition'] = build_proposition(backend, mode, scene, exp_t, exp_r)
    # 三层验收判定（完整性 + 命题 + 指标有效性全必过）
    result.update(classify_acceptance_layers(result))
    # P0-3：黑盒 MCAP 落盘（按需/失败自动触发）+ 双机 PX4 `.ulg` 回收 + PlotJuggler 联合清单
    ep_run_dir = (os.path.dirname(os.path.dirname(result['summary_path']))
                  if result.get('summary_path') else None)
    ulog_dest = (os.path.join(ep_run_dir, 'px4_logs')
                 if ep_run_dir else os.path.join(out_dir, 'px4_logs', bb_bag_name))
    ulog_report = agc_blackbox.collect_px4_ulogs(
        ulog_dest,
        agc_root=ROOT,
        px4_run_root=effective_px4_run_root,
        wall_start_unix_s=wall_start_unix_s,
    )
    if bb_recorder is not None:
        bag_report = bb_recorder.finish(
            os.path.join(out_dir, 'bags'),
            terminal_state=result.get('terminal_state'),
            reason_code=result.get('reason_code'),
            classification=result.get('classification'),
            start_failure=result.get('start_failure'),
            unexpected_child_exits=result.get('unexpected_child_crashes', ()),
            summary_doc=sm, metrics_dir=metrics_dir,
        )
    else:
        bag_report = {'mode': 'off', 'persisted': False, 'bag_dir': None,
                      'mcap_files': [], 'total_bytes': 0, 'trigger_reasons': []}
    if bag_report.get('persisted') or ulog_report.get('count', 0) > 0:
        manifest_dir = ep_run_dir or os.path.join(out_dir, 'bags', bb_bag_name)
        result['blackbox'] = agc_blackbox.write_blackbox_manifest(
            manifest_dir,
            bag_report=bag_report,
            ulog_report=ulog_report,
            scene=scene,
            seed=seed,
            terminal_state=result.get('terminal_state'),
            reason_code=result.get('reason_code'),
        )
    else:
        result['blackbox'] = {'bag': bag_report, 'px4_ulogs': ulog_report}
    if px4_before_snapshot is not None:
        iso_audit = worker_isolation.verify_px4_build_untouched(px4_before_snapshot, px4_build_dir)
        iso_path = os.path.join(out_dir, 'metrics', 'px4_writable_isolation.json')
        os.makedirs(os.path.dirname(iso_path), exist_ok=True)
        with open(iso_path, 'w', encoding='utf-8') as fh:
            json.dump(iso_audit, fh, indent=2, ensure_ascii=False)
        result['px4_writable_isolation'] = {
            'ok': iso_audit['ok'],
            'changed_files': iso_audit['changed_files'],
            'log_changed': iso_audit['log_changed'],
            'report_path': iso_path,
        }
    return result


# （2026-10-20，ADR-0027）—— **infra 重试协议**（机器噪声，非实验处理）：
# 本机 uXRCE-DDS agent 侧创建 participant 的时延**间歇**达 1.7–2.7 s（良好时 0.67–0.73 s），
# 超过 PX4 客户端**硬编码**的 1000 ms 预算（`uxrce_dds_client.cpp` 的
# `uxr_run_session_until_all_status(&session, 1000, ...)`）→ PX4 报 `create entities failed:
# participant: 255` 并 `return`（**不**重试）→ 无 `rt/fmu/out/*` writer → 无 `/agc/air/odom`
# → 不起飞 → `air_hover_timeout`（INFRA_FAILURE）。
# 判据**唯一来源** = `agc_rl.termination.classify_episode_outcome` 的 `classification`：
# * `classification == 'infra'`（含 `INFRA_FAILURE` 与未达终态的墙钟截断）→ **重试**该 (arm, seed)；
# * `classification == 'mission'`（含 `MISSION_FAILED(TIMEOUT)`，契约 超时属任务终态）→ **一律不重试**
# （不得以重试掩盖 mission 结果）。
# 证据纪律：每次尝试**各留产物**——首试沿用原 `log_tag`，第 k 次重试追加 `.r<k>` 后缀（日志不覆盖）；
# 逐次 run_id / 终态 / 原因记入 `infra_attempts`（审计）；上报结果为**最后一次尝试**。
def run_episode_with_infra_retry(*args, infra_retries=0, **kwargs):
    """`run_episode` 的 infra 重试包装（协议见上）。`infra_retries=0` = 关闭（既有行为不变）。"""
    base_tag = kwargs.get('log_tag', '')
    attempts = []
    for k in range(int(infra_retries) + 1):
        kwargs['log_tag'] = base_tag if k == 0 else '%s.r%d' % (base_tag or 'ep', k)
        attempt_kwargs = dict(kwargs)
        if k:
            # An explicit ID is only the first attempt's. Retrying must never reuse it.
            attempt_kwargs.pop('episode_run_id', None)
        r = run_episode(*args, **attempt_kwargs)
        attempts.append({
            'attempt': k, 'log_tag': kwargs['log_tag'],
            'terminal_state': r.get('terminal_state'), 'reason_code': r.get('reason_code'),
            'classification': r.get('classification'), 'run_id': r.get('run_id'),
            'summary_path': r.get('summary_path'), 'wall_elapsed_s': r.get('wall_elapsed_s'),
        })
        if r.get('proc_exit_confirmed') is False or r.get('classification') != 'infra' or k == int(infra_retries):
            break
    r['infra_attempts'] = attempts
    r['infra_retries_used'] = len(attempts) - 1
    r['infra_retry_protocol'] = 'ADR-0027（infra 重试上限 %d）' % int(infra_retries)
    return r


FIDELITY_OVERRIDE_NAMES = (
    'viz', 'car_enable_lidar', 'nadir_camera_type', 'nadir_resolution',
    'nadir_update_rate_hz', 'enable_nadir_seg', 'enable_shadows',
)


def resolve_runner_fidelity(args):
    overrides = {name: getattr(args, name) for name in FIDELITY_OVERRIDE_NAMES
                 if getattr(args, name) is not None}
    profile = resolve_fidelity_preset(
        args.fidelity_preset, backend=args.backend, step_mode=args.step_mode,
        px4_sim_model=args.px4_sim_model,
        headless=(args.mode == 'headless' if args.mode is not None
                  else (True if args.fidelity_preset is None else None)), **overrides)
    if args.backend is not None:
        overrides['backend'] = args.backend
    if args.step_mode is not None:
        overrides['step_mode'] = args.step_mode
    if args.px4_sim_model is not None:
        overrides['px4_sim_model'] = args.px4_sim_model
    return profile, overrides


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenes', default=None, help='逗号分隔场景 id；缺省配合 --all')
    ap.add_argument('--all', action='store_true', help='跑登记表全部配置')
    ap.add_argument('--world-map', default='', help='覆盖场景默认地图')
    ap.add_argument('--target-motion', default='', help='使用指定目标运动规则')
    ap.add_argument('--planner', default='', help='地面路径规划算法（见 ground_algorithms.yaml）')
    ap.add_argument('--trajectory-tracker', default='', help='地面轨迹跟踪算法（见 ground_algorithms.yaml）')
    ap.add_argument('--air-follower', default='', help='空中目标跟随算法（见 air_algorithms.yaml）')
    ap.add_argument('--air-controller', default='', help='空中位置环控制器算法（见 air_algorithms.yaml）')
    ap.add_argument('--seeds', default='0', help='逗号分隔 seed')
    ap.add_argument('--mode', choices=['headless', 'gui'])
    ap.add_argument('--gui-render-backend', default='auto',
                    choices=['auto', 'software'],
                    help='GUI 渲染后端；auto=系统驱动，software=显式使用 Mesa 软件渲染')
    ap.add_argument('--timeout', type=float, default=150.0, help='单回合等待终态上限（秒）')
    ap.add_argument('--wall-watchdog-s', type=float, default=None,
                    help='episode 墙钟看门狗预算（秒）；缺省回落到 --timeout')
    ap.add_argument('--ready-timeout-s', type=float, default=60.0,
                    help='等待 /agc/task/start 服务就绪的上限（秒）')
    ap.add_argument('--campaign', default='mission-eval')
    ap.add_argument('--run-id', help='campaign report ID; for one episode outside mission-eval, also its logger ID')
    ap.add_argument('--episode-run-id', help='exact logger run ID for a single episode')
    ap.add_argument('--reuse-launch', type=int, default=1,
                    help='episodes per launch; only 1 is supported until complete reset isolation is verified')
    ap.add_argument('--fidelity-preset', help=' | '.join(FIDELITY_PRESETS)
                    + f'；兼容：{COMPAT_FIDELITY_PRESET}')
    for name, choices in (
        ('viz', ('true', 'false')), ('car-enable-lidar', ('true', 'false')),
        ('nadir-camera-type', ('depth', 'rgbd')), ('nadir-resolution', ('1152', '768', '512')),
        ('nadir-update-rate-hz', None), ('enable-nadir-seg', ('true', 'false')),
        ('enable-shadows', ('auto', 'true', 'false')),
    ):
        ap.add_argument('--' + name, choices=choices)
    # 命令源单一选择——`rl`（RL 主控）默认 / `baseline`（Navfn + 自研 LQR 离线对照基线）。
    # 由 main.launch.py 透传至 ground_bringup；缺省 `rl` → 既有 证据行为不变。
    # 2026-11-04 清退：`--command-source` 只剩 rl / baseline（train / rl_high 随 结档删除）；
    ap.add_argument('--safety-enforce', choices=['on', 'off'], default='on',
                    help='地面安全层执行模式，off=记录判定并透传命令（仅 full 纯仿真）')
    ap.add_argument('--command-source', default='rl', choices=['rl', 'baseline'])
    # （P1 / T6）：backend 与观测来源覆盖（缺省不变：lightweight / backend 能力表值）。
    ap.add_argument('--backend', choices=['lightweight', 'full'])
    # 视觉定位路径已于 2026-11-04 退役：感知路径与视觉后端两个 CLI 参数一并删除。
    ap.add_argument('--px4-sim-model',
                    help='己方 PX4 gz 机型（缺省 gz_x500）')
    ap.add_argument('--target-source', default='', choices=['', 'air_fusion', 'gt_adapter'])
    ap.add_argument('--target-gate', choices=['off', 'on'],
                    help='目标采样：off=真值直通（默认），on=解析几何门控')
    ap.add_argument('--research-arm', default='', choices=['', 'coop', 'noncoop'],
                    help='P1 研究臂（要求 full）：coop=共享地面里程计；noncoop=独立跟随')
    # ADR-0022：终态后继续采到**固定观测时长**（自 start 起、仿真钟秒；0=旧行为，终态即拆）
    ap.add_argument('--obs-horizon-s', type=float, default=0.0)
    # 放宽（2026-10-20）：/agc/task/start 等待上限（s）——须 ≥ task_manager 的 air_hover_timeout_s
    # （PX4 慢热时 start 事务内含悬停等待；缺省 60 > 45）。
    ap.add_argument('--start-timeout-s', type=float, default=60.0)
    ap.add_argument('--own-px4-delay-s', type=float, default=None,
                    help='己方 PX4 启动时间下限（秒）；缺省沿用 launch 默认（无额外延迟）')
    ap.add_argument('--target-px4-delay-s', type=float, default=None,
                    help='目标机 PX4 启动时间下限（秒）；缺省沿用 launch 默认（无额外延迟）')
    ap.add_argument('--worker-id', type=int, default=os.environ.get('AGC_WORKER_ID') or None,
                    help='多 worker 标识（分配独立端口、GZ_PARTITION、run_id 与 PX4 运行根）')
    ap.add_argument('--px4-run-root', default=None,
                    help='PX4 可写运行根（留空则每回合自动创建在证据目录的 px4/ 下）')
    ap.add_argument('--agent0-port', type=int, default=None,
                    help='己方 MicroXRCEAgent UDP 端口（带 --worker-id 时自动按步长偏移）')
    ap.add_argument('--agent1-port', type=int, default=None,
                    help='目标机 MicroXRCEAgent UDP 端口（带 --worker-id 时自动按步长偏移）')
    ap.add_argument('--step-mode', choices=['realtime', 'lockstep_sync'],
                    help='仿真步进模式：realtime | lockstep_sync')
    ap.add_argument('--sim-rtf', default='auto',
                    help='仿真 RTF 上限：auto | 有限非负数值')
    ap.add_argument('--blackbox', default=None, choices=['off', 'ring', 'always'],
                    help='P0-3 黑盒 MCAP 录包模式：off | ring（失败自动落盘）| always；缺省读 RECORD_ROSBAG 或 ring')
    ap.add_argument('--blackbox-grids', action='store_true', help='录制导航网格与规划输入')
    ap.add_argument('--task-replay-trace', action='store_true', help='记录任务核心离线回放输入')
    ap.add_argument('--safety-replay-trace', action='store_true', help='记录安全层离线回放输入（full）')
    ap.add_argument('--blackbox-window-s', type=float,
                    default=agc_blackbox.DEFAULT_RING_WINDOW_S,
                    help='P0-3 环形缓冲保留时长（秒，建议 30–60，默认 %.0f）'
                    % agc_blackbox.DEFAULT_RING_WINDOW_S)
    args = ap.parse_args()
    for suffix in ('timeout', 'wall_watchdog_s', 'ready_timeout_s', 'start_timeout_s'):
        seconds = getattr(args, suffix)
        if seconds is not None and (not math.isfinite(seconds) or seconds <= 0.0):
            ap.error('--%s must be finite positive seconds' % suffix.replace('_', '-'))
    try:
        seeds = [int(s) for s in args.seeds.split(',')]
        validate_reuse_count(args.reuse_launch, seeds)
        validate_run_id(args.campaign)
        if args.run_id is not None:
            validate_run_id(args.run_id)
        if args.episode_run_id is not None:
            validate_run_id(args.episode_run_id)
        args.fidelity_expected, args.fidelity_overrides = resolve_runner_fidelity(args)
    except ValueError as exc:
        ap.error(str(exc))
    args.backend = args.fidelity_expected['backend']
    args.mode = 'headless' if args.fidelity_expected['headless'] else 'gui'
    args.step_mode = args.fidelity_expected['step_mode']
    if args.safety_enforce == 'off' and args.backend != 'full':
        ap.error('--safety-enforce off 需要 full 后端')
    if args.safety_replay_trace and args.backend != 'full':
        ap.error('--safety-replay-trace 需要 full 后端')

    registry = _registry()
    carriers = _carriers()
    if args.all:
        scenes = list(registry.keys())
    elif args.scenes:
        scenes = [s.strip() for s in args.scenes.split(',') if s.strip()]
    else:
        ap.error('需 --scenes 或 --all')
    unknown = sorted(set(scenes) - set(registry))
    if unknown:
        ap.error('未知运行配置：%s' % ', '.join(unknown))
    if args.target_motion and (args.backend != 'full' or
                               args.target_motion not in carriers['target_motion']):
        ap.error('目标运动需要 full 后端和已登记规则：%s' % args.target_motion)
    if not scenes:
        ap.error('至少需要一个运行配置')
    if len(set(scenes)) != len(scenes) or len(set(seeds)) != len(seeds):
        ap.error('同次运行中的场景和种子各自必须唯一')

    if args.episode_run_id is not None and len(scenes) * len(seeds) != 1:
        ap.error('--episode-run-id requires exactly one episode')
    if os.getenv(PATH_ENV) and len(scenes) * len(seeds) != 1:
        ap.error(f'{PATH_ENV} requires exactly one episode without retries')
    try:
        # Evaluation pairs must not switch DDS/network isolation with the GUI toggle.
        runtime_envelope.enter([sys.executable, *sys.argv], resource_scope=True,
                               isolate=args.backend == 'full' and args.mode == 'headless'
                               and args.worker_id is None and args.fidelity_preset not in EVALUATION_PRESETS)
    except (OSError, RuntimeError, ValueError) as exc:
        ap.error(str(exc))

    # Linux abstract sockets are scoped to the network namespace (ADR-0020).
    # When --worker-id is set, scope the lock per worker so isolated multi-worker runs
    # can also execute cleanly when host AppArmor blocks unprivileged netns.
    sock_name = ('\0agc_episode_runner_w%d' % args.worker_id
                 if args.worker_id is not None else '\0agc_episode_runner')
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as guard:
        try:
            guard.bind(sock_name)
        except OSError as exc:
            if exc.errno != errno.EADDRINUSE:
                raise
            ap.error('当前网络命名空间已有 episode_runner，请串行运行')
        return run_campaign(args, scenes, seeds, registry, carriers)


def run_campaign(args, scenes, seeds, registry, carriers):
    validate_reuse_count(getattr(args, 'reuse_launch', 1), seeds)
    wall_watchdog_s = args.wall_watchdog_s if args.wall_watchdog_s is not None else args.timeout
    campaign = validate_run_id(args.campaign)
    run_id = validate_run_id(args.run_id or f'{datetime.now():%Y%m%d}-{campaign}-{uuid4().hex}')
    episode_run_id = getattr(args, 'episode_run_id', None)
    if episode_run_id is not None and len(scenes) * len(seeds) != 1:
        raise ValueError('--episode-run-id requires exactly one episode')
    if len(scenes) * len(seeds) == 1:
        logger_campaign = registry[scenes[0]].get('params', {}).get('run_logger', {}).get(
            'campaign', 'mission-eval')
        if episode_run_id is None and campaign != logger_campaign:
            episode_run_id = args.run_id
        if episode_run_id is not None:
            validate_run_id(episode_run_id)
            if (campaign, run_id) == (logger_campaign, episode_run_id):
                raise ValueError('campaign report and logger summary must use distinct directories')
            logger_dir = os.path.join(ROOT, 'experiments', validate_run_id(logger_campaign), episode_run_id)
            if os.path.lexists(logger_dir):
                raise FileExistsError(f'logger run directory already exists: {logger_dir}')
    out_dir = os.path.join(ROOT, 'experiments', campaign, run_id)
    try:
        os.makedirs(out_dir)
    except FileExistsError as exc:
        raise SystemExit(f'[episode_runner] 证据目录已存在，请使用新的 run-id：{out_dir}') from exc
    os.mkdir(os.path.join(out_dir, 'log'))
    os.mkdir(os.path.join(out_dir, 'metrics'))

    # DDS 策略必须作用于**本进程自己的** rclpy 上下文：本 runner 自己也要订阅
    # `/agc/task/state`、`/agc/air/odom`、gt 等做就绪门与终态判定。若只把策略写进
    # 子进程的 launch_env 而漏了 os.environ，Monitor 会退到默认 `SUBNET`+默认传输 ——
    # 在本机（`lo` 无组播）表现为"配对成功但用户数据零送达"→ 就绪门永不通过
    # （`ready=false` / `start_message=service unavailable`），整链看着像卡死。
    # 见 docs/conventions/整链排障速查.md#dds-transport。
    try:
        effective_wid = (args.worker_id if getattr(args, 'worker_id', None) is not None
                         else os.environ.get('AGC_WORKER_ID'))
        if effective_wid is not None and str(effective_wid) != '':
            worker_isolation.apply_worker_dds_env(
                os.environ, effective_wid, demo_dds)
        else:
            demo_dds.apply(os.environ)
    except ValueError as exc:
        raise SystemExit('[episode_runner] DDS 传输策略非法：%s' % exc) from exc

    rclpy.init()
    episodes = []
    cleanup_failed = False
    for scene in scenes:
        if cleanup_failed:
            break
        for seed in seeds:
            # unsupported 场景**拒绝运行**并如实记账（不启动 launch）
            support_status = registry.get(scene, {}).get('support_status', 'supported')
            if str(support_status).startswith('unsupported'):
                print('=== episode: %s seed=%d [SKIP unsupported=%s] ===' % (
                    scene, seed, support_status))
                episodes.append(skipped_result(scene, seed, registry, carriers, args.backend))
                continue
            print('=== episode: %s seed=%d [command_source=%s] ===' % (
                scene, seed, args.command_source))
            r = run_episode(scene, seed, registry, args.mode, wall_watchdog_s, out_dir, carriers,
                            ready_timeout_s=args.ready_timeout_s,
                            command_source=args.command_source, shield='true',
                            backend=args.backend, target_source=args.target_source,
                            target_gate=args.target_gate,
                            research_arm=args.research_arm,
                            obs_horizon_s=args.obs_horizon_s,
                            start_timeout_s=args.start_timeout_s,
                            own_px4_delay_s=args.own_px4_delay_s,
                            target_px4_delay_s=args.target_px4_delay_s,
                            worker_id=getattr(args, 'worker_id', None),
                            px4_run_root=getattr(args, 'px4_run_root', None),
                            agent0_port=getattr(args, 'agent0_port', None),
                            agent1_port=getattr(args, 'agent1_port', None),
                            step_mode=getattr(args, 'step_mode', 'realtime'),
                            sim_rtf=getattr(args, 'sim_rtf', 'auto'),
                            gui_render_backend=args.gui_render_backend,
                            px4_sim_model=args.px4_sim_model, world_map=args.world_map,
                            target_motion=args.target_motion,
                            planner=args.planner,
                            trajectory_tracker=args.trajectory_tracker,
                            air_follower=args.air_follower,
                            air_controller=args.air_controller,
                            episode_run_id=episode_run_id,
                            fidelity_preset=getattr(args, 'fidelity_preset', None),
                            fidelity_overrides=getattr(args, 'fidelity_overrides', None),
                            fidelity_expected=getattr(args, 'fidelity_expected', None),
                            safety_enforce=args.safety_enforce == 'on',
                            blackbox_include_grids=getattr(args, 'blackbox_grids', False),
                            task_replay_trace=getattr(args, 'task_replay_trace', False),
                            safety_replay_trace=getattr(args, 'safety_replay_trace', False),
                            blackbox_mode=agc_blackbox.parse_blackbox_mode(
                                getattr(args, 'blackbox', None), default='ring'),
                            blackbox_window_s=getattr(
                                args, 'blackbox_window_s', agc_blackbox.DEFAULT_RING_WINDOW_S))
            print('  terminal=%s reason=%s expected_match=%s pass=%s integrity=%s outcome_class=%s shield=%s reset=%s'
                  % (r.get('terminal_state'), r.get('reason_code'), r.get('expected_match'),
                     r.get('pass'), r.get('layer_integrity'), r.get('outcome_class'),
                     _num_str(r.get('shield_infeasible_rate')),
                     _num_str(r.get('reset_failure_rate'))))
            episodes.append(r)
            if r.get('proc_exit_confirmed') is False:
                cleanup_failed = True
                print('[episode_runner] cleanup unconfirmed; not starting further episodes', file=sys.stderr)
                break
    rclpy.shutdown()

    # 指标汇总（均值仅基于有效样本；缺失 / not_applicable 如实标注）+ 三层验收汇总。
    metric_completeness = summarize_metrics(episodes)
    layer_summary = summarize_layers(episodes)
    rtfs = [e['rtf'] for e in episodes if e.get('rtf') is not None]
    report = {
        'run_id': run_id, 'campaign': args.campaign, 'mode': args.mode,
        # 后端 / launch 标注取实际 CLI 参数，不把 full 链冒充 lightweight。
        'backend': args.backend, 'launch': LAUNCH, 'reuse_launch': 1,
        'requested_fidelity_preset': getattr(args, 'fidelity_preset', None),
        # 命令源（rl | baseline）——baseline = Navfn + 自研 LQR 离线对照基线。
        'command_source': args.command_source,
        'shield': 'true',
        'ground_safety_enforce': args.safety_enforce == 'on',
        'git_commit': next((e.get('git_commit') for e in episodes if e.get('git_commit')), 'unknown'),
        'n_episodes': len(episodes),
        # 两指标（均值仅基于**有效**样本；缺失 / not_applicable 如实标注，不以 0 冒充）
        'shield_infeasible_rate': metric_completeness['shield_infeasible_rate']['value'],
        'reset_failure_rate': metric_completeness['reset_failure_rate']['value'],
        'metric_completeness': metric_completeness,
        'mission_opportunity_v1': summarize_mission_opportunity(episodes),
        'expected_match_count': sum(1 for e in episodes if e.get('expected_match')),
        'pass_count': sum(1 for e in episodes if e.get('pass')),
        # 三层验收汇总（任一未过均如实列出，便于定位假绿来源）
        **layer_summary,
        # 覆盖账本（逐轴 status 汇总）+ unsupported / not_carried 如实计数
        'axis_coverage_ledger': build_axis_ledger(episodes),
        'unsupported_episodes': [e['scene'] for e in episodes if e.get('unsupported')],
        'not_carried_axes': sorted({ax for e in episodes
                                    for ax, c in (e.get('axis_coverage') or {}).items()
                                    if c.get('status') == 'not_carried'}),
        'time_budgets': TIME_BUDGETS,
        # coverage 汇总（逐轴 value + evidence；未覆盖轴如实标注）
        'coverage': build_coverage(args.mode, episodes, args.backend),
        'full_chain_note': full_chain_note(args.backend),
        'rtf_mean': (sum(rtfs) / len(rtfs)) if rtfs else None,
        'wall_watchdog_s': wall_watchdog_s,
        'episodes': episodes,
        # （实验产物规范）：campaign 报告**引用**每个 episode run 的不可变产物（run_id + config/）。
        'run_references': [
            {'scene': e['scene'], 'seed': e['seed'], 'run_id': e.get('run_id'),
             'run_dir': os.path.relpath(os.path.dirname(os.path.dirname(e['summary_path'])), ROOT),
             'scene_manifest': 'config/scene_manifest.json',
             'params_applied': 'config/params_applied.yaml'}
            for e in episodes if e.get('same_run_verified')
        ],
        # 口径标注：与旧义（RL 安全集为空）**不可直接对照**
        'metric_notes': {
            'shield_infeasible_rate':
                '重定义：安全层触发(STOP/SLOWDOWN)且触发时不可行(前向扫描≤contact_dist 或 TTC<ttc_min)'
                ' 的事件占比；与旧义(RL 安全集为空)不可直接对照。',
            'reset_failure_rate': '复位重试耗尽(>3)或复位服务失败的 episode 占比（本 runner 汇总）。',
        },
    }
    with open(os.path.join(out_dir, 'metrics', 'report.json'), 'w') as f:
        json.dump(report, f, indent=2, ensure_ascii=False)

    md = ['# campaign 报告 · %s' % run_id,
          '', '- git: `%s`' % report['git_commit'], '- 回合数: %d' % report['n_episodes'],
          '- backend: `%s` · launch: `%s` · mode: `%s`' % (
              report['backend'], report['launch'], report['mode']),
          '- 期望终态命中: %d/%d' % (report['expected_match_count'], report['n_episodes']),
          '',
          '> **%s**' % report['full_chain_note'],
          '', '## 覆盖矩阵（本报告可见轴；逐轴 value + evidence）']
    for axis, info in report['coverage'].items():
        md.append('- `%s` = %s — 证据: %s' % (axis, info.get('value'), info.get('evidence')))
    md += ['', '## 轴覆盖账本（unsupported / not_carried 如实标注）',
           '| axis | values | statuses |', '|---|---|---|']
    for axis, info in report['axis_coverage_ledger'].items():
        md.append('| %s | %s | %s |' % (
            axis, ','.join(str(v) for v in info.get('values', [])),
            ', '.join('%s=%d' % (k, v) for k, v in (info.get('statuses') or {}).items())))
    md += ['', '- `unsupported` 回合: %s（launch 拒绝运行）' % (report['unsupported_episodes'] or '无'),
           '- `not_carried` 轴: %s（轻量栈缺承载，未执行）' % (report['not_carried_axes'] or '无')]

    def _fmt_metric(summary):
        v = summary['value']
        vs = ('%.4f' % v) if isinstance(v, (int, float)) else '**not_applicable**'
        return '%s（valid=%d / missing=%d，缺失率=%.2f）' % (
            vs, summary['valid_count'], summary['missing_count'], summary['missing_ratio'])

    md += ['', '## 三层验收（完整性 + 终态命题 + 指标有效性；三层全必过）',
           '- 完整性通过: %d/%d · 命题通过: %d/%d · 指标有效: %d/%d' % (
               report['layer_integrity_count'], report['n_episodes'],
               report['layer_proposition_count'], report['n_episodes'],
               report['layer_metrics_count'], report['n_episodes']),
           '- 完整性未过（缺 summary / 未退出 / 无同 run 关联）: %s' % (
               report['integrity_failures'] or '无'),
           '- 缺 summary 回合: %s（缺失计入分母，**不**剔除）' % (
               report['summary_missing_episodes'] or '无'),
           '', '## 感知层（两条独立命题；**不**合并成一句"感知通过"）',
           ]
    for e in episodes:
        pe = e.get('perception_evidence') or {}
        if not pe:
            continue
        tl = pe.get('target_link') or {}
        om = pe.get('obstacle_map') or {}
        md.append('- `%s`/seed=%d — 目标链路: source=%s · detection=**%s** · latency=%s' % (
            e['scene'], e['seed'], tl.get('source', 'n/a'), tl.get('detection', 'n/a'),
            tl.get('latency_s')))
        md.append('  · 障碍地图: quality=**%s**%s' % (
            om.get('quality', 'n/a'),
            '' if om.get('quality') == 'carried'
            else '（source_msgs=%s, gap_p50=%ss）' % (
                om.get('source_msgs'), om.get('gap_p50_s'))))
    md += ['', '## 指标（口径标注；均值仅基于有效样本）',
           '- `shield_infeasible_rate`: %s — %s' % (
               _fmt_metric(report['metric_completeness']['shield_infeasible_rate']),
               report['metric_notes']['shield_infeasible_rate']),
           '- `reset_failure_rate`: %s — %s' % (
               _fmt_metric(report['metric_completeness']['reset_failure_rate']),
               report['metric_notes']['reset_failure_rate']),
           '', '## 回合明细（pass=三层全必过；见「命题」列）',
           '| scene | seed | terminal | reason | integrity | proposition | metrics | pass | outcome_class | 命题 |',
           '|---|---|---|---|---|---|---|---|---|---|']
    for e in episodes:
        md.append('| %s | %d | %s | %s | %s | %s | %s | %s | %s | %s |' % (
            e['scene'], e['seed'], e.get('terminal_state'), e.get('reason_code'),
            e.get('layer_integrity'), e.get('layer_proposition'), e.get('layer_metrics'),
            e.get('pass'), e.get('outcome_class', 'n/a'), e.get('proposition', 'n/a')))
    rm_episodes = [e for e in episodes if isinstance(e.get('resource_metrics'), dict)]
    if rm_episodes:
        md += ['', '## 算力余量与感知耗时',
               '| scene | seed | RTF | 整机 CPU mean/p95 | GPU mean/p95 | nadir 单帧 p95/max (ms) | Top 节点 CPU (1核=100%) |',
               '|---|---|---|---|---|---|---|']
        for e in rm_episodes:
            rm = e['resource_metrics']
            h_cpu = ((rm.get('host') or {}).get('cpu_pct') or {})
            g = rm.get('gpu') or {}
            g_util = g.get('util_pct') or {}
            nadir = ((rm.get('perception_timing') or {}).get('nadir_projection') or {})
            n_ms = nadir.get('frame_wall_ms') or {}
            top = (rm.get('nodes') or [None])[0]
            h_txt = ('%.1f%% / %.1f%%' % (h_cpu['mean'], h_cpu.get('p95', h_cpu['mean']))
                     if h_cpu.get('mean') is not None else 'n/a')
            g_txt = ('%.1f%% / %.1f%%' % (g_util['mean'], g_util.get('p95', g_util['mean']))
                     if g.get('available') and g_util.get('mean') is not None else 'n/a')
            n_txt = ('%.1f / %.1f (%d 帧)' % (
                     n_ms['p95'], n_ms.get('max', n_ms['p95']), int(nadir.get('frames') or 0))
                     if nadir.get('frames') and n_ms.get('p95') is not None else 'n/a')
            t_txt = ('`%s` %.1f%%' % (top.get('name', '?'), top['cpu_pct_mean'])
                     if isinstance(top, dict) and top.get('cpu_pct_mean') is not None else 'n/a')
            rtf_v = e.get('rtf')
            md.append('| %s | %d | %s | %s | %s | %s | %s |' % (
                e['scene'], e['seed'],
                ('%.3f' % rtf_v) if isinstance(rtf_v, (int, float)) else 'n/a',
                h_txt, g_txt, n_txt, t_txt))
    with open(os.path.join(out_dir, 'metrics', 'report.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')

    print('\nreport → %s' % os.path.join(out_dir, 'metrics', 'report.json'))
    print('report → %s' % os.path.join(out_dir, 'metrics', 'report.md'))
    # 退出码以**三层全必过**的 pass_count 为准（不再只看期望终态字符串匹配）。
    return 0 if (report['n_episodes'] > 0 and report['pass_count'] == report['n_episodes']) else 1


if __name__ == '__main__':
    sys.exit(main())
