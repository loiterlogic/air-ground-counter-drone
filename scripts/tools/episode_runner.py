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
import glob
import json
import os
import random
import signal
import socket
import subprocess
import sys
import time
from datetime import datetime

import yaml
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry

from agc_msgs.msg import AgcTaskState
from std_srvs.srv import Trigger
from std_msgs.msg import Bool
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# P0（T3）：GUI renderer 证据按 run 有界（snapshot + probe），不再读共享日志“最近一次”。
import gui_renderer_evidence  # noqa: E402

# DDS 发现范围 / 传输的**配置文件**（2026-11-04）：原先写死 LOCALHOST，在 `lo` 无组播的
# 机器上整链零送达。判据见 docs/conventions/整链排障速查.md#dds-transport。
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'demo'))
import dds_transport as demo_dds  # noqa: E402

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
LAUNCH = 'main.launch.py'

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
        self.create_subscription(AgcTaskState, '/agc/task/state', self._on, 20)
        self.create_subscription(Clock, '/clock', self._on_clock, 1)
        self.create_subscription(PoseStamped, GT_CAR_TOPIC, self._on_gt_car, 10)
        self.create_subscription(PoseStamped, GT_TARGET_TOPIC, self._on_gt_target, 10)
        self.create_subscription(TwistStamped, CMD_TOPIC, self._on_cmd, 20)
        self.create_subscription(Bool, ODOM_VALID_TOPIC, self._on_odom_valid, 10)
        # latched 发布端（map_adapter 用 transient_local），订阅端必须同为 transient_local 才收得到首帧。
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, MAP_VALID_TOPIC, self._on_map_valid, latched)
        self.create_subscription(Odometry, AIR_ODOM_TOPIC, self._on_air, 10)
        self.cli = self.create_client(Trigger, '/agc/task/start')

    def _on(self, m):
        self.state = m.state
        self.state_name = m.state_name
        self.reason = m.reason_code
        if m.state in TERMINALS and self.terminal_wall is None:
            self.terminal_wall = time.monotonic()

    def _on_clock(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9
        if self.sim_first is None:
            self.sim_first = self.sim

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

    def sim_span(self):
        return (self.sim_first, self.sim)

    def start(self, timeout=20.0):
        if not self.cli.wait_for_service(timeout_sec=timeout):
            return False, 'service unavailable'
        fut = self.cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        self.sim_at_start = self.sim   # ADR-0022：固定观测时长基准（start 时刻的仿真钟）
        if not fut.done():
            return None, 'timeout'  # 服务端可能仍在完成已发出的事务。
        response = fut.result()
        return response.success, response.message

    def wait_terminal(self, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state in TERMINALS:
                return True
        return False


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

    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        if launch_proc is not None and launch_proc.poll() is not None:
            return False
        rclpy.spin_once(mon, timeout_sec=0.1)
        if _ok():
            return True
    return _ok()


def _group_alive(pgid):
    """进程组是否仍存活（`killpg(pgid, 0)` 探测；无成员 → ProcessLookupError）。"""
    if pgid is None:
        return False
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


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


def _proc_env_has(pid, key, value):
    """ADR-0020：读取 /proc/<pid>/environ，判断是否带指定环境变量。

 仅用于 的**清场归属**；读不到（权限 / 已退出）→ False，绝不误杀。
    """
    try:
        with open('/proc/%s/environ' % pid, 'rb') as f:
            data = f.read().decode('utf-8', 'replace').split('\x00')
    except (OSError, IOError):
        return False
    return ('%s=%s' % (key, value)) in data


def sweep_stale_processes(log_path=None, worker_id=None):
    """ADR-0027/0077：运行前清场。返回被 SIGKILL 的 `[(pid, cmdline), ...]`（并追加到 run 日志作审计）。

 `worker_id=None` = 单 worker 既有行为（清理全部本项目特征进程）；
 `worker_id=<id>` = 归属清场：只清 `AGC_WORKER_ID` 等于本 worker 的进程，
 没有该标记的进程一律不杀（属于其它 worker / 机器上其它系统）。
    """
    me = os.getpid()
    killed = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit() or int(entry) == me:
            continue
        try:
            with open('/proc/%s/cmdline' % entry, 'rb') as f:
                raw = f.read().decode('utf-8', 'replace').split('\x00')
        except (OSError, IOError):
            continue
        if worker_id is not None and not _proc_env_has(entry, 'AGC_WORKER_ID', str(worker_id)):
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
            os.kill(int(entry), signal.SIGKILL)
        except OSError:
            continue
        killed.append((int(entry), cmd))
    if killed and log_path:
        with open(log_path, 'a') as f:
            f.write('=== ADR-0027 运行前清场：清理残留进程 %d 个 ===\n' % len(killed))
            for pid, cmd in killed:
                f.write('  - pid %d: %s\n' % (pid, cmd))
    return killed


def _reap_process_group(proc, pgid):
    """受限进程组回收——SIGINT（优雅）→ wait → SIGKILL（清理游离子进程）→ 轮询确认整组退出。

 仅回收**本 run 的进程组**（Popen `start_new_session=True`；`pgid` 在 Popen 后即取，防 leader 先死
    无法按 pid 反查组）。**不**匹配裸名、**不**杀其它会话。`ros2 launch` 可能先退出而让子进程（如 gz sim）
 **忽略 SIGINT 存活**，故**无论 launch 是否已退**都补发组 SIGKILL，并轮询至整组回收（避免跨回合残留
 相互链路中断）。返回 `(exit_confirmed, returncode)`。
    """
    def _sig(sig):
        try:
            os.killpg(pgid, sig)
        except (ProcessLookupError, TypeError):
            pass

    _sig(signal.SIGINT)
    try:
        proc.wait(timeout=REAP_SIGINT_S)
    except subprocess.TimeoutExpired:
        pass
    _sig(signal.SIGKILL)   # 清理可能忽略 SIGINT 的游离子进程（launch 可能已退出）
    try:
        proc.wait(timeout=REAP_SIGKILL_S)
    except subprocess.TimeoutExpired:
        pass
    deadline = time.monotonic() + REAP_SIGKILL_S
    while _group_alive(pgid) and time.monotonic() < deadline:
        time.sleep(0.2)
    return (not _group_alive(pgid)), proc.returncode

def run_episode(scene, seed, registry, mode, wall_watchdog_s, out_dir, carriers, ready_timeout_s,
                command_source='rl', shield='true', backend='lightweight', target_source='',
                research_arm='', log_tag='', obs_horizon_s=0.0, goal_follow_target='',
                own_px4_delay_s=None, px4_warmup=None, target_px4_delay_s=None,
                worker_id=None, start_timeout_s=20.0, px4_run_root=None,
                gui_render_backend='auto', px4_sim_model='', world_map='', target_motion='',
                planner='', trajectory_tracker='', air_follower='', air_controller='',
                safety_enforce=True):
    if target_motion:
        declared = registry[scene]
        registry = dict(registry)
        registry[scene] = dict(declared, axes=dict(declared['axes'], target_motion=target_motion))
    scenario = registry[scene].get('params', {}).get('run_logger', {}).get('scenario', scene)
    world = os.path.join(ROOT, 'install/agc_sim/share/agc_sim/worlds/agc_world.sdf')
    gz = ('-r -v 3 ' if mode == 'gui' else '-s -r -v 3 ') + world
    # 臂配对：同一 (scene, seed) 会被**多个臂**各跑一次 → 日志名须带臂标识（否则后跑臂覆盖先跑臂，
    # 丢失同 run 证据）；缺省空 = 既有单臂调用不变。
    log = os.path.join(out_dir, 'log', 'ep_%s%s_%d.log' % (
        (log_tag + '_') if log_tag else '', scene, seed))
    os.makedirs(os.path.dirname(log), exist_ok=True)
    # ADR-0027：**运行前清场**（本 run 尚未创建任何进程 → 命中者必为上次 run 的残留 / 逃逸孤儿；
    # 实测污染会使 agent 侧 participant 创建 > PX4 的 1 s 预算 → 全链 infra）。
    stale_swept = sweep_stale_processes(log, worker_id=worker_id)
    # 先建 Monitor、再记墙钟起点、再 Popen：从 episode 一开始就记录 /clock
    mon = Monitor()
    wall_start_s = time.monotonic()
    # 修正：`wall_start_s` 为 **monotonic**（用于时长），与 `os.path.getmtime`（epoch）**不可比**；
    # 另记 epoch 起点专供「本 run 的 summary 归属」过滤，避免静默挂到同场景同 seed 的**旧** summary。
    wall_start_unix_s = time.time()
    launch_args = ['ros2', 'launch', 'agc_task', 'main.launch.py',
                   'agc_root:=%s' % ROOT,
                   'backend:=%s' % backend, 'scene:=%s' % scene, 'seed:=%d' % seed,
                   'gz_args:=%s' % gz, 'command_source:=%s' % command_source,
                   'gui_render_backend:=%s' % gui_render_backend]
    if world_map:
        launch_args.append('world_map:=%s' % world_map)
    if target_motion:
        launch_args.append('target_motion:=%s' % target_motion)
    if planner:
        launch_args.append('planner:=%s' % planner)
    if trajectory_tracker:
        launch_args.append('trajectory_tracker:=%s' % trajectory_tracker)
    if air_follower:
        launch_args.append('air_follower:=%s' % air_follower)
    if air_controller:
        launch_args.append('air_controller:=%s' % air_controller)
    # （P1）：观测来源覆盖（仅显式给出时透传，保持既有 调用不变）
    if target_source:
        launch_args.append('target_source:=%s' % target_source)
    if research_arm:
        launch_args.append('research_arm:=%s' % research_arm)
    if not safety_enforce:
        launch_args.append('safety_enforce:=false')
    # P2 v3（ADR-0022）：任务目标是否跟随**感知目标**——两臂同源，避免 A 拿真值固定目标。
    if goal_follow_target:
        launch_args.append('goal_follow_target:=%s' % goal_follow_target)
    # 视觉定位路径已于 2026-11-04 退役：`perception_path` / `vision_detector` /
    # `detector_backend` 三个 launch 参数已删除，故此处不再透传。
    # `px4_sim_model` 仍透传（它与视觉无关，是己方 PX4 机型选择）。
    if px4_sim_model:
        launch_args.append('px4_sim_model:=%s' % px4_sim_model)
    # ADR-0027（uXRCE 预热 / 错峰）：仅显式给出时透传；缺省沿用 main.launch.py 的默认
    # （px4_warmup=true / own_px4_delay_s=12.0），既有调用行为不变。
    if own_px4_delay_s is not None:
        launch_args.append('own_px4_delay_s:=%s' % own_px4_delay_s)
    if px4_warmup is not None:
        launch_args.append('px4_warmup:=%s' % px4_warmup)
    if target_px4_delay_s is not None:
        launch_args.append('target_px4_delay_s:=%s' % target_px4_delay_s)
    # （ADR-0020）：PX4 每实例可写运行根（仅显式给出时透传；空 = 既有共享 build 行为不变）
    if px4_run_root:
        launch_args.append('px4_run_root:=%s' % px4_run_root)
    # ADR-0020： worker 模式下给 run_logger 一个含 worker id 的唯一 run_id，
    # 避免同秒启动的两个 worker 写同一 experiments/mission-eval/<run_id>/（实测碰撞）。
    if worker_id is not None:
        _rid = '%s-%s-%d-%s-w%d-%04d' % (
            datetime.now().strftime('%Y%m%d'), scene, seed,
            datetime.now().strftime('%H%M%S'), worker_id, random.randint(0, 9999))
        launch_args.append('run_id_override:=%s' % _rid)
    # 整链 / 轻量栈都经 world_bringup 追加 `GZ_SIM_SYSTEM_PLUGIN_PATH`（该 launch 以
    # `EnvironmentVariable` 读取，**未导出即抛异常**）；此处按 archive 脚本先例显式导出，
    # 使 run 不依赖调用方 shell 环境（本机 gz 插件路径前提）。
    launch_env = dict(os.environ)
    # DDS 发现范围 / 传输：按本机能力探测（配置文件 `scripts/demo/dds_transport.py`）。
    # 原先无条件写死 `LOCALHOST`；在 `lo` 无 IFF_MULTICAST 的机器上（本机 WSL2 即如此）
    # 这会让整条链**零送达**——不是配置偏好问题，是根本连不上。
    try:
        launch_env['AGC_DDS_POLICY_USED'] = demo_dds.apply(launch_env)
    except ValueError as exc:
        raise SystemExit('[episode_runner] DDS 传输策略非法：%s' % exc) from exc
    # ADR-0020： worker 归属 / 隔离环境（单 worker 不设，保持既有行为不变）。
    if worker_id is not None:
        launch_env['AGC_WORKER_ID'] = str(worker_id)
        launch_env['GZ_PARTITION'] = 'agc_w_%s' % worker_id
        # worker 的硬要求只是「**禁 SHM**」（`/dev/shm` 不随 netns 隔离，否则跨 worker
        # 会通过共享段互发现）；发现范围沿用上面探测的结果，**不再**写死 LOCALHOST——
        # 在 `lo` 无组播的机器上写死它就是整条 worker 链零送达。
        launch_env['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'
        launch_env['ROS_DOMAIN_ID'] = '0'
    plugin_dir = os.path.join(ROOT, 'install', 'agc_sim', 'lib')
    launch_env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = plugin_dir + (
        ':' + launch_env['GZ_SIM_SYSTEM_PLUGIN_PATH']
        if launch_env.get('GZ_SIM_SYSTEM_PLUGIN_PATH') else '')
    # P0（T3）：GUI 证据边界——在起进程**之前**记下共享日志的当前版本，
    # 之后只读本 run 新增 / 变化的段（并行 GUI 或日志轮转不再互相串证据）。
    gui_log_snapshot = gui_renderer_evidence.snapshot() if mode == 'gui' else None
    gui_startup_probe = None
    gui_final_probe = None
    proc = subprocess.Popen(
        launch_args, env=launch_env,
        stdout=open(log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    try:
        pgid = os.getpgid(proc.pid)   # Popen 后即取组 id（防 leader 先死无法反查组）
    except ProcessLookupError:
        pgid = None

    result = {'scene': scene, 'seed': seed, 'scenario': scenario,
              'command_source': command_source, 'shield': shield,
              'ground_safety_enforce': safety_enforce,
              'backend': backend, 'target_source': target_source or None,
              # 视觉定位路径已于 2026-11-04 退役：report 两键**保留、值固定**（schema 不漂移）。
              'perception_path': 'truth',
              'detector_backend': 'none',
              'px4_sim_model': px4_sim_model or None,
              'research_arm': research_arm or None,
              'goal_follow_target': goal_follow_target or None,
              'px4_run_root': px4_run_root,
              'expected_terminal': registry[scene].get('expected_terminal'),
              'expected_reason': registry[scene].get('expected_reason'),
              # ADR-0027：运行前清场证据（本次清掉了哪些残留 / 孤儿；空 = 环境本就干净）
              'stale_swept_pids': [p for p, _ in stale_swept],
              'stale_swept_cmds': [c for _, c in stale_swept]}
    try:
        ready = wait_ready(mon, ready_timeout_s, require_air=(backend == 'full'),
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
        # P0（T3）：启动探测——见本 run 在就绪前写进共享日志的 renderer（有界段）。
        if gui_log_snapshot is not None:
            gui_startup_probe = gui_renderer_evidence.probe(gui_log_snapshot)
        # 有界稳定窗口（收集 /clock 起点），非固定 18 s 就绪依赖
        t_settle = time.monotonic() + 2.0
        while proc.poll() is None and time.monotonic() < t_settle:
            rclpy.spin_once(mon, timeout_sec=0.1)
        t_start_wall = time.monotonic()   # start 调用时刻（用于 state 同 episode 关联）
        launch_exit = proc.poll()
        if launch_exit is None:
            ok, msg = mon.start(timeout=start_timeout_s)
        else:
            ok, msg = False, f'launch exited before start (returncode={launch_exit})'
        result['started'] = bool(ok)
        result['start_message'] = msg
        if ok is False:
            reached = mon.terminal_wall is not None and mon.terminal_wall >= t_start_wall
            result['start_failure'] = msg or 'start rejected'
        else:
            remaining = max(wall_watchdog_s - (time.monotonic() - wall_start_s), 1.0)
            reached = mon.wait_terminal(remaining)
        # ADR-0022：终态后**不立即拆除**——继续采到**固定观测时长**（自 start 起、按仿真钟），使
        # `visibility_metrics`（window_fixed_v1）的分母不随"早成功"截断（消除饱和 / 选择效应）。
        # 上限仍受墙钟看门狗约束（仿真不推进时如实早停）。
        if ok is not False and obs_horizon_s > 0 and mon.sim_at_start is not None:
            t_lim = time.monotonic() + max(
                wall_watchdog_s - (time.monotonic() - wall_start_s), 1.0)
            while time.monotonic() < t_lim:
                rclpy.spin_once(mon, timeout_sec=0.2)
                if mon.sim is None or (mon.sim - mon.sim_at_start) >= obs_horizon_s:
                    break
            result['obs_horizon_s'] = obs_horizon_s
            result['obs_horizon_reached'] = bool(
                mon.sim is not None and (mon.sim - mon.sim_at_start) >= obs_horizon_s)
        wall_end_s = time.monotonic()
        result['terminal_state'] = mon.state_name if reached or ok is False else 'ACTIVE'
        result['reason_code'] = mon.reason
        result['terminal_reached'] = reached
    finally:
        if mon is not None:
            mon.destroy_node()
        # 受限进程组回收（SIGINT 优雅 → wait → SIGKILL → wait），各步确认退出。
        # 仅回收**本 run 的进程组**（start_new_session），不匹配裸名 / 不杀其它会话 / 不用 rm -rf。
        result['proc_exit_confirmed'], result['proc_returncode'] = _reap_process_group(proc, pgid)
        # P0（T3）：结束探测——须在进程组确认退出之后（避免读到仍在写的日志）。
        if gui_log_snapshot is not None:
            gui_final_probe = gui_renderer_evidence.probe(gui_log_snapshot)

    # /：以唯一 run_id / 创建时间校验同一 run 关联（suffix 容忍，非固定路径猜测）
    pat = os.path.join(ROOT, 'experiments', 'mission-eval',
                       '*-%s-%d*/metrics/summary.json' % (scenario, seed))
    cands = [p for p in glob.glob(pat) if os.path.getmtime(p) >= wall_start_unix_s - 1.0]
    result['summary_present'] = False
    run_carriers = None
    if cands:
        pat = max(cands, key=os.path.getmtime)
        with open(pat) as f:
            sm = json.load(f)
        for k in ('run_id', 'episode_id', 'rtf', 'shield_infeasible_rate', 'reset_failure_rate',
                  'reset_retries', 'reset_failed', 'startup_reset', 'duration_s', 'odom_valid_ratio',
                  'cmd_vel_rate_hz', 'git_commit', 'command_attribution', 'resource_metrics'):
            result[k] = sm.get(k)
        result['summary_path'] = pat
        result['summary_present'] = True
        # ADR-0018 (a) 修订：感知层的两条命题随产物落盘（不合并成一句"感知通过"）。
        result['perception_evidence'] = build_perception_evidence(
            sm, run_dir=os.path.dirname(os.path.dirname(pat)))
        # 同一 run 关联校验：run_id 含 `-<scenario>-<seed>-` 且创建时间落在本 episode 窗口内
        result['same_run_verified'] = bool(
            result.get('run_id') and ('-%s-%d-' % (scenario, seed)) in result['run_id'])
        if result['same_run_verified']:
            manifest_path = os.path.join(os.path.dirname(os.path.dirname(pat)),
                                         'config', 'scene_manifest.json')
            try:
                with open(manifest_path) as f:
                    manifest = json.load(f)
                if (manifest['scene'], manifest['seed'], manifest['backend']) == (scene, seed, backend):
                    run_carriers = manifest['carriers']
            except (OSError, ValueError, KeyError, TypeError):
                pass
    else:
        result['summary_missing'] = pat
        result['same_run_verified'] = False

    # `/agc/task/state` 同 episode 关联——终态须在**本次 start 之后**观测（越窗终态=旧回合污染）。
    if result.get('terminal_reached'):
        result['state_run_verified'] = bool(
            mon.terminal_wall is not None and mon.terminal_wall >= t_start_wall)
    else:
        result['state_run_verified'] = True   # 未达终态：无越窗终态可判

    # 合并时间证据（起止事件 + RTF）与看门狗预算
    result.update(build_time_evidence(wall_start_s, wall_end_s, *mon.sim_span()))
    result['wall_watchdog_s'] = wall_watchdog_s
    # episode 结束判定唯一来源
    exp_t, exp_r = result['expected_terminal'], result['expected_reason']
    result.update(classify_episode_outcome(
        result['terminal_state'], result['reason_code'], exp_t, exp_r,
        result['wall_elapsed_s'], wall_watchdog_s, start_failure=result.get('start_failure')))
    # backend/launch 标注 + 明确验收命题
    # ⚠ 修正（2026-10-20 自查）：原实现硬写常量 `BACKEND`（= 'lightweight'）→ 经本函数跑的
    # **full 链** episode 其 `backend` 与验收命题被标成"轻量栈"（证据标注错误；不影响判定门，
    # 但会把 full 证据误标为非整链）。改用**调用参数** `backend`。
    result['backend'] = backend
    result['launch'] = LAUNCH
    result['gui'] = mode
    result['gui_render_backend'] = gui_render_backend
    # P0（T3）：GUI renderer 证据来自本 run 的 startup / final 两次有界探测；
    # headless 不适用（不读共享日志，也不以 render_backend 回填）。
    if mode == 'gui':
        combined = gui_renderer_evidence.combine(gui_startup_probe, gui_final_probe)
        result['gui_renderer'] = combined.get('renderer')
        result['gui_renderer_status'] = combined.get('status')
        result['gui_renderer_evidence'] = combined
    else:
        result['gui_renderer'] = None
        result['gui_renderer_status'] = 'not_applicable'
        result['gui_renderer_evidence'] = None
    result['target_motion'] = (registry[scene].get('axes') or {}).get('target_motion')
    # 逐轴覆盖账本（如实标注 not_carried / unsupported / covered）
    result['support_status'], registry_coverage = axis_coverage(scene, registry, carriers, backend)
    result['axis_coverage'] = run_carriers or registry_coverage
    result['proposition'] = build_proposition(backend, mode, scene, exp_t, exp_r)
    # 三层验收判定（完整性 + 命题 + 指标有效性全必过）
    result.update(classify_acceptance_layers(result))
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
        r = run_episode(*args, **kwargs)
        attempts.append({
            'attempt': k, 'log_tag': kwargs['log_tag'],
            'terminal_state': r.get('terminal_state'), 'reason_code': r.get('reason_code'),
            'classification': r.get('classification'), 'run_id': r.get('run_id'),
            'summary_path': r.get('summary_path'), 'wall_elapsed_s': r.get('wall_elapsed_s'),
        })
        if r.get('classification') != 'infra' or k == int(infra_retries):
            break
    r['infra_attempts'] = attempts
    r['infra_retries_used'] = len(attempts) - 1
    r['infra_retry_protocol'] = 'ADR-0027（infra 重试上限 %d）' % int(infra_retries)
    return r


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
    ap.add_argument('--mode', default='headless', choices=['headless', 'gui'])
    ap.add_argument('--gui-render-backend', default='auto',
                    choices=['auto', 'd3d12', 'software'],
                    help='ADR-0021：GUI 渲染后端；auto=WSL2+D3D12+X11 自动，否则系统默认')
    ap.add_argument('--timeout', type=float, default=150.0, help='单回合等待终态上限（秒）')
    ap.add_argument('--wall-watchdog-s', type=float, default=None,
                    help='episode 墙钟看门狗预算（秒）；缺省回落到 --timeout')
    ap.add_argument('--ready-timeout-s', type=float, default=60.0,
                    help='等待 /agc/task/start 服务就绪的上限（秒）')
    ap.add_argument('--campaign', default='mission-eval')
    ap.add_argument('--run-id', default=None)
    # 命令源单一选择——`rl`（RL 主控）默认 / `baseline`（Navfn + 自研 LQR 离线对照基线）。
    # 由 main.launch.py 透传至 ground_bringup；缺省 `rl` → 既有 证据行为不变。
    # 2026-11-04 清退：`--command-source` 只剩 rl / baseline（train / rl_high 随 结档删除）；
    ap.add_argument('--safety-enforce', choices=['on', 'off'], default='on',
                    help='地面安全层执行模式，off=记录判定并透传命令（仅 full 纯仿真）')
    ap.add_argument('--command-source', default='rl', choices=['rl', 'baseline'])
    # （P1 / T6）：backend 与观测来源覆盖（缺省不变：lightweight / backend 能力表值）。
    ap.add_argument('--backend', default='lightweight', choices=['lightweight', 'full'])
    # 视觉定位路径已于 2026-11-04 退役：感知路径与视觉后端两个 CLI 参数一并删除。
    ap.add_argument('--px4-sim-model', default='',
                    help='己方 PX4 gz 机型（缺省 gz_x500）')
    ap.add_argument('--target-source', default='', choices=['', 'air_fusion', 'gt_adapter'])
    ap.add_argument('--research-arm', default='', choices=['', 'coop', 'noncoop'],
                    help='P1 研究臂（要求 full）：coop=共享地面里程计；noncoop=独立跟随')
    # ADR-0022：终态后继续采到**固定观测时长**（自 start 起、仿真钟秒；0=旧行为，终态即拆）
    ap.add_argument('--obs-horizon-s', type=float, default=0.0)
    # 放宽（2026-10-20）：/agc/task/start 等待上限（s）——须 ≥ task_manager 的 air_hover_timeout_s
    # （PX4 慢热时 start 事务内含悬停等待；缺省 60 > 45）。
    ap.add_argument('--start-timeout-s', type=float, default=60.0)
    # ADR-0027 错峰实验旋钮（**仅显式给出时**透传给 launch，缺省行为逐字不变）。
    # 2026-11-03 实测：target 的 DDS participant 创建会冲掉己方正在发的 setpoint 流 →
    # 己方 `invalid setpoints` → PX4 failsafe 盲降 → `air_hover_timeout`。实测两者相差 0.14 s。
    # 默认 25/35（错峰 10 s）在"己方 9.3 s 就 ARM 完"的快速启动下**不够**，故开放此旋钮做 A/B。
    ap.add_argument('--own-px4-delay-s', type=float, default=None,
                    help='己方 PX4 启动延迟（秒）；缺省用 launch 默认 25.0')
    ap.add_argument('--target-px4-delay-s', type=float, default=None,
                    help='目标机 PX4 启动延迟（秒）；缺省用 launch 默认 35.0')
    args = ap.parse_args()
    if args.safety_enforce == 'off' and args.backend != 'full':
        ap.error('--safety-enforce off 需要 full 后端')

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
    seeds = [int(s) for s in args.seeds.split(',')]
    if len(set(scenes)) != len(scenes) or len(set(seeds)) != len(seeds):
        ap.error('同次运行中的场景和种子各自必须唯一')

    # Linux abstract sockets are scoped to the network namespace (ADR-0020).
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as guard:
        try:
            guard.bind('\0agc_episode_runner')
        except OSError as exc:
            if exc.errno != errno.EADDRINUSE:
                raise
            ap.error('当前网络命名空间已有 episode_runner，请串行运行')
        return run_campaign(args, scenes, seeds, registry, carriers)


def run_campaign(args, scenes, seeds, registry, carriers):
    wall_watchdog_s = args.wall_watchdog_s if args.wall_watchdog_s is not None else args.timeout
    run_id = args.run_id or ('%s-%s-%s-%04d' % (
        datetime.now().strftime('%Y%m%d'), args.campaign,
        datetime.now().strftime('%H%M%S'), random.randint(0, 9999)))
    out_dir = os.path.join(ROOT, 'experiments', args.campaign, run_id)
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
        demo_dds.apply(os.environ)
    except ValueError as exc:
        raise SystemExit('[episode_runner] DDS 传输策略非法：%s' % exc) from exc

    rclpy.init()
    episodes = []
    for scene in scenes:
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
                            research_arm=args.research_arm,
                            obs_horizon_s=args.obs_horizon_s,
                            start_timeout_s=args.start_timeout_s,
                            own_px4_delay_s=args.own_px4_delay_s,
                            target_px4_delay_s=args.target_px4_delay_s,
                            gui_render_backend=args.gui_render_backend,
                            px4_sim_model=args.px4_sim_model, world_map=args.world_map,
                            target_motion=args.target_motion,
                            planner=args.planner,
                            trajectory_tracker=args.trajectory_tracker,
                            air_follower=args.air_follower,
                            air_controller=args.air_controller,
                            safety_enforce=args.safety_enforce == 'on')
            print('  terminal=%s reason=%s expected_match=%s pass=%s integrity=%s outcome_class=%s shield=%s reset=%s'
                  % (r.get('terminal_state'), r.get('reason_code'), r.get('expected_match'),
                     r.get('pass'), r.get('layer_integrity'), r.get('outcome_class'),
                     _num_str(r.get('shield_infeasible_rate')),
                     _num_str(r.get('reset_failure_rate'))))
            episodes.append(r)
    rclpy.shutdown()

    # 指标汇总（均值仅基于有效样本；缺失 / not_applicable 如实标注）+ 三层验收汇总。
    metric_completeness = summarize_metrics(episodes)
    layer_summary = summarize_layers(episodes)
    rtfs = [e['rtf'] for e in episodes if e.get('rtf') is not None]
    report = {
        'run_id': run_id, 'campaign': args.campaign, 'mode': args.mode,
        # 后端 / launch 标注取实际 CLI 参数，不把 full 链冒充 lightweight。
        'backend': args.backend, 'launch': LAUNCH,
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
             'run_dir': os.path.join('experiments', 'mission-eval', str(e.get('run_id'))),
             'scene_manifest': 'config/scene_manifest.json',
             'params_applied': 'config/params_applied.yaml'}
            for e in episodes if e.get('run_id')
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
