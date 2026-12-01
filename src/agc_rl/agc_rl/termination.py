"""episode 结束判定**单一来源**。
本模块是 的 episode 终止 / 预算语义**配置文件**：**训练 adapter 与评估 adapter。 见 ADR-0018、ADR-0016。
"""

from agc_msgs.msg import AgcTaskState

# 任务终态集合（`/agc/task/state` 观测；task_manager 锁存，ADR-0014）。
TERMINALS = {
    AgcTaskState.TRACKING_SUCCESS, AgcTaskState.CAPTURE_CONFIRMED,
    AgcTaskState.MISSION_FAILED, AgcTaskState.ABORTED, AgcTaskState.INFRA_FAILURE,
}
TERMINAL_NAMES = {
    AgcTaskState.TRACKING_SUCCESS: 'TRACKING_SUCCESS',
    AgcTaskState.CAPTURE_CONFIRMED: 'CAPTURE_CONFIRMED',
    AgcTaskState.MISSION_FAILED: 'MISSION_FAILED',
    AgcTaskState.ABORTED: 'ABORTED',
    AgcTaskState.INFRA_FAILURE: 'INFRA_FAILURE',
}

SUCCESS_TERMINALS = {'TRACKING_SUCCESS', 'CAPTURE_CONFIRMED'}


# 三类时间预算口径标签（互不冒充）。clock 标注时钟来源；owner 标注归属节点 / 进程。
# 复用 ADR-0016，不新增第三套口径。
TIME_BUDGETS = {
    'mission_sim_budget': {
        'clock': 'ros_sim', 'owner': 'task_manager', 'param': 't_max_s',
        'note': '任务超时（仿真时钟 now-start_time）；由 task_manager 拥有，非 runner 墙钟',
    },
    'episode_wall_watchdog': {
        'clock': 'wall_monotonic', 'owner': 'episode_runner', 'param': 'wall_watchdog_s',
        'note': '外部看门狗：runner 墙钟等待 episode 结束的上限；超时判 infra、不算成功',
    },
    'process_wall_duration': {
        'clock': 'wall_steady', 'owner': 'run_logger', 'param': 'duration_s',
        'note': '进程时长（墙钟，含预热 / 关闭）；非 episode 预算',
    },
}


def episode_outcome_match(terminal_state, reason_code, expected_terminal, expected_reason):
    return (terminal_state == expected_terminal) and (not expected_reason or reason_code == expected_reason)


def classify_episode_outcome(terminal_state, reason_code, expected_terminal, expected_reason,
                             wall_elapsed_s, wall_watchdog_s, *, start_failure=None,
                             launch_exit_code=None):
    """episode 结束判定的**唯一来源**（eval adapter；train adapter 必须复用同一语义）。

 区分三类口径：mission_sim_budget（仿真时钟终态）/ episode_wall_watchdog（墙钟超时，
 判 infra、**不算成功**）/ 进程时长（logger，仅记录、不参与判定）。

 `launch_exit_code` 非 None 表示 launch 在**任务终态之前**已退出（早退）：此时不得归为
 `wall_watchdog_timeout`——那是"launch 仍在跑、只是等满了预算"，两者混在一起会把子进程
 崩溃伪装成看门狗超时（见 mission-anomaly-survey-recheck 验收缺口 #1）。

 返回字段含 `is_task_terminal`（真 = MDP terminated）与 `is_truncation`（真 = 外部截断，
 非任务终态）——供 Gymnasium 适配层直接映射 `terminated / truncated`。
    """
    match = episode_outcome_match(terminal_state, reason_code, expected_terminal, expected_reason)
    if terminal_state == 'INFRA_FAILURE':
        return {'outcome_class': 'infra_failure', 'classification': 'infra', 'budget_kind': None,
                'counted_as_success': False, 'expected_match': bool(match),
                'is_task_terminal': True, 'is_truncation': False,
                'reason': reason_code or 'infra_failure'}
    if start_failure is not None:
        return {'outcome_class': 'start_failed', 'classification': 'infra', 'budget_kind': None,
                'counted_as_success': False, 'expected_match': False,
                'is_task_terminal': False, 'is_truncation': True, 'reason': start_failure}
    if terminal_state in SUCCESS_TERMINALS:
        return {'outcome_class': 'mission_terminal', 'classification': 'mission',
                'budget_kind': 'mission_sim_budget', 'counted_as_success': bool(match),
                'expected_match': bool(match), 'is_task_terminal': True, 'is_truncation': False,
                'reason': reason_code}
    if terminal_state in ('MISSION_FAILED', 'ABORTED'):
        # 任务终态（**含超时失败**，契约）→ MDP terminated，不 bootstrap。
        return {'outcome_class': 'mission_terminal', 'classification': 'mission',
                'budget_kind': 'mission_sim_budget', 'counted_as_success': False,
                'expected_match': bool(match), 'is_task_terminal': True, 'is_truncation': False,
                'reason': reason_code}
    if launch_exit_code is not None:
        # launch 在任务终态前退出：infra，且与"看门狗等满预算"分开记账。
        return {'outcome_class': 'launch_early_exit', 'classification': 'infra',
                'budget_kind': None, 'counted_as_success': False, 'expected_match': False,
                'is_task_terminal': False, 'is_truncation': True,
                'reason': f'launch exited before mission terminal (code={launch_exit_code})'}
    # 未达终态：等待被墙钟看门狗停止（EPISODE_WALL_WATCHDOG 超时）→ 外部截断。
    return {'outcome_class': 'wall_watchdog_timeout', 'classification': 'infra',
            'budget_kind': 'episode_wall_watchdog', 'counted_as_success': False,
            'expected_match': False, 'is_task_terminal': False, 'is_truncation': True,
            'reason': 'episode_wall_watchdog exhausted'}


def classify_acceptance_layers(result):
    """三层验收判定——**三层全必过**方可 `pass`；`expected_match` 仅属命题层。

 ① 启动 / 运行完整性：`started` + 子进程退出确认 + `summary` 存在 + 同 run 关联。
 ② 终态命题：`expected_terminal` / `expected_reason`。
 ③ 指标有效性： 两指标为**有效数值**，**不**以 0 冒充。
    """
    integrity = bool(
        result.get('started')
        and result.get('proc_exit_confirmed')
        and result.get('summary_present')
        and result.get('same_run_verified')
        and result.get('state_run_verified'))
    proposition = bool(result.get('expected_match'))
    rates = (result.get('shield_infeasible_rate'), result.get('reset_failure_rate'))
    metrics_ok = all(
        isinstance(rate, (int, float)) and not isinstance(rate, bool)
        and 0.0 <= rate <= 1.0
        for rate in rates)
    return {
        'layer_integrity': integrity,
        'layer_proposition': proposition,
        'layer_metrics': metrics_ok,
        'pass': bool(integrity and proposition and metrics_ok),
    }


def summarize_metrics(episodes):
    """指标汇总——**不**剔除缺 summary 的回合；如实报缺失计数 / 比例；空集合 → not_applicable。

 均值**仅基于有效样本**；缺失 / `not_applicable` 回合**不**以 0 冒充有效。
    """
    def _one(key):
        vals, missing = [], 0
        for e in episodes:
            v = e.get(key)
            if isinstance(v, (int, float)):
                vals.append(float(v))
            else:
                missing += 1
        return {
            'value': (sum(vals) / len(vals)) if vals else 'not_applicable',
            'valid_count': len(vals),
            'missing_count': missing,
            'missing_ratio': (missing / len(episodes)) if episodes else 0.0,
        }
    return {
        'shield_infeasible_rate': _one('shield_infeasible_rate'),
        'reset_failure_rate': _one('reset_failure_rate'),
    }


def compute_rtf(sim_start_s, sim_end_s, wall_start_s, wall_end_s):
    """RTF = 仿真时间增量 / 墙钟增量；仿真时钟缺席或墙钟增量 <= 0 → None。"""
    if sim_start_s is None or sim_end_s is None:
        return None
    wall = wall_end_s - wall_start_s
    if wall <= 0.0:
        return None
    return (sim_end_s - sim_start_s) / wall


def build_time_evidence(wall_start_s, wall_end_s, sim_start_s, sim_end_s):
    """同一 run 的起止事件 + RTF 证据（不同 RTF 的成功率 / 耗时可比）。"""
    sim_elapsed = None if (sim_start_s is None or sim_end_s is None) else (sim_end_s - sim_start_s)
    return {
        'wall_start_s': wall_start_s, 'wall_end_s': wall_end_s,
        'wall_elapsed_s': wall_end_s - wall_start_s,
        'sim_start_s': sim_start_s, 'sim_end_s': sim_end_s, 'sim_elapsed_s': sim_elapsed,
        'rtf': compute_rtf(sim_start_s, sim_end_s, wall_start_s, wall_end_s),
    }
