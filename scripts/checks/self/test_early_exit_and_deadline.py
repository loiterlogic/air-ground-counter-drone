"""早退 / 硬截止口径回归（不启仿真、不发真实信号）。

守两类静默错误（mission-anomaly-survey-recheck 验收缺口 #1）：
1. launch 在观测期早退（无终态）曾被 classify_episode_outcome 一律归为
   `wall_watchdog_timeout` —— 把基础设施崩溃伪装成看门狗超时。
2. 外层 runtime_envelope 等待不带 timeout —— runner 卡死时外层无硬截止。
另守就绪 / start 阶段与观测共用同一墙钟预算（此前只有观测受预算约束）。

运行：source ROS 与工程后
  python3 -m pytest scripts/checks/self/test_early_exit_and_deadline.py -q
"""

import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'scripts' / part) for part in ('tools', 'demo')]

import common  # noqa: E402
import episode_runner as er  # noqa: E402
import runtime_envelope  # noqa: E402
import worker_isolation  # noqa: E402
from agc_rl.termination import classify_episode_outcome  # noqa: E402


# ---------------------------------------------------------------------------
# 分类器：早退 ≠ 看门狗
# ---------------------------------------------------------------------------

def test_classifier_separates_launch_early_exit_from_watchdog():
    early = classify_episode_outcome('ACTIVE', '', None, None, 12.0, 480.0,
                                     launch_exit_code=-11)
    assert early['outcome_class'] == 'launch_early_exit'
    assert early['classification'] == 'infra'
    assert early['counted_as_success'] is False
    assert early['expected_match'] is False
    assert early['is_task_terminal'] is False and early['is_truncation'] is True
    assert '-11' in early['reason']
    # 真看门狗（launch 仍在跑）保持原口径。
    wd = classify_episode_outcome('ACTIVE', '', None, None, 481.0, 480.0)
    assert wd['outcome_class'] == 'wall_watchdog_timeout'
    assert wd['budget_kind'] == 'episode_wall_watchdog'
    # 终态优先于早退码：任务已锁存终态时不得被 infra 覆盖。
    done = classify_episode_outcome('MISSION_FAILED', 'TIMEOUT', 'MISSION_FAILED', 'TIMEOUT',
                                    50.0, 480.0, launch_exit_code=0)
    assert done['outcome_class'] == 'mission_terminal'
    assert done['expected_match'] is True


# ---------------------------------------------------------------------------
# run_episode：观测期早退的端到端标注 + 全阶段统一墙钟预算
# ---------------------------------------------------------------------------

class FakeClock:
    """每次 monotonic() 前进 step 秒的假时钟（run_episode 内所有等待共享）。"""

    def __init__(self, step=1.0):
        self.t = 0.0
        self.step = step

    def monotonic(self):
        self.t += self.step
        return self.t

    def time(self):
        return 1700000000.0 + self.t


def _fake_monitor(*, launch_poll, terminal=False):
    ready = lambda: True
    return SimpleNamespace(
        cli=SimpleNamespace(service_is_ready=ready), gt_fresh=ready, cmd_fresh=ready,
        odom_valid_ok=ready, map_valid_ok=ready, air_fresh=ready,
        ground_command_publishers=lambda: ['/ground_safety_filter'],
        start=lambda **kw: (True, 'started'),
        wait_terminal=lambda budget, proc: terminal,
        terminal_wall=None, state_name='ACTIVE', reason='',
        sim_at_start=0.0, sim=None, sim_span=lambda: (None, None),
        destroy_node=lambda: None, startup_observer=None,
    )


def _run_fake_episode(monkeypatch, tmp_path, *, launch_poll, clock, watchdog=900.0,
                      ready_timeout=180.0, start_timeout=90.0, monitor=None):
    mon = monitor if monitor is not None else _fake_monitor(launch_poll=launch_poll)
    monkeypatch.setattr(er, 'ROOT', str(tmp_path))
    monkeypatch.setattr(er, 'Monitor', lambda: mon)
    monkeypatch.setattr(er, 'sweep_stale_processes', lambda *a, **k: [])
    monkeypatch.setattr(er.lifecycle, 'inherited_scope', lambda _env: None)
    monkeypatch.setattr(er.lifecycle, 'probe_systemd_user_scope', lambda _: (False, 'mock bus'))
    monkeypatch.setattr(er.lifecycle, 'reap_process_group',
                        lambda pgid, **kw: dict(confirmed=True, returncode=0))
    monkeypatch.setattr(er, 'time', clock)
    monkeypatch.setattr(er.rclpy, 'spin_once', lambda *a, **k: None)
    monkeypatch.setattr(er, 'spawn_simulation',
                        lambda args, **kw: (SimpleNamespace(pid=123, poll=launch_poll), 123))
    out = tmp_path / 'report'
    return er.run_episode('custom', 0, {'custom': {}}, 'headless', watchdog, str(out), {},
                          ready_timeout, start_timeout_s=start_timeout)


def test_observation_early_exit_is_infra_not_watchdog(monkeypatch, tmp_path):
    # launch 在观测期返回 -11（SIGSEGV），从未达终态：就绪/start 阶段必须仍被视为活着。
    state = {'exit': None}
    mon = _fake_monitor(launch_poll=lambda: state['exit'])

    def wait_terminal(_budget, _proc):
        state['exit'] = -11
        return False

    mon.wait_terminal = wait_terminal
    result = _run_fake_episode(monkeypatch, tmp_path, launch_poll=lambda: state['exit'],
                               clock=FakeClock(), monitor=mon)
    assert result['terminal_reached'] is False
    assert result['outcome_class'] == 'launch_early_exit'
    assert result['classification'] == 'infra'
    assert result['counted_as_success'] is False
    assert '-11' in result['reason']


def test_readiness_and_start_share_the_wall_budget(monkeypatch, tmp_path):
    # 就绪永不满足 + 极小墙钟预算：必须在预算内停下并如实标注，而不是等满 ready_timeout。
    never = lambda: False
    mon = _fake_monitor(launch_poll=lambda: None)
    mon.cli = SimpleNamespace(service_is_ready=never)
    mon.gt_fresh = mon.cmd_fresh = mon.odom_valid_ok = mon.map_valid_ok = never
    clock = FakeClock(step=1.0)
    result = _run_fake_episode(monkeypatch, tmp_path, launch_poll=lambda: None,
                               clock=clock, watchdog=5.0, ready_timeout=10000.0,
                               monitor=mon)
    assert result['ready'] is False
    assert result['started'] is False
    assert result['classification'] == 'infra'
    assert result['outcome_class'] != 'wall_watchdog_timeout' or result['wall_elapsed_s'] <= 5.0
    # 就绪等待被同一预算截断：总墙钟远小于 ready_timeout。
    assert clock.t < 100.0
    assert 'watchdog' in result['start_failure'] or 'budget' in result['start_failure']


def test_start_service_wait_is_capped_by_remaining_budget(monkeypatch, tmp_path):
    seen = {}

    def start(**kw):
        seen.update(kw)
        return True, 'started'

    mon = _fake_monitor(launch_poll=lambda: None)
    mon.start = start
    clock = FakeClock(step=1.0)
    _run_fake_episode(monkeypatch, tmp_path, launch_poll=lambda: None, clock=clock,
                      watchdog=30.0, ready_timeout=5.0, start_timeout=90.0, monitor=mon)
    # start 的服务等待不得超过剩余墙钟预算（90 s 的 start_timeout 不能突破 30 s 总预算）。
    assert seen['timeout'] <= 30.0


@pytest.mark.parametrize('discovery_s, rpc_budget', [(3.0, 2.0), (5.0, None)])
def test_start_discovery_and_response_share_one_deadline(monkeypatch, discovery_s, rpc_budget):
    now = [0.0]
    monkeypatch.setattr(er, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    sent, waited = [], []

    future = SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(
        success=True, message='started'))
    mon = SimpleNamespace(cli=SimpleNamespace(service_is_ready=lambda: now[0] >= discovery_s,
                         call_async=lambda req: sent.append(req) or future),
                         startup_observer=None, sim=1.5)

    def spin(*a, timeout_sec):
        assert 0.0 < timeout_sec <= 5.0 - now[0]
        now[0] += timeout_sec

    monkeypatch.setattr(er.rclpy, 'spin_once', spin)
    monkeypatch.setattr(er.rclpy, 'spin_until_future_complete',
                        lambda *a, timeout_sec: waited.append(timeout_sec))
    ok, _ = er.Monitor.start(mon, timeout=5.0)
    assert ok is (rpc_budget is not None)
    assert len(sent) == int(ok)
    assert waited == pytest.approx([] if rpc_budget is None else [rpc_budget])


def test_exhausted_budget_never_sends_start(monkeypatch, tmp_path):
    mon = _fake_monitor(launch_poll=lambda: None)
    mon.start = lambda **kw: pytest.fail('start sent with no remaining budget')
    result = _run_fake_episode(monkeypatch, tmp_path, launch_poll=lambda: None,
                               clock=FakeClock(), watchdog=1.0, monitor=mon)
    assert not result['started'] and result['classification'] == 'infra'


def test_teardown_signal_does_not_overwrite_readiness_failure(monkeypatch, tmp_path):
    mon = _fake_monitor(launch_poll=lambda: None)
    monkeypatch.setattr(er, 'wait_ready', lambda *a, **kw: False)
    crash = {'name': 'lifecycle_manager', 'exit_code': -6, 'during_shutdown': True}
    monkeypatch.setattr(er, 'launch_log_evidence_at',
                        lambda _: {'nonzero_child_exits': [crash], 'unexpected_child_exits': [crash]})
    result = _run_fake_episode(monkeypatch, tmp_path, launch_poll=lambda: None,
                               clock=FakeClock(), monitor=mon)
    assert result['outcome_class'] == 'start_failed'
    assert result['start_failure'] == 'readiness timeout'
    assert result['unexpected_child_crashes'] == [crash]


# ---------------------------------------------------------------------------
# 外层封装：硬截止 + 按登记 identity 回收（同 scope 无关进程对照见 test_systemd_scope）
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('raw', ['nan', 'inf', '0', '-1'])
def test_hard_timeout_requires_finite_positive_seconds(raw):
    with pytest.raises(ValueError, match='finite positive'):
        runtime_envelope._hard_timeout_s({'AGC_ENVELOPE_HARD_TIMEOUT_S': raw})


@pytest.mark.parametrize('inherited, resource_scope', [(None, True), ({'scope_unit': 'foreign'}, True),
                                                        (None, False)])
def test_explicit_hard_timeout_refuses_unowned_fallback(monkeypatch, inherited, resource_scope):
    monkeypatch.setattr(common, 'inherited_scope', lambda env: inherited)
    monkeypatch.setattr(common, 'prepare_scope',
                        lambda cmd, env, **kw: (cmd, env, None, 'pgid', 'mock bus'))
    monkeypatch.setattr(runtime_envelope.os, 'execvpe', lambda *a: pytest.fail('unguarded exec'))
    with pytest.raises(RuntimeError, match='requires a new owned user scope'):
        runtime_envelope.run_envelope(['runner'], {'AGC_ENVELOPE_HARD_TIMEOUT_S': '2'},
                                      resource_scope=resource_scope)


def test_hard_timeout_wraps_runner_without_namespace_reexec(monkeypatch):
    env = {'AGC_ENVELOPE_HARD_TIMEOUT_S': '2'}
    monkeypatch.setattr(runtime_envelope.os, 'environ', env)
    monkeypatch.setattr(runtime_envelope, 'build_command', lambda cmd, env, **kw: (cmd, env))
    seen = []
    monkeypatch.setattr(runtime_envelope, 'run_envelope', lambda cmd, env, **kw: seen.append(cmd))
    runtime_envelope.enter(['runner'], isolate=False)
    assert seen == [['runner']]

def test_run_scope_command_hard_timeout_reaps_registered_identity(monkeypatch):
    identity = {'scope_unit': 'agc-wsingle-envelope-deadbeef.scope',
                'scope_owner': 'AGC run ownership deadbeef'}
    reaped = {}

    class Proc:
        pid = 4242

        def wait(self, timeout=None):
            if timeout is not None:
                raise subprocess.TimeoutExpired(['runner'], timeout)
            return 0

        def poll(self):
            return None

    proc = Proc()
    monkeypatch.setattr(worker_isolation.subprocess, 'Popen', lambda *a, **k: proc)

    def fake_reap(target, **kwargs):
        reaped.update(target=target, kwargs=kwargs)
        return {'confirmed': True, 'returncode': None}

    monkeypatch.setattr(common, 'reap_scope', fake_reap)
    evidence = {}
    rc = worker_isolation.run_scope_command(['runner'], {}, identity,
                                            timeout=0.01, evidence=evidence)
    assert rc == 124  # 硬截止专用退出码，不与被包裹命令的退出码混淆
    assert reaped['target'] == identity          # 只按登记的 identity 回收
    assert reaped['kwargs']['proc'] is proc
    assert evidence['confirmed'] is True
    assert evidence.get('hard_timeout') is True


def test_envelope_passes_independent_hard_deadline(monkeypatch):
    seen = {}
    identity = {'scope_unit': 'agc-wsingle-envelope-x.scope', 'scope_owner': 'AGC run ownership x'}
    monkeypatch.setattr(runtime_envelope.os, 'environ', {})
    monkeypatch.setattr(common, 'inherited_scope', lambda env: None)
    monkeypatch.setattr(common, 'prepare_scope',
                        lambda cmd, env, **kw: (['systemd-run', *cmd], env, identity, 'scope', 'ok'))

    def fake_run(command, env, scope, **kw):
        seen.update(command=command, env=env, scope=scope, kw=kw)
        return 0

    monkeypatch.setattr(worker_isolation, 'run_scope_command', fake_run)
    with pytest.raises(SystemExit) as exc:
        runtime_envelope.run_envelope(['runner'], {'AGC_ENVELOPE_HARD_TIMEOUT_S': '600'})
    assert exc.value.code == 0
    assert seen['scope'] == identity
    assert 'AGC_ENVELOPE_HARD_TIMEOUT_S' not in seen['env']
    assert seen['kw'].get('timeout') == 600.0
    assert isinstance(seen['kw'].get('evidence'), dict)


def test_envelope_without_budget_keeps_legacy_wait(monkeypatch):
    seen = {}
    identity = {'scope_unit': 'agc-wsingle-envelope-y.scope', 'scope_owner': 'AGC run ownership y'}
    monkeypatch.setattr(common, 'inherited_scope', lambda env: None)
    monkeypatch.setattr(common, 'prepare_scope',
                        lambda cmd, env, **kw: (['systemd-run', *cmd], env, identity, 'scope', 'ok'))
    monkeypatch.setattr(worker_isolation, 'run_scope_command',
                        lambda command, env, scope, **kw: seen.update(kw=kw) or 0)
    with pytest.raises(SystemExit):
        runtime_envelope.run_envelope(['runner'], {})
    assert seen['kw'].get('timeout') is None

def test_hard_timeout_never_signals_same_name_foreign_scope(monkeypatch):
    """同 unit 名但 Description 不是本次 owner：硬截止回收必须拒绝，不得 stop/kill。"""
    token = 'cafe' * 8
    identity = {'scope_unit': f'agc-wsingle-envelope-{token}.scope',
                'scope_owner': f'AGC run ownership {token}'}
    calls = []

    class Proc:
        pid = 777

        def wait(self, timeout=None):
            raise subprocess.TimeoutExpired(['runner'], timeout or 0)

        def poll(self):
            return None

    monkeypatch.setattr(worker_isolation.subprocess, 'Popen', lambda *a, **k: Proc())

    def systemd(command, **kwargs):
        calls.append(command[2])
        return subprocess.CompletedProcess(
            command, 0, 'LoadState=loaded\nActiveState=active\n'
                        'Description=AGC run ownership foreign\nControlGroup=/x.scope\n', '')

    monkeypatch.setattr(common, '_user_systemd', systemd)
    evidence = {}
    rc = worker_isolation.run_scope_command(['runner'], {}, identity, timeout=0.01,
                                            evidence=evidence)
    assert rc == 3                       # 回收未确认 → 不得报成功
    assert calls == ['show']             # 只有查询，没有 stop / kill
    assert evidence['confirmed'] is False and 'collision' in evidence['error']
