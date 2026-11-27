"""证据标注与判定口径的回归测试（不启仿真）。

守护今天修掉的三类**静默错误**：

1. **backend 标注**：`run_episode` 曾把 `result['backend']` / 验收命题硬写成常量
 `lightweight` → `backend:=full` 的 episode 被误标为"轻量栈"。
2. **轴账本**：`axis_coverage` 曾按模块常量判 backend → full 链的空中依赖轴被误标 `not_carried`。
另有 infra 重试协议的行为约束：`mission` 结果**一律不重试**（不得以重试掩盖任务结果）。
DV 缺值口径（失败/缺值记 0 并计入分母）的现行实现与判据见 ADR-0022。

运行（需先 source ROS 与工程）：
 source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 -m pytest scripts/checks/self/test_episode_runner_labels.py -q
"""

import importlib.util
import os
import socket
import sys
from types import SimpleNamespace

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'tools'))

import episode_runner as er  # noqa: E402


def test_second_runner_is_rejected_before_campaign(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['episode_runner.py', '--scenes', 'custom'])
    launched = []
    monkeypatch.setattr(er, 'run_campaign', lambda *args: launched.append(args) or 0)

    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as active:
        active.bind('\0agc_episode_runner')
        with pytest.raises(SystemExit) as exc:
            er.main()
        assert exc.value.code == 2
        assert '请串行运行' in capsys.readouterr().err
        assert not launched

    assert er.main() == 0
    assert len(launched) == 1


def test_campaign_refuses_to_reuse_an_existing_run_directory(monkeypatch, tmp_path):
    monkeypatch.setattr(er, 'ROOT', str(tmp_path))
    args = SimpleNamespace(wall_watchdog_s=None, timeout=150, campaign='p1', run_id='run-1')
    report = tmp_path / 'experiments' / 'p1' / 'run-1' / 'metrics' / 'report.json'
    report.parent.mkdir(parents=True)
    report.write_text('{"original": true}')

    with pytest.raises(SystemExit, match='证据目录已存在'):
        er.run_campaign(args, [], [], {}, {})

    assert report.read_text() == '{"original": true}'
    assert not (report.parent.parent / 'log').exists()


@pytest.mark.parametrize('options', [
    ['--scenes', 'custom,custom'],
    ['--scenes', 'custom', '--seeds', '216,216'],
])
def test_runner_rejects_duplicate_episode_keys(monkeypatch, capsys, options):
    monkeypatch.setattr(sys, 'argv', ['episode_runner.py', *options])

    with pytest.raises(SystemExit) as exc:
        er.main()

    assert exc.value.code == 2
    assert '场景和种子各自必须唯一' in capsys.readouterr().err


@pytest.mark.parametrize(('start_reply', 'launch_exit'), [
    (False, None), (None, None), (True, None), (False, 0), (False, 1),
])
def test_runner_waits_only_when_a_start_may_have_succeeded(
        monkeypatch, tmp_path, start_reply, launch_exit):
    waited = []
    reaped = []
    launches = []
    stopped = []
    start_calls = []
    message = 'phase_reset_indeterminate' if start_reply is False else 'start response'
    ready = lambda: True
    monitor = SimpleNamespace(
        cli=SimpleNamespace(service_is_ready=ready), gt_fresh=ready, cmd_fresh=ready,
        odom_valid_ok=ready, map_valid_ok=ready,
        start=lambda **kwargs: start_calls.append(kwargs) or (start_reply, message),
        wait_terminal=lambda budget: waited.append(budget) or False, terminal_wall=None,
        state_name='IDLE', reason='', sim_at_start=0.0, sim=60.0,
        sim_span=lambda: (0.0, 60.0), destroy_node=lambda: stopped.append('monitor'),
    )
    monkeypatch.setattr(er, 'ROOT', str(tmp_path))
    monkeypatch.setattr(er, 'Monitor', lambda: monitor)
    monkeypatch.setattr(er, 'sweep_stale_processes', lambda *_args, **_kwargs: [])
    monkeypatch.setattr(er, 'time', SimpleNamespace(monotonic=iter(range(100)).__next__, time=lambda: 0))
    monkeypatch.setattr(er.rclpy, 'spin_once', lambda *_args, **_kwargs: None)
    monkeypatch.setattr(er.subprocess, 'Popen',
                        lambda args, **_: launches.append(args) or
                        SimpleNamespace(pid=123, poll=lambda: launch_exit))
    monkeypatch.setattr(er.os, 'getpgid', lambda pid: pid)
    monkeypatch.setattr(er, '_reap_process_group',
                        lambda _proc, pgid: (not reaped.append(pgid), 0))

    result = er.run_episode('custom', 216, {'custom': {}}, 'headless', 900, str(tmp_path),
                            {}, ready_timeout_s=180, obs_horizon_s=60)

    assert f'agc_root:={tmp_path}' in launches[0]
    assert stopped == ['monitor']
    assert reaped == [123]
    assert result['ready'] is (launch_exit is None)
    assert bool(start_calls) is (launch_exit is None)
    if start_reply is False:
        assert not waited
        assert 'obs_horizon_reached' not in result
        assert result['terminal_state'] == 'IDLE'
        assert result['outcome_class'] == 'start_failed'
        assert result['classification'] == 'infra'
        assert result['reason'] == (message if launch_exit is None else
                                    f'launch exited before start (returncode={launch_exit})')
    else:
        assert len(waited) == 1
        assert result['obs_horizon_reached']
        assert result['outcome_class'] == 'wall_watchdog_timeout'


@pytest.mark.parametrize('invalid_rate', [None, True, float('nan'), float('inf'), -0.1, 1.1])
def test_acceptance_requires_valid_rate(invalid_rate):
    from agc_rl.termination import classify_acceptance_layers

    result = dict(started=True, proc_exit_confirmed=True, summary_present=True,
                  same_run_verified=True, state_run_verified=True, expected_match=True,
                  shield_infeasible_rate=0.0, reset_failure_rate=0.5)
    assert classify_acceptance_layers(result)['pass']
    result['reset_failure_rate'] = invalid_rate
    assert not classify_acceptance_layers(result)['pass']


# ---------------- 1. backend / 命题标注 ----------------

def test_proposition_labels_full_chain():
    p = er.build_proposition('full', 'headless', 'timeout_check',
                             'MISSION_FAILED', 'TIMEOUT')
    assert '整链' in p and '轻量栈' not in p


def test_proposition_labels_lightweight():
    p = er.build_proposition('lightweight', 'headless', 'custom',
                             'TRACKING_SUCCESS', 'tracking_milestone')
    assert '轻量栈' in p and '非整链' in p


def test_campaign_metadata_uses_actual_backend():
    full = er.build_coverage('headless', [{'backend': 'full', 'started': True}], 'full')
    assert full['backend']['value'] == 'full'
    assert '双 PX4' in full['backend']['evidence']
    assert full['own_takeover']['value'] == 'covered'
    assert 'backend=full' in er.full_chain_note('full')
    assert 'headless 结果**不代表** GUI 验收（契约 #hc-3）' in er.full_chain_note('full')

    light = er.build_coverage('headless', [{'backend': 'lightweight', 'started': True}], 'lightweight')
    assert light['backend']['value'] == 'lightweight'
    assert light['own_takeover']['value'] == 'not_applicable'
    assert 'backend=lightweight' in er.full_chain_note('lightweight')


def test_skipped_result_preserves_requested_backend():
    reg = {'s': {'support_status': 'unsupported:test', 'axes': {}, 'params': {}}}
    assert er.skipped_result('s', 0, reg, {}, 'full')['backend'] == 'full'
    assert er.skipped_result('s', 0, reg, {})['backend'] == 'lightweight'


def test_mixed_backend_coverage_is_rejected():
    try:
        er.build_coverage('headless', [{'backend': 'full'}, {'backend': 'lightweight'}])
    except ValueError as exc:
        assert '混合 backend' in str(exc)
    else:
        raise AssertionError('混合 backend 不得合并成单一覆盖标注')


# ---------------- 2. 轴账本按实际 backend ----------------

def test_axis_coverage_air_axes_covered_on_full():
    reg, car = er._registry(), er._carriers()
    scene = 'custom'
    _, full = er.axis_coverage(scene, reg, car, 'full')
    _, lite = er.axis_coverage(scene, reg, car, 'lightweight')
    # 整链：无 not_carried（空中链路在位）
    assert all(v['status'] != 'not_carried' for v in full.values())
    # 轻量栈：至少有一个空中依赖轴被如实标为 not_carried
    assert any(v['status'] == 'not_carried' for v in lite.values())


# ---------------- 3. 重试协议 ----------------

def _fake_sequence(monkeypatch, seq, seen):
    def fake(*_args, **kwargs):
        seen.append(kwargs.get('log_tag'))
        return dict(seq[len(seen) - 1])
    monkeypatch.setattr(er, 'run_episode', fake)


def test_infra_retry_stops_on_mission_result(monkeypatch):
    seen = []
    _fake_sequence(monkeypatch, [
        {'classification': 'infra', 'terminal_state': 'INFRA_FAILURE', 'reason_code': 'air_hover_timeout'},
        {'classification': 'mission', 'terminal_state': 'TRACKING_SUCCESS', 'reason_code': 'tracking_milestone'},
    ], seen)
    out = er.run_episode_with_infra_retry('s08', 0, {}, {}, 10, '/tmp', {}, 1,
                                          log_tag='p1_coop', infra_retries=3)
    assert seen == ['p1_coop', 'p1_coop.r1']          # 首次 + 1 次重试后停止
    assert out['infra_retries_used'] == 1
    assert out['terminal_state'] == 'TRACKING_SUCCESS'


def test_mission_failure_is_never_retried(monkeypatch):
    """契约硬约束（超时算失败）：超时属**任务终态**，不得重试掩盖。"""
    seen = []
    _fake_sequence(monkeypatch, [
        {'classification': 'mission', 'terminal_state': 'MISSION_FAILED', 'reason_code': 'TIMEOUT'},
    ], seen)
    out = er.run_episode_with_infra_retry('s08', 0, {}, {}, 10, '/tmp', {}, 1,
                                          log_tag='p1_coop', infra_retries=3)
    assert seen == ['p1_coop']
    assert out['infra_retries_used'] == 0


def test_infra_retry_is_bounded(monkeypatch):
    seen = []

    def always_infra(*_args, **kwargs):
        seen.append(kwargs.get('log_tag'))
        return {'classification': 'infra', 'terminal_state': 'INFRA_FAILURE', 'reason_code': 'x'}

    monkeypatch.setattr(er, 'run_episode', always_infra)
    out = er.run_episode_with_infra_retry('s08', 0, {}, {}, 10, '/tmp', {}, 1,
                                          log_tag='p1_coop', infra_retries=2)
    assert len(seen) == 3                              # K+1 次后停止
    assert out['infra_retries_used'] == 2
