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
import json
import os
import socket
import sys
from types import SimpleNamespace

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'tools'))

import episode_runner as er  # noqa: E402


def test_mission_opportunity_campaign_keeps_missing_attempts():
    def episode(status, point, lower, upper):
        return {'classification': 'mission', 'same_run_verified': True, 'state_run_verified': True,
                'episode_id': 1, 'mission_opportunity_v1': {
                    'definition_version': 'mission_opportunity_v1', 'episode_id': 1,
                    'status': status, 'mission_opportunity_fraction': point,
                    'lower_bound': lower, 'upper_bound': upper}}

    scored = episode('computed', 0.25, 0.25, 0.25)
    bounded = episode('bounded', None, 0.5, 0.75)
    unassociated = {**scored, 'episode_id': 2}
    out = er.summarize_mission_opportunity([scored, bounded, unassociated, {}])
    assert out == {'n_episodes': 4, 'computed': 1, 'bounded': 1, 'not_computable': 2,
                   'mission_opportunity_fraction': None, 'lower_bound': 0.1875, 'upper_bound': 0.75}
    assert er.summarize_mission_opportunity([scored])['mission_opportunity_fraction'] == 0.25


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


@pytest.mark.parametrize('options, reason', [
    (['--reuse-launch', '0'], 'at least 1'),
    (['--reuse-launch', '2'], 'no verified isolation'),
    (['--reuse-launch', '2', '--seeds', '1,2'], 'cannot change startup seeds'),
    (['--episode-run-id', '../other'], 'single path component'),
    (['--episode-run-id', 'tag', '--seeds', '1,2'], 'requires exactly one episode'),
    (['--timeout', 'nan'], '--timeout must be finite positive'),
    (['--wall-watchdog-s', 'inf'], '--wall-watchdog-s must be finite positive'),
    (['--ready-timeout-s', '-1'], '--ready-timeout-s must be finite positive'),
    (['--start-timeout-s', '0'], '--start-timeout-s must be finite positive'),
])
def test_reuse_and_exact_id_reject_before_runtime(tmp_path, monkeypatch, capsys, options, reason):
    monkeypatch.setattr(er, 'ROOT', str(tmp_path))
    monkeypatch.setattr(er, '_registry', lambda: {'custom': {}})
    monkeypatch.setattr(er, '_carriers', lambda: {})
    monkeypatch.setattr(sys, 'argv', ['episode_runner.py', '--scenes', 'custom', *options])
    monkeypatch.setattr(er.runtime_envelope, 'enter', lambda *a, **kw: pytest.fail('started runtime'))
    with pytest.raises(SystemExit, match='2'):
        er.main()
    assert reason in capsys.readouterr().err
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize(('start_reply', 'launch_exit', 'publishers'), [
    (False, None, ['/ground_safety_filter']),
    (None, None, ['/ground_safety_filter']),
    (True, None, ['/ground_safety_filter']),
    (False, 0, None),
    (False, 1, None),
    (False, None, []),
    (False, None, ['/controller']),
    (False, None, ['/controller', '/ground_safety_filter']),
    (False, None, ['/ground_safety_filter', '/ground_safety_filter']),
])
def test_runner_waits_only_when_a_start_may_have_succeeded(
        monkeypatch, tmp_path, start_reply, launch_exit, publishers):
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
        ground_command_publishers=lambda: publishers if launch_exit is None else pytest.fail('not ready'),
        start=lambda **kwargs: start_calls.append(kwargs) or (start_reply, message),
        wait_terminal=lambda budget, _proc: waited.append(budget) or False, terminal_wall=None,
        state_name='IDLE', reason='', sim_at_start=0.0, sim=60.0,
        sim_span=lambda: (0.0, 60.0), destroy_node=lambda: stopped.append('monitor'),
    )
    monkeypatch.setattr(er, 'ROOT', str(tmp_path))
    monkeypatch.setattr(er, 'Monitor', lambda: monitor)
    monkeypatch.setattr(er, 'sweep_stale_processes', lambda *_args, **_kwargs: [])
    monkeypatch.setattr(er.lifecycle, 'inherited_scope', lambda _env: None)
    monkeypatch.setattr(er.lifecycle, 'probe_systemd_user_scope', lambda _: (False, 'mock user bus'))
    monkeypatch.setattr(er, 'time', SimpleNamespace(monotonic=iter(range(100)).__next__, time=lambda: 0))
    monkeypatch.setattr(er.rclpy, 'spin_once', lambda *_args, **_kwargs: None)
    monkeypatch.setattr(er, 'spawn_simulation',
                        lambda args, **_: (launches.append(args) or
                                           SimpleNamespace(pid=123, poll=lambda: launch_exit), 123))
    monkeypatch.setattr(er.lifecycle, 'reap_process_group',
                        lambda pgid, **_: dict(confirmed=not reaped.append(pgid), returncode=0))

    result = er.run_episode('custom', 216, {'custom': {}}, 'headless', 900, str(tmp_path),
                            {}, ready_timeout_s=180, obs_horizon_s=60)

    assert f'agc_root:={tmp_path}' in launches[0]
    assert stopped == ['monitor']
    assert reaped == [123]
    assert result['ready'] is (launch_exit is None)
    assert result['ground_command_publishers'] == publishers
    assert bool(start_calls) is (publishers == ['/ground_safety_filter'])
    if start_reply is False:
        assert not waited
        assert 'obs_horizon_reached' not in result
        assert result['terminal_state'] == 'IDLE'
        assert result['outcome_class'] == 'start_failed'
        assert result['classification'] == 'infra'
        if launch_exit is not None:
            assert result['reason'] == f'launch exited before start (returncode={launch_exit})'
        elif publishers == ['/ground_safety_filter']:
            assert result['reason'] == message
        else:
            assert 'exactly one endpoint' in result['reason']
            assert repr(publishers) in result['reason']
    else:
        assert len(waited) == 1
        assert result['obs_horizon_reached']
        assert result['outcome_class'] == 'wall_watchdog_timeout'


@pytest.mark.parametrize('case', ['owned', 'other_token', 'missing', 'not_ready'])
def test_runner_uses_exact_summary_and_launch_token(case, monkeypatch, tmp_path):
    monkeypatch.setattr(er, 'ROOT', str(tmp_path))
    monkeypatch.setattr(er.lifecycle, 'inherited_scope', lambda _env: None)
    monkeypatch.setattr(er.lifecycle, 'prepare_scope', lambda args, env, **kw: (
        args, env, None, 'container', 'test'))
    monkeypatch.setattr(er, 'wait_ready', lambda *a, **kw: case != 'not_ready')
    monkeypatch.setattr(er, 'time', SimpleNamespace(monotonic=iter(range(100)).__next__, time=lambda: 0))
    monkeypatch.setattr(er.rclpy, 'spin_once', lambda *a, **kw: None)
    monkeypatch.setattr(er, 'build_perception_evidence', lambda *a, **kw: {})
    ready = lambda: True
    monitor = SimpleNamespace(cli=SimpleNamespace(service_is_ready=ready), gt_fresh=ready,
                              cmd_fresh=ready, odom_valid_ok=ready, map_valid_ok=ready,
                              ground_command_publishers=lambda: ['/ground_safety_filter'],
                              state_name='TRACKING_SUCCESS', reason='done', terminal_wall=99,
                              sim_span=lambda: (1.0, 3.0), destroy_node=lambda: None,
                              start=lambda **kw: pytest.fail('not ready') if case == 'not_ready' else (True, 'ok'),
                              wait_terminal=lambda *args: True)
    monkeypatch.setattr(er, 'Monitor', lambda: monitor)
    actual = tmp_path / 'experiments' / 'mission-eval' / 'arbitrary-run-id'
    decoy = actual.parent / '20261130-custom-216-other-worker'

    def start(args, env, **kw):
        assert 'run_id_override:=arbitrary-run-id' in args
        token = env['AGC_EPISODE_RUN']
        doc = dict(schema_version=1, run_id=actual.name, launch_instance_id=token,
                   scenario='custom', seed=216, episode_id=2, terminal_state_latched=True,
                   terminal_state='TRACKING_SUCCESS', terminal_reason_code='done',
                   shield_infeasible_rate=0, reset_failure_rate=0)
        for directory in [decoy] if case == 'missing' else [actual, decoy]:
            artifact = directory / 'metrics' / 'summary.json'
            artifact.parent.mkdir(parents=True)
            artifact.write_text(json.dumps({**doc, 'launch_instance_id': 'wrong-token'}
                                           if case == 'other_token' else doc))
            manifest = directory / 'config' / 'scene_manifest.json'
            manifest.parent.mkdir()
            manifest.write_text(json.dumps(dict(scene='custom', seed=216, backend='lightweight')))
        return SimpleNamespace(pid=123, poll=lambda: None), 123

    monkeypatch.setattr(er, 'spawn_simulation', start)
    monkeypatch.setattr(er.lifecycle, 'reap_process_group', lambda pgid, **kw: dict(confirmed=True, returncode=0))
    out = tmp_path / 'report'
    row = er.run_episode('custom', 216, {'custom': {'expected_terminal': 'TRACKING_SUCCESS'}},
                         'headless', 900, str(out), {}, 60, episode_run_id='arbitrary-run-id')
    receipt = json.loads((out / 'episodes/ep_custom_216/lifecycle.json').read_text())
    assert receipt['launch_pgid'] == 123 and receipt['confirmed']
    assert receipt['expected_summary_path'] == str(actual / 'metrics/summary.json')
    assert receipt['launch_instance_id'] == receipt['process_owner']['AGC_EPISODE_RUN']
    assert receipt['launch_instance_id'] != receipt['logger_run_id']
    assert receipt['launch_params'] == row['launch_params'] == dict(
        arg.split(':=', 1) for arg in row['launch_argv'][4:])
    assert receipt['launch_params']['run_id_override'] == receipt['logger_run_id'] == actual.name
    assert row['pass'] is (case == 'owned')
    assert row['classification'] == ('mission' if case == 'owned' else 'infra')
    assert row.get('summary_path') == (str(actual / 'metrics/summary.json')
                                       if case in ('owned', 'not_ready') else None)


@pytest.mark.parametrize('preset, backend, mode, step, overrides', [
    (None, 'lightweight', 'headless', 'realtime', {}),
    ('minimal_ground', 'lightweight', 'headless', 'realtime', {}),
    ('train_headless', 'full', 'headless', 'lockstep_sync', {}),
    ('accept_gui', 'full', 'gui', 'realtime', {}),
    ('eval_headless', 'full', 'headless', 'realtime', {}),
    ('accept_gui', 'full', 'headless', 'realtime', {'enable_shadows': 'false'}),
])
def test_fidelity_cli_preserves_preset_defaults(monkeypatch, preset, backend, mode, step, overrides):
    tokens = ['episode_runner.py', '--scenes', 'custom']
    if preset:
        tokens.extend(['--fidelity-preset', preset])
    if overrides:
        tokens.extend(['--mode', mode, '--enable-shadows', overrides['enable_shadows']])
    monkeypatch.setattr(sys, 'argv', tokens)
    isolated = []
    monkeypatch.delenv('AGC_WORKER_ID', raising=False)
    monkeypatch.setattr(er.runtime_envelope, 'enter', lambda *a, **kw: isolated.append(kw['isolate']))
    observed = []
    monkeypatch.setattr(er, 'run_campaign', lambda args, *a: observed.append(args) or 0)
    assert er.main() == 0
    args = observed[0]
    assert (args.backend, args.mode, args.step_mode) == (backend, mode, step)
    assert args.fidelity_overrides == overrides
    assert isolated == [preset == 'train_headless']


def test_headless_renderer_only_uses_container_owned_home():
    assert er.renderer_log_source('headless', {'HOME': '/tmp/agc-home'}) == (None, None)
    assert er.renderer_log_source('headless', {'AGC_IN_CONTAINER': '1', 'HOME': '/home/user'}) == (None, None)
    assert er.renderer_log_source('headless', {'AGC_IN_CONTAINER': '1', 'HOME': '/tmp/agc-home'}) == (
        'container_headless_ogre_log', '/tmp/agc-home/.gz/rendering/ogre2.log')


def test_fidelity_verification_never_promotes_launch_tier():
    baseline = {'fidelity_preset': 'accept_gui', 'acceptance_tier': 'acceptance_candidate'}
    downgraded = {**baseline, 'acceptance_tier': 'non_acceptance'}
    assert er.verify_fidelity({'fidelity': downgraded}, {'fidelity': downgraded}, baseline) == downgraded
    with pytest.raises(ValueError, match='resolved configuration'):
        er.verify_fidelity({'fidelity': baseline}, {'fidelity': baseline}, downgraded)
    with pytest.raises(ValueError, match='provenance differ'):
        er.verify_fidelity({'fidelity': baseline}, {'fidelity': downgraded}, baseline)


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
