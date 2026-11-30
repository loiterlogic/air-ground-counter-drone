#!/usr/bin/env python3
"""Offline tests for dual step-mode SDF patching, container worker spec, and admission gates."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'agc_sim'))
sys.path.insert(0, str(ROOT / 'scripts' / 'tools'))

import multi_worker_admission  # noqa: E402
from agc_sim import step_mode  # noqa: E402


def test_step_mode_sdf_patching_preserves_realtime_and_configures_lockstep():
    sdf = (ROOT / 'src' / 'agc_sim' / 'worlds' / 'agc_world.sdf').read_text(encoding='utf-8')

    assert step_mode.resolve_step_mode('realtime') == 'realtime'
    assert step_mode.resolve_step_mode('lockstep_sync') == 'lockstep_sync'
    assert step_mode.resolve_sim_rtf('auto', 'realtime') == 1.0
    assert step_mode.resolve_sim_rtf('auto', 'lockstep_sync') == 0.0
    assert step_mode.resolve_sim_rtf('4.0', 'lockstep_sync') == 4.0

    # Realtime RTF=1.0 leaves SDF untouched byte-for-byte
    assert step_mode.patch_world_physics_rtf(sdf, 1.0, start_paused=False) == sdf

    # Unthrottled lockstep patches RTF=0 and update_rate=0, plus start_paused=1 when requested
    patched = step_mode.patch_world_physics_rtf(sdf, 0.0, start_paused=True)
    assert '<real_time_factor>0</real_time_factor>' in patched
    assert '<real_time_update_rate>0</real_time_update_rate>' in patched
    assert '<start_paused>1</start_paused>' in patched

    # Explicit 4x RTF scales 250 Hz -> 1000 Hz
    patched_4x = step_mode.patch_world_physics_rtf(sdf, 4.0, start_paused=False)
    assert '<real_time_factor>4</real_time_factor>' in patched_4x
    assert '<real_time_update_rate>1000</real_time_update_rate>' in patched_4x

    # Pause flag strips -r cleanly
    assert step_mode.apply_gz_pause_flag(['-s', '-r', '-v', '3', 'w.sdf'], True) == ['-s', '-v', '3', 'w.sdf']
    assert step_mode.apply_gz_pause_flag(['-s', '-r', '-v', '3', 'w.sdf'], False) == ['-s', '-r', '-v', '3', 'w.sdf']


@pytest.mark.parametrize(('value', 'mode'), [('0', 'realtime'), ('inf', 'realtime'),
                                                ('16', 'lockstep_sync'), ('-1', 'realtime')])
def test_invalid_rtf_does_not_reach_gazebo(value, mode):
    with pytest.raises(RuntimeError, match='sim_rtf'):
        step_mode.resolve_sim_rtf(value, mode)


def test_admission_gate_evaluator_pass_and_failure_modes():
    a = [
        {'classification': 'mission', 'active_enter_s': 20.0, 'active_visibility': 0.96, 'active_cco': 0.80},
        {'classification': 'mission', 'active_enter_s': 22.0, 'active_visibility': 0.95, 'active_cco': 0.82},
    ]
    b = [
        {'classification': 'mission', 'active_enter_s': 21.0, 'active_visibility': 0.95,
         'active_cco': 0.81, 'vis_ticks_total': 100, 'px4_writable_ok': True, 'hard_invariants_ok': True},
        {'classification': 'mission', 'active_enter_s': 23.0, 'active_visibility': 0.96,
         'active_cco': 0.80, 'vis_ticks_total': 100, 'px4_writable_ok': True, 'hard_invariants_ok': True},
    ]
    p = [
        {'classification': 'mission', 'active_enter_s': 22.0, 'active_visibility': 0.94,
         'active_cco': 0.81, 'vis_ticks_total': 95, 'px4_writable_ok': True,
         'cross_worker_ok': True, 'hard_invariants_ok': True},
        {'classification': 'mission', 'active_enter_s': 24.0, 'active_visibility': 0.93,
         'active_cco': 0.80, 'vis_ticks_total': 92, 'px4_writable_ok': True,
         'cross_worker_ok': True, 'hard_invariants_ok': True},
    ]

    for run in (*a, *b, *p):
        run.update(terminal_state='CAPTURE_CONFIRMED', unexplained=False, hard_invariants_ok=True)
        run.setdefault('vis_ticks_total', 100)

    ok = multi_worker_admission.evaluate_admission_gates(a_runs=a, b_runs=b, p_runs=p)
    assert ok['admitted'] is True
    assert ok['a_vs_b']['pass'] is True
    assert ok['p_vs_b']['pass'] is True

    # Shared PX4 pollution fails admission
    b_polluted = [dict(b[0], px4_writable_ok=False), b[1]]
    bad_px4 = multi_worker_admission.evaluate_admission_gates(a_runs=a, b_runs=b_polluted)
    assert bad_px4['admitted'] is False
    assert any('shared_px4_polluted' in r for r in bad_px4['a_vs_b']['reasons'])

    # Low RTF tick count in parallel run fails P vs B
    p_slow = [dict(p[0], vis_ticks_total=50), p[1]]
    bad_rtf = multi_worker_admission.evaluate_admission_gates(a_runs=a, b_runs=b, p_runs=p_slow)
    assert bad_rtf['admitted'] is False
    assert any('vis_ticks_total' in r for r in bad_rtf['p_vs_b']['reasons'])


def _verified_run(**changes):
    return dict(dict(classification='mission', terminal_state='CAPTURE_CONFIRMED',
                     hard_invariants_ok=True, px4_writable_ok=True, cross_worker_ok=True,
                     unexplained=False, active_enter_s=20.0, active_visibility=0.95,
                     active_cco=0.5, vis_ticks_total=100), **changes)


@pytest.mark.parametrize('missing_or_invalid', [
    {'vis_ticks_total': None}, {'active_enter_s': float('nan')}, {'active_visibility': True},
    {'active_cco': float('inf')}, {'hard_invariants_ok': 1}, {'unexplained': None},
    {'terminal_state': 'MISSION_FAILED'}, {'classification': 'infra'}, {'px4_writable_ok': None},
    {'active_cco': 0.8},
])
def test_admission_rejects_invalid_or_unexplained_evidence(missing_or_invalid):
    base = _verified_run()
    assert not multi_worker_admission.evaluate_admission_gates(
        a_runs=[base], b_runs=[_verified_run(**missing_or_invalid)], p_runs=[base])['admitted']
    partial = multi_worker_admission.evaluate_admission_gates(a_runs=[base], b_runs=[base])
    assert partial['a_vs_b']['pass'] and not partial['admitted']


@pytest.mark.parametrize('ab_pass', [True, False])
def test_admission_alternates_frozen_arms_only_then_runs_pairs(tmp_path, monkeypatch, ab_pass):
    admission = multi_worker_admission
    plan = admission.load_frozen_plan(admission.DEFAULT_PLAN_YAML)
    assert len(plan['sha256']) == 64
    px4_build = tmp_path / 'build'
    px4_build.mkdir()
    (px4_build / 'parameters.bson').write_bytes(b'initial')
    calls = []

    def simulate(**kw):
        calls.append((kw['group'][0], kw['isolation_tier'], kw['workers']))
        assert kw['formal'] and kw['startup_delays'] == (25.0, 35.0) and kw['sim_rtf'] == 3.0
        assert (kw['canonical_seed_dir'] / 'parameters.bson').read_bytes() == b'initial'
        return {'workers': [_verified_run(unexplained=not ab_pass) for _ in kw['workers']],
                'px4_writable_isolation': {'ok': True}}

    monkeypatch.setattr(admission, 'run_parallel_workers', simulate)
    report = admission.run_full_admission(
        plan=plan, tier='unshare', out_dir=tmp_path, campaign='test', px4_build=px4_build,
        resource_plan=admission.isolation.plan_worker_resources(8, 2), memory_max='8G',
        step_mode='lockstep_sync', timeout_s=120.0, obs_horizon_s=30.0)
    assert calls == [('A', 'baseline', [None]), ('B', 'unshare', [0])] * 3 + (
        [('P', 'unshare', [0, 1])] * 3 if ab_pass else [])
    assert report['admitted'] is ab_pass
    admission._publish_admission(tmp_path, report)
    assert json.loads((tmp_path / 'admission_report.json').read_text())['admitted'] is ab_pass
    assert (tmp_path / 'admission_report.md').is_file()
    assert (tmp_path / 'px4_writable_isolation.json').is_file()


def test_missing_scene_and_host_fallback_publish_negative_preflight(tmp_path, monkeypatch):
    admission = multi_worker_admission
    monkeypatch.setattr(admission.isolation, 'probe_unshare_capability', lambda: (True, 'fake namespace probe'))
    for tier, reason in (('discovery-server', 'cannot qualify'), ('unshare', 'not registered')):
        out = tmp_path / tier
        rc = admission.main(['--mode', 'full-admission', '--isolation', tier, '--out-dir', str(out)])
        assert rc == 1
        report = json.loads((out / 'admission_report.json').read_text())
        assert not report['admitted'] and reason in report['preflight_error']
        assert not json.loads((out / 'px4_writable_isolation.json').read_text())['ok']


def test_docker_command_keeps_argv_and_never_uses_host_dds_fallback(tmp_path):
    admission = multi_worker_admission
    prefix = ['docker', 'compose', '-f', 'docker/compose.workers.yaml', '-p', 'agc-test']
    cmd, _ = admission.build_worker_episode_cmd(
        worker_id=1, scene='custom', seed=7, backend='full', campaign='test', run_id='unique',
        px4_run_root=tmp_path / 'px4', isolation_tier='docker', step_mode='lockstep_sync', sim_rtf=3.0,
        boundary_path=tmp_path / 'worker_boundary.json', docker_prefix=prefix, container_name='agc-test-w1',
        fidelity_preset='train_headless')
    assert cmd[:len(prefix) + 7] == [*prefix, 'run', '--rm', '--no-deps', '-T', '--name', 'agc-test-w1', '-e']
    assert 'AGC_DDS_DISCOVERY_PORT=11821' in cmd and 'worker-1' in cmd
    assert '/workspace/AGC/experiments/worker_boundary.json' in cmd
    assert '/workspace/AGC/scripts/tools/episode_runner.py' in cmd
    for flag, value in (('--seeds', '7'), ('--scenes', 'custom'), ('--run-id', 'unique'),
                        ('--step-mode', 'lockstep_sync'), ('--sim-rtf', '3.0'), ('--px4-run-root', '/agc-worker-px4'),
                        ('--fidelity-preset', 'train_headless')):
        assert cmd.count(flag) == 1 and cmd[cmd.index(flag) + 1] == value


def test_worker_smoke_preset_reaches_each_worker(tmp_path, monkeypatch):
    admission = multi_worker_admission
    monkeypatch.setattr(admission, 'select_isolation_tier', lambda *a, **kw: ('docker', 'mock'))
    monkeypatch.setattr(admission.isolation, 'available_physical_cpus', lambda: 8)
    monkeypatch.setattr(admission, 'snapshot_canonical_seed', lambda *a: None)
    calls = []
    monkeypatch.setattr(admission, 'run_parallel_workers', lambda **kw: calls.append(kw) or {
        'all_rc_zero': True, 'px4_writable_isolation': {'ok': True}})
    assert admission.main(['--fidelity-preset', 'train_headless', '--out-dir', str(tmp_path / 'smoke')]) == 0
    assert len(calls) == 1
    assert calls[0]['fidelity_preset'] == 'train_headless'
    assert (calls[0]['backend'], calls[0]['step_mode'], calls[0]['workers']) == ('full', 'lockstep_sync', [0, 1])


def test_frozen_admission_pins_camera_and_rejects_new_preset(tmp_path):
    admission = multi_worker_admission
    kwargs = dict(worker_id=None, scene='custom', seed=0, backend='full', campaign='test',
                  run_id='unique', px4_run_root=None, isolation_tier='baseline')
    legacy, _ = admission.build_worker_episode_cmd(**kwargs)
    cmd, _ = admission.build_worker_episode_cmd(**kwargs, formal=True)
    assert cmd == legacy[:legacy.index('--blackbox') + 2] + [
        '--nadir-camera-type', 'depth', '--nadir-resolution', '1152',
        '--nadir-update-rate-hz', '6', '--enable-nadir-seg', 'false']
    with pytest.raises(SystemExit, match='2'):
        admission.main(['--mode', 'full-admission', '--fidelity-preset', 'eval_headless',
                        '--out-dir', str(tmp_path / 'formal')])
    assert not (tmp_path / 'formal').exists()
    with pytest.raises(SystemExit, match='2'):
        admission.main(['--fidelity-preset', 'accept_gui', '--out-dir', str(tmp_path / 'gui')])
    assert not (tmp_path / 'gui').exists()


def test_evidence_is_bound_to_exact_run_and_rejects_missing_counters(tmp_path):
    adm = multi_worker_admission
    run_id, launch_id, terminal = 'adm-exact', 'a' * 32, 'CAPTURE_CONFIRMED'
    obs = 30.0
    identity = dict(run_id=run_id, episode_id=8, launch_instance_id=launch_id)
    metrics = tmp_path / 'mission-eval' / run_id / 'metrics'
    report_dir = tmp_path / 'test' / run_id / 'metrics'
    metrics.mkdir(parents=True)
    report_dir.mkdir(parents=True)
    summary = dict(identity, terminal_state=terminal, terminal_state_latched=True, scenario='test_scene', seed=0,
                   episode_windows=[dict(enter_s=21.0, leave_s=35.0, closed=True)],
                   episode_window_metrics=dict(vis_ticks_total=100, vis_ticks_visible=95,
                                               ticks_capture_opportunity=30))
    capture = dict(identity, hard_invariants_ok=True, unresolved=[], duplicated=[], identity_mismatch_count=0,
                   unexplained=False)
    episode = dict(identity, terminal_state=terminal, classification='mission', scene='test_scene', seed=0,
                   same_run_verified=True, state_run_verified=True, proc_exit_confirmed=True,
                   obs_horizon_s=obs, obs_horizon_reached=True)
    (report_dir / 'report.json').write_text(json.dumps(dict(run_id=run_id, campaign='test', mode='headless',
                                                           backend='full', command_source='rl', episodes=[episode])))
    summary_file, lifecycle = metrics / 'summary.json', metrics / 'capture_lifecycle.json'
    summary_file.write_text(json.dumps(summary))
    lifecycle.write_text(json.dumps(capture))

    def evidence():
        return adm.read_episode_evidence(tmp_path, 'test', run_id, scene='test_scene', seed=0, obs_horizon_s=obs)

    result = evidence()
    assert result['hard_invariants_ok'] and result['active_cco'] == 0.3 and result['active_visibility'] == 0.95
    lifecycle.write_text(json.dumps(dict(capture, launch_instance_id='b' * 32)))
    assert not evidence()['hard_invariants_ok']
    lifecycle.write_text(json.dumps(capture))
    del summary['episode_window_metrics']['ticks_capture_opportunity']
    summary_file.write_text(json.dumps(summary))
    assert 'active_cco' not in evidence() and not evidence()['hard_invariants_ok']
    lifecycle.unlink()
    assert evidence()['unexplained'] and not evidence()['hard_invariants_ok']


def test_pair_isolation_requires_observed_overlap_and_distinct_mounts(tmp_path):
    adm = multi_worker_admission

    def worker(wid, start, finish):
        return {'worker_id': wid, 'run_id': f'run-{wid}', 'px4_run_root': str(tmp_path / str(wid)),
                'boundary_ok': True, 'runtime_boundary': {'episode_started_monotonic': start,
                'episode_finished_monotonic': finish, 'boundary': {'net_ns': f'net:[{wid}]',
                    'mnt_ns': f'mnt:[{wid}]', 'cpus': [wid], 'mounts': {
                        '/dev/shm': {'device': f'0:{100 + wid}'}, '/tmp': {'device': f'0:{200 + wid}'}}}}}

    assert adm._pair_isolation_ok([worker(0, 10, 30), worker(1, 15, 25)])
    assert not adm._pair_isolation_ok([worker(0, 10, 15), worker(1, 15, 25)])
    first, second = worker(0, 10, 30), worker(1, 15, 25)
    b = second['runtime_boundary']['boundary']
    b['mounts']['/tmp']['device'] = first['runtime_boundary']['boundary']['mounts']['/tmp']['device']
    assert not adm._pair_isolation_ok([first, second])


def test_docker_worker_compose_spec_enforces_isolation_contract():
    compose_path = ROOT / 'docker' / 'compose.workers.yaml'
    dockerfile_path = ROOT / 'docker' / 'worker.Dockerfile'
    assert compose_path.is_file() and dockerfile_path.is_file()

    doc = yaml.safe_load(compose_path.read_text(encoding='utf-8'))
    w0 = doc['services']['worker-0']
    w1 = doc['services']['worker-1']
    assert w0['shm_size'] == '2gb' and w1['shm_size'] == '2gb'
    assert w0['environment']['ROS_DOMAIN_ID'] == '0'
    assert w1['environment']['ROS_DOMAIN_ID'] == '0'
    assert w0['environment']['GZ_PARTITION'] != w1['environment']['GZ_PARTITION']
    assert w0['networks'] != w1['networks']
    for worker in (w0, w1):
        assert '../experiments:/workspace/AGC/experiments' in worker['volumes']
        assert not any('toolchain' in volume for volume in worker['volumes'])
        assert all(volume.split(':')[1] != '/workspace/AGC' for volume in worker['volumes'])
        assert worker['build']['target'] == 'runtime'
