#!/usr/bin/env python3
"""Unit tests for multi-worker `/dev/shm` isolation and SHM restoration."""

import os
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'demo'))
sys.path.insert(0, str(ROOT / 'scripts' / 'tools'))

import dds_transport  # noqa: E402
import runtime_envelope  # noqa: E402
import worker_isolation  # noqa: E402


def test_build_unshare_command_mounts_private_dev_shm_and_tmp():
    cmd = worker_isolation.build_unshare_command(
        ['python3', 'scripts/tools/episode_runner.py'],
        worker_id=2,
        shm_size='2G',
        tmp_size='512M',
    )
    assert Path(cmd[0]).name == 'unshare'
    assert cmd[1:3] == ['-Urnm', 'bash']
    script = cmd[4]
    assert 'mount -t tmpfs -o mode=1777,size=2G tmpfs /dev/shm' in script
    assert 'mount -t tmpfs -o mode=1777,size=512M tmpfs /tmp' in script
    assert 'ip link set lo up' in script
    assert 'export AGC_WORKER_SHM_ISOLATED=1' in script
    # Guardrail: never delete host /dev/shm/fastrtps_* segments.
    assert 'fastrtps' not in script
    assert 'rm ' not in script


def test_single_namespace_leaves_host_tmp_visible():
    cmd = worker_isolation.build_unshare_command(['echo', 'name with spaces'],
                                                  worker_id='single', private_tmp=False)
    script = cmd[4]
    assert ' /dev/shm\n' in script
    assert ' /tmp\n' not in script and 'TMPDIR=' not in script
    assert "exec echo 'name with spaces'" in script


def test_isolated_worker_restores_fastdds_shm_without_udpv4_degradation(tmp_path):
    env = {'AGC_WORKER_SHM_ISOLATED': '1'}
    resolved, warn = worker_isolation.apply_worker_dds_env(
        env,
        worker_id=1,
        dds_module=dds_transport,
        tmpdir=str(tmp_path),
        policy='subnet-shm',
    )
    assert resolved == 'subnet-shm'
    assert warn is None
    assert env['AGC_WORKER_ID'] == '1'
    assert env['GZ_PARTITION'] == 'agc_w_1'
    assert env['ROS_DOMAIN_ID'] == '0'
    assert env['AGC_WORKER_SHM_ISOLATED'] == '1'
    assert env['FASTDDS_BUILTIN_TRANSPORTS'] == 'SHM'
    xml_path = env['FASTRTPS_DEFAULT_PROFILES_FILE']
    assert xml_path.startswith(str(tmp_path))
    assert os.path.isfile(xml_path)


def test_isolated_worker_supports_discovery_server_with_shm(tmp_path):
    env = {'AGC_WORKER_SHM_ISOLATED': '1'}
    resolved, warn = worker_isolation.apply_worker_dds_env(
        env,
        worker_id=3,
        dds_module=dds_transport,
        tmpdir=str(tmp_path),
        policy='discovery-server',
        discovery_port=11933,
    )
    assert resolved == 'discovery-server'
    assert warn is None
    assert env['ROS_DISCOVERY_SERVER'] == '127.0.0.1:11933'
    assert 'FASTDDS_BUILTIN_TRANSPORTS' not in env
    xml = Path(env['FASTRTPS_DEFAULT_PROFILES_FILE']).read_text(encoding='utf-8')
    assert '<type>SHM</type>' in xml
    assert '<port>11933</port>' in xml


def test_unisolated_fallback_clears_shm_profile_before_udpv4(tmp_path):
    env = {}
    resolved, warn = worker_isolation.apply_worker_dds_env(
        env,
        worker_id=0,
        dds_module=dds_transport,
        shm_isolated=False,
        tmpdir=str(tmp_path),
        policy='subnet-shm',
    )
    assert resolved == 'subnet-shm'
    assert warn is not None and 'private tmpfs /dev/shm' in warn
    assert env['FASTDDS_BUILTIN_TRANSPORTS'] == 'UDPv4'
    assert 'FASTRTPS_DEFAULT_PROFILES_FILE' not in env


def test_single_run_fallback_preserves_host_dds_and_required_fails(monkeypatch):
    monkeypatch.setattr(runtime_envelope.shutil, 'which', lambda name: name)
    monkeypatch.setattr(worker_isolation, 'probe_unshare_capability',
                        lambda **_: (False, 'blocked'))
    argv = ['run', '--headless']
    env = {'AGC_DDS_TRANSPORT_POLICY': 'auto'}
    assert runtime_envelope.build_command(argv, env, isolate=True, resource_scope=True) == (argv, env)
    with pytest.raises(RuntimeError, match='required namespace unavailable'):
        runtime_envelope.build_command(argv, {**env, 'AGC_SINGLE_ISOLATION': 'required'},
                                       isolate=True, resource_scope=True)
    with pytest.raises(ValueError, match='AGC_RUN_CPU_QUOTA'):
        runtime_envelope.build_command(argv, {'AGC_RUN_CPU_QUOTA': '-1%'},
                                       isolate=False, resource_scope=True)


def test_interactive_demo_falls_back_to_private_discovery(monkeypatch):
    monkeypatch.setattr(runtime_envelope.shutil, 'which', lambda name: name)
    monkeypatch.setattr(worker_isolation, 'probe_unshare_capability',
                        lambda **_: (False, 'blocked'))
    argv = ['run', '--headless', '--viz']
    cmd, env = runtime_envelope.build_command(
        argv, {}, isolate=True, resource_scope=False, host_discovery=True)
    assert cmd == argv
    assert env['AGC_DDS_TRANSPORT_POLICY'] == 'discovery-server'
    assert env['AGC_DDS_DISCOVERY_UDP_ONLY'] == '1'
    assert 1024 <= int(env['AGC_DDS_DISCOVERY_PORT']) <= 65535
    assert env['GZ_PARTITION'].startswith('agc_demo_')
    # Explicitly shared runs are still possible for transport benchmarking.
    explicit = {'AGC_DDS_TRANSPORT_POLICY': 'subnet-shm'}
    assert runtime_envelope.build_command(
        argv, explicit, isolate=True, resource_scope=False, host_discovery=True) == (argv, explicit)


def test_probe_unshare_capability_returns_diagnostic_tuple():
    ok, msg = worker_isolation.probe_unshare_capability()
    assert isinstance(ok, bool)
    assert isinstance(msg, str) and len(msg) > 0


def test_worker_ports_non_overlapping_and_unshare_ro_bind_px4(tmp_path):
    p0 = worker_isolation.worker_ports(0)
    p1 = worker_isolation.worker_ports(1)
    assert p0['agent0_port'] == 8888 and p0['agent1_port'] == 8889
    assert p1['agent0_port'] != p0['agent0_port']
    assert p1['agent1_port'] != p0['agent1_port']
    assert p1['discovery_port'] != p0['discovery_port']
    assert p1['discovery_server_id'] != p0['discovery_server_id']

    px4_build = tmp_path / 'px4_sitl_default'
    px4_build.mkdir()
    cmd = worker_isolation.build_unshare_command(
        ['python3', 'scripts/tools/episode_runner.py'],
        worker_id=1,
        ro_bind_dirs=[px4_build],
    )
    script = cmd[4]
    assert 'mount --bind ' in script
    assert 'mount -o remount,ro,bind ' in script


def test_unisolated_discovery_server_disables_shm_but_preserves_port_isolation(tmp_path):
    env0, env1 = {}, {}
    _, warn0 = worker_isolation.apply_worker_dds_env(
        env0, worker_id=0, dds_module=dds_transport,
        shm_isolated=False, tmpdir=str(tmp_path), policy='discovery-server',
    )
    _, warn1 = worker_isolation.apply_worker_dds_env(
        env1, worker_id=1, dds_module=dds_transport,
        shm_isolated=False, tmpdir=str(tmp_path), policy='discovery-server',
    )
    assert warn0 is not None and 'UDPv4-only' in warn0
    assert warn1 is not None and 'UDPv4-only' in warn1
    assert env0['ROS_DOMAIN_ID'] == '0' and env1['ROS_DOMAIN_ID'] == '0'
    assert env0['ROS_DISCOVERY_SERVER'] != env1['ROS_DISCOVERY_SERVER']
    assert env0['GZ_PARTITION'] == 'agc_w_0' and env1['GZ_PARTITION'] == 'agc_w_1'
    xml0 = Path(env0['FASTRTPS_DEFAULT_PROFILES_FILE']).read_text(encoding='utf-8')
    xml1 = Path(env1['FASTRTPS_DEFAULT_PROFILES_FILE']).read_text(encoding='utf-8')
    assert '<type>SHM</type>' not in xml0 and '<type>UDPv4</type>' in xml0
    assert '<type>SHM</type>' not in xml1 and '<type>UDPv4</type>' in xml1


def test_worker_resource_plan_disjoint_cpu_slices_and_rtf_cap():
    assert worker_isolation.plan_worker_resources(3).cpusets == ('0-2',)
    plan = worker_isolation.plan_worker_resources(16, n_workers=3)
    assert plan.cpusets == ('0-3', '4-7', '8-11')
    assert plan.reserved_cpus == (12, 13, 14, 15)
    assert plan.sim_rtf == 3.0 and plan.n_workers == 3
    assert worker_isolation.plan_worker_resources(16).n_workers == 4
    assert worker_isolation.plan_worker_resources(64).n_workers == 4
    assert worker_isolation.plan_worker_resources([4, 6, 15, 19], 2, 2).cpusets == ('4,6', '15,19')
    assert worker_isolation.plan_worker_resources(8, 2, sim_rtf='4').sim_rtf == 4.0
    for value in (0.0, '0', 'nan', 'inf', -1, True):
        with pytest.raises(ValueError, match='sim_rtf'):
            worker_isolation.plan_worker_resources(8, 2, sim_rtf=value)
    with pytest.raises(ValueError, match='insufficient'):
        worker_isolation.plan_worker_resources(7, 2)


def test_worker_scope_uses_existing_scope_outside_unshare_or_taskset(monkeypatch):
    common = worker_isolation.lifecycle_module()
    inner = ['unshare', '-Urnm', 'worker']
    scope = {'scope_unit': 'agc-w1-run.scope'}
    monkeypatch.setattr(common, 'prepare_scope', lambda argv, env, **kwargs: (
        ['systemd-run', '--user', '--scope', '--collect', '--', *argv], env, scope, 'scope', 'ok'))
    argv, _, identity, backend, _ = worker_isolation.prepare_worker_scope(
        inner, {}, worker_id=1, run_id='run', cpuset='4-7', memory_max='6G')
    assert argv == ['systemd-run', '--user', '--scope', '--collect', '-p', 'AllowedCPUs=4-7',
                    '-p', 'MemoryMax=6G', '--', *inner]
    assert identity == scope and backend == 'scope'
    monkeypatch.setattr(common, 'prepare_scope', lambda argv, env, **kw: (argv, env, None, 'pgid', 'no bus'))
    monkeypatch.setattr(worker_isolation.shutil, 'which', lambda name: f'/usr/bin/{name}')
    argv, _, identity, backend, detail = worker_isolation.prepare_worker_scope(
        inner, {}, worker_id=1, run_id='run', cpuset='4-7', memory_max='6G')
    assert argv == ['taskset', '-c', '4-7', *inner]
    assert identity is None and backend == 'taskset' and 'no MemoryMax' in detail


def test_px4_writable_isolation_snapshot_and_canonical_seed(tmp_path):
    px4_build = tmp_path / 'px4_build'
    (px4_build / 'etc' / 'init.d-posix').mkdir(parents=True)
    (px4_build / 'log').mkdir()
    (px4_build / 'parameters.bson').write_bytes(b'param-v1')
    (px4_build / 'parameters_backup.bson').write_bytes(b'backup-v1')
    (px4_build / 'dataman').write_bytes(b'dataman-v1')
    (px4_build / 'etc' / 'init.d-posix' / 'px4-rc.params').write_text('param set A 1\n')

    before = worker_isolation.snapshot_px4_build(px4_build)
    worker_root = tmp_path / 'worker_0'
    seeded = worker_isolation.prepare_worker_px4_run_root(worker_root, px4_build)
    assert (worker_root / 'instance_0' / 'parameters.bson').read_bytes() == b'param-v1'
    assert (worker_root / 'instance_1' / 'parameters.bson').read_bytes() == b'param-v1'
    assert seeded['instances']['instance_0']['parameters.bson'] == before['files']['parameters.bson']['sha256']

    clean = worker_isolation.verify_px4_build_untouched(before, px4_build)
    assert clean['ok'] is True
    assert clean['changed_files'] == [] and clean['log_changed'] == []

    # Mutating shared build must be caught immediately
    (px4_build / 'parameters.bson').write_bytes(b'polluted!')
    (px4_build / 'log' / 'new.ulg').write_bytes(b'log')
    dirty = worker_isolation.verify_px4_build_untouched(before, px4_build)
    assert dirty['ok'] is False
    assert any(c['file'] == 'parameters.bson' for c in dirty['changed_files'])
    assert any(c['dir'] == 'log' for c in dirty['log_changed'])
