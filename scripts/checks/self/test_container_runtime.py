"""Offline worker Compose and native GPU / X11 entrypoint contract tests."""

import os
from pathlib import Path
import stat
from subprocess import CompletedProcess, run
import sys
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'docker'))
import container_render_guard as guard  # noqa: E402
import container_runtime as runtime  # noqa: E402
from container_task import episode_command  # noqa: E402


@pytest.mark.parametrize(('argv', 'expected'), [
    (['--docker', '--gui', '--fidelity-preset', 'accept_gui'],
     ['--mode', 'start', '--headless', '0', '--preset', 'accept_gui', '--backend', 'auto', '--',
      '--gui', '--fidelity-preset', 'accept_gui']),
    (['doctor', '--docker', '--allow-software-render', '--gui-render-backend=software'],
     ['--mode', 'doctor', '--headless', '', '--preset', '', '--backend', 'software', '--',
      '--gui-render-backend', 'software']),
])
def test_shell_routes_to_container_before_host_ros(tmp_path, argv, expected):
    fake_python = tmp_path / 'python3'
    fake_python.write_text("#!/bin/sh\nprintf '%s\\n' \"$@\"\n")
    fake_python.chmod(0o700)
    env = dict(os.environ, PATH=f'{tmp_path}:{os.environ.get("PATH", "")}')
    env.pop('AGC_IN_CONTAINER', None)
    proc = run(['bash', str(ROOT / 'run_demo.sh'), *argv], cwd=tmp_path, env=env,
               capture_output=True, text=True, timeout=5)
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.splitlines() == [str(ROOT / 'docker/container_runtime.py'), *expected]


def test_gpu_detection_prefers_configured_nvidia_driver(monkeypatch):
    def command(argv, _env):
        if argv[0] == 'nvidia-smi':
            return CompletedProcess(argv, 0, 'GPU 0: NVIDIA GeForce RTX 4060\n', '')
        assert argv == ['docker', 'info', '--format', '{{json .Runtimes}}']
        return CompletedProcess(argv, 0, '{"nvidia": {"path": "nvidia-container-runtime"}}', '')

    monkeypatch.setattr(runtime.shutil, 'which', lambda *_a, **_kw: '/usr/bin/nvidia-smi')
    monkeypatch.setattr(runtime, '_run', command)
    monkeypatch.setattr(runtime, '_render_gid', lambda: pytest.fail('DRI is a fallback'))
    flags, env = runtime.resolve_gpu({})
    assert flags == ['-f', str(ROOT / 'docker/compose.nvidia.yaml')]
    assert env['AGC_CONTAINER_FORCE_SOFTWARE'] == '0'
    assert env['AGC_NVIDIA_DRIVER_CAPABILITIES'] == 'graphics,utility'


def test_gpu_detection_falls_back_to_numeric_dri_group(monkeypatch):
    monkeypatch.setattr(runtime.shutil, 'which', lambda *_a, **_kw: '/usr/bin/nvidia-smi')
    monkeypatch.setattr(runtime, '_run', lambda argv, _: CompletedProcess(
        argv, 0, 'GPU 0: test\n' if argv[0] == 'nvidia-smi' else '{"runc": {}}', ''))

    def fake_stat(path):
        if path.name == 'renderD128':
            return SimpleNamespace(st_mode=stat.S_IFREG, st_gid=45)
        return SimpleNamespace(st_mode=stat.S_IFCHR, st_gid=992)

    monkeypatch.setattr(runtime.Path, 'glob', lambda _path, _: [Path('renderD129'), Path('renderD128')])
    with monkeypatch.context() as m:
        m.setattr(runtime.Path, 'stat', fake_stat)
        flags, env = runtime.resolve_gpu({})
    assert flags == ['-f', str(ROOT / 'docker/compose.dri.yaml')]
    assert env['AGC_DRI_RENDER_GID'] == '992'


def test_missing_gpu_needs_explicit_software_permission(monkeypatch):
    monkeypatch.setattr(runtime.shutil, 'which', lambda *_a, **_kw: None)
    monkeypatch.setattr(runtime, '_render_gid', lambda: None)
    with pytest.raises(RuntimeError, match='AGC_ALLOW_SOFTWARE_RENDER'):
        runtime.resolve_gpu({})
    for env, backend in [({'AGC_ALLOW_SOFTWARE_RENDER': '1'}, 'auto'), ({}, 'software')]:
        flags, extra = runtime.resolve_gpu(env, backend=backend)
        assert flags == []
        assert extra['AGC_ALLOW_SOFTWARE_RENDER'] == extra['AGC_CONTAINER_FORCE_SOFTWARE'] == '1'


def test_x11_private_cookie_and_local_socket_required(tmp_path, monkeypatch):
    source = tmp_path / 'display-auth'
    source.write_text('private session authority')
    cookie = tmp_path / 'cookie'
    calls = []

    def command(argv, _env):
        calls.append(argv)
        if argv[3] == 'extract':
            cookie.write_text('only this display')
            return CompletedProcess(argv, 0, '', '')
        return CompletedProcess(argv, 0, 'host/unix:31  MIT-MAGIC-COOKIE-1  xxxxxxxx\n', '')

    monkeypatch.setattr(runtime.Path, 'is_socket', lambda path: str(path) == '/tmp/.X11-unix/X31')
    monkeypatch.setattr(runtime.shutil, 'which', lambda *_a, **_kw: '/usr/bin/xauth')
    monkeypatch.setattr(runtime, '_run', command)
    monkeypatch.setattr(runtime.socket, 'gethostname', lambda: 'x11-session')
    env = {'DISPLAY': 'unix/:31.1', 'XAUTHORITY': str(source)}
    out = runtime.x11_environment(env, cookie)
    assert out == {'AGC_X11_DISPLAY': ':31.1', 'AGC_X11_HOSTNAME': 'x11-session',
                   'AGC_X11_COOKIE': str(cookie)}
    assert calls == [['xauth', '-f', str(source), 'extract', str(cookie), ':31'],
                     ['xauth', '-f', str(cookie), 'list']]
    assert stat.S_IMODE(cookie.stat().st_mode) == 0o600
    assert source.read_text() == 'private session authority'
    with pytest.raises(RuntimeError, match='本机 X11'):
        runtime.x11_environment(dict(env, DISPLAY='localhost:31'), cookie)
    with pytest.raises(RuntimeError, match='socket'):
        runtime.x11_environment(dict(env, DISPLAY=':32'), cookie)


def test_x11_rejects_empty_authority(tmp_path, monkeypatch):
    source = tmp_path / 'display-auth'
    source.touch()
    monkeypatch.setattr(runtime.Path, 'is_socket', lambda _path: True)
    monkeypatch.setattr(runtime.shutil, 'which', lambda *_a, **_kw: '/usr/bin/xauth')
    monkeypatch.setattr(runtime, '_run', lambda argv, _: CompletedProcess(argv, 0, '', ''))
    with pytest.raises(RuntimeError, match='无法.*cookie'):
        runtime.x11_environment({'DISPLAY': ':0', 'XAUTHORITY': str(source)}, tmp_path / 'cookie')


@pytest.mark.parametrize(('mode', 'headless', 'preset', 'gui', 'expected'), [
    ('start', '', '', False, ['--scene', 'custom', '--headless']),
    ('start', '', 'accept_gui', True, ['--scene', 'custom', '--gui']),
    ('start', '1', 'accept_gui', False, ['--scene', 'custom', '--headless']),
    ('start', '0', 'train_headless', True, ['--scene', 'custom', '--gui']),
    ('doctor', '', '', False, ['doctor', '--headless', '--scene', 'custom']),
])
def test_compose_command_modes_and_cleanup(monkeypatch, tmp_path, mode, headless, preset, gui, expected):
    monkeypatch.setattr(runtime, 'ROOT', tmp_path)
    monkeypatch.setattr(runtime, '_check_docker', lambda _env: None)
    monkeypatch.setattr(runtime, '_prepare_image', lambda _env: 0)
    monkeypatch.setattr(runtime, 'resolve_gpu', lambda *_a, **_kw: ([], {'GPU_ENV': '1'}))
    calls = []

    def x11(_env, cookie):
        assert gui
        cookie.write_text('private')
        return {'AGC_X11_COOKIE': str(cookie)}

    def call(argv, *, env, cwd):
        calls.append(argv)
        assert env['GPU_ENV'] == '1' and cwd == tmp_path
        if gui:
            assert Path(env['AGC_X11_COOKIE']).is_file()
            assert env['AGC_NVIDIA_DRIVER_CAPABILITIES'] == 'graphics,utility,display'
        return 23

    monkeypatch.setattr(runtime, 'x11_environment', x11)
    monkeypatch.setattr(runtime, 'run_forwarded', call)
    monkeypatch.setattr(runtime, '_run', lambda argv, env, timeout=20: calls.append(argv) or
                        CompletedProcess(argv, 0, '', ''))
    assert runtime.run_demo(mode=mode, headless=headless, preset=preset, backend='auto',
                            dry_run=False, argv=['--scene', 'custom'], env={}) == 23
    assert any(a.endswith('compose.gui-x11.yaml') for a in calls[0]) == gui
    assert calls[0][-len(expected) - 2:] == ['bash', './run_demo.sh', *expected]
    assert ['run', '--rm', '--no-deps', '-T'] == calls[0][calls[0].index('run'):][:4]
    assert calls[1][-3:] == ['down', '--timeout', '10']
    assert calls[0][calls[0].index('-p') + 1] == calls[1][calls[1].index('-p') + 1]
    assert (tmp_path / 'experiments/demo-container').is_dir()


def test_no_renderer_does_not_count_as_hardware_preflight(monkeypatch):
    monkeypatch.setattr(guard, 'probe_render_accel', lambda **_kw: {
        'status': 'WARN', 'detail': 'renderer not available',
        'data': {'egl_renderer': None, 'glx_renderer': None},
    })
    env = {'AGC_CONTAINER_RENDER_MODE': 'headless'}
    with pytest.raises(RuntimeError, match='renderer not available'):
        guard.preflight(env)
    guard.preflight(dict(env, AGC_ALLOW_SOFTWARE_RENDER='1'))


def test_gui_egl_does_not_substitute_for_glx(monkeypatch):
    monkeypatch.setattr(guard.shutil, 'which', lambda _tool: '/usr/bin/xdpyinfo')
    monkeypatch.setattr(guard, '_run', lambda argv, _env: CompletedProcess(argv, 0, '', ''))
    monkeypatch.setattr(guard, 'probe_render_accel', lambda **_kw: {
        'status': 'OK', 'detail': 'only EGL detected',
        'data': {'egl_renderer': 'NVIDIA', 'glx_renderer': None},
    })
    with pytest.raises(RuntimeError, match='only EGL detected'):
        guard.preflight({'AGC_CONTAINER_RENDER_MODE': 'gui', 'DISPLAY': ':0'})


def test_ogre_guard_uses_incremental_log_and_also_blocks_ambiguous_fallback(tmp_path):
    log = tmp_path / 'ogre2.log'
    log.write_text('Device Name: llvmpipe\n')
    before = guard.snapshot(str(log))
    with log.open('a') as f:
        f.write('Device Name: RTX 4060\n')
    observed = guard.probe(before)
    assert observed['renderers'] == ['RTX 4060']
    guard.check_actual(observed, allowed=False)
    with log.open('a') as f:
        f.write('Device Name: softpipe\n')
    observed = guard.probe(before)
    assert observed['status'] == 'ambiguous'
    with pytest.raises(RuntimeError, match='softpipe'):
        guard.check_actual(observed, allowed=False)
    guard.check_actual(observed, allowed=True)


def test_default_compose_task_is_dynamic_and_validated():
    env = {'AGC_SCENE': 'custom', 'AGC_SEED': '-18', 'AGC_CAMPAIGN': 'my-run',
           'AGC_RUN_ID': 'different_run', 'AGC_BACKEND': 'lightweight',
           'AGC_STEP_MODE': 'realtime', 'AGC_SIM_RTF': '2.0'}
    command = episode_command(env)
    assert command[1:] == ['scripts/tools/episode_runner.py', '--mode=headless', '--scenes=custom',
                           '--seeds=-18', '--campaign=my-run', '--run-id=different_run',
                           '--backend=lightweight', '--step-mode=realtime', '--sim-rtf=2.0']
    for key, value in [('AGC_SCENE', 'custom,s04'), ('AGC_SEED', '1,2'),
                       ('AGC_RUN_ID', '../escape'), ('AGC_CAMPAIGN', '/tmp/escape')]:
        with pytest.raises(ValueError, match=key):
            episode_command(dict(env, **{key: value}))


def test_default_compose_lockstep_requires_positive_cap():
    task = {'AGC_SCENE': 'custom', 'AGC_SEED': '7'}
    assert '--sim-rtf=2.0' in episode_command(task)
    assert not any(arg.startswith('--run-id') for arg in episode_command(task))
    for bad in ('auto', '0', '-1', 'nan', 'inf', '16'):
        with pytest.raises((ValueError, RuntimeError), match='sim_rtf|AGC_SIM_RTF'):
            episode_command(dict(task, AGC_SIM_RTF=bad))


def test_explicit_worker_image_is_reused_but_default_is_rebuilt(monkeypatch):
    calls = []
    pin = 'a' * 64

    def command(argv, env):
        calls.append(argv)
        if argv[0] == sys.executable:
            assert argv[1:] == [str(ROOT / 'docker/build-toolchain.py'), 'recipe-hash']
            return CompletedProcess(argv, 0, pin + '\n', '')
        assert argv[:3] == ['docker', 'image', 'inspect']
        return CompletedProcess(argv, int(argv[-1] == 'missing-image'), '', '')

    def build(argv, *, env, cwd):
        calls.append(argv)
        assert argv[-2:] == ['build', 'demo'] and cwd == ROOT
        assert env['AGC_TOOLCHAIN_IMAGE'] == 'agc-toolchain:' + pin
        return 0

    monkeypatch.setattr(runtime, '_run', command)
    monkeypatch.setattr(runtime, 'run_forwarded', build)
    assert runtime._prepare_image({'AGC_WORKER_IMAGE': 'trusted-image'}) == 0
    assert calls == [['docker', 'image', 'inspect', 'trusted-image']]
    with pytest.raises(RuntimeError, match='missing-image'):
        runtime._prepare_image({'AGC_WORKER_IMAGE': 'missing-image'})
    calls.clear()
    assert runtime._prepare_image({}) == 0
    assert calls[1] == ['docker', 'image', 'inspect', 'agc-toolchain:' + pin]
    assert calls[2][:2] == ['docker', 'compose']


def test_compose_has_worker_specific_limits_and_read_only_x11_binds():
    def load(name):
        return yaml.safe_load((ROOT / f'docker/compose.{name}.yaml').read_text())['services']
    base = load('workers')
    assert base['demo']['environment']['DISPLAY'] == ''
    for n in range(2):
        worker = base[f'worker-{n}']
        assert worker['cpuset'] == f'${{AGC_WORKER_{n}_CPUSET:-}}'
        assert worker['mem_limit'] == f'${{AGC_WORKER_{n}_MEM_LIMIT:-0}}'
        assert worker['init'] and worker['shm_size'] == '2gb'
        assert worker['command'] == ['python3', 'docker/container_task.py']
        assert load('dri')[f'worker-{n}']['devices'] == ['/dev/dri:/dev/dri']
    gui = load('gui-x11')['demo']
    assert gui['volumes'][0] == '/tmp/.X11-unix:/tmp/.X11-unix:ro'
    assert gui['volumes'][1]['read_only'] and not gui['volumes'][1]['bind']['create_host_path']
    assert gui['environment']['XAUTHORITY'] == gui['volumes'][1]['target']
