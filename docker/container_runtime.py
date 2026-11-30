#!/usr/bin/env python3
"""Select native Linux GPU/X11 Compose overrides without changing host permissions."""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import stat
import subprocess
import sys
import tempfile
import uuid

ROOT = Path(__file__).resolve().parents[1]
DOCKER = ROOT / 'docker'
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))
from perf_profile import allow_software_from_env  # noqa: E402


def _run(argv, env=None, *, timeout=10):
    return subprocess.run(argv, env=env, capture_output=True, text=True, timeout=timeout)


def _override(name):
    return ['-f', str(DOCKER / f'compose.{name}.yaml')]


def _render_gid():
    for node in sorted(Path('/dev/dri').glob('renderD[0-9]*')):
        try:
            info = node.stat()
        except OSError:
            continue
        if stat.S_ISCHR(info.st_mode):
            return info.st_gid
    return None


def resolve_gpu(env=None, *, backend='auto'):
    """Return (Compose -f arguments, Compose environment overrides) for this host."""
    env = os.environ if env is None else env
    allowed = allow_software_from_env(env, backend)
    updates = {'AGC_ALLOW_SOFTWARE_RENDER': '1' if allowed else '0',
               'AGC_NVIDIA_DRIVER_CAPABILITIES': 'graphics,utility',
               'AGC_CONTAINER_FORCE_SOFTWARE': '0'}
    if backend == 'software':
        updates['AGC_CONTAINER_FORCE_SOFTWARE'] = '1'
        return [], updates

    if shutil.which('nvidia-smi', path=env.get('PATH')):
        try:
            smi = _run(['nvidia-smi', '-L'], env)
            if smi.returncode == 0 and re.search(r'^GPU \d+:', smi.stdout, re.M):
                info = _run(['docker', 'info', '--format', '{{json .Runtimes}}'], env)
                if info.returncode == 0 and 'nvidia' in (json.loads(info.stdout) or {}):
                    return _override('nvidia'), updates
        except (OSError, subprocess.TimeoutExpired, ValueError):
            pass  # Mesa may still provide a visible render node.

    gid = _render_gid()
    if gid is not None:
        updates['AGC_DRI_RENDER_GID'] = str(gid)
        return _override('dri'), updates
    if allowed:
        updates['AGC_CONTAINER_FORCE_SOFTWARE'] = '1'
        return [], updates
    raise RuntimeError('未找到可用的 NVIDIA Container Toolkit 或 /dev/dri/renderD*；'
                       '仅调试可用 --allow-software-render / AGC_ALLOW_SOFTWARE_RENDER=1')


def x11_environment(env, cookie):
    """Extract a local display's existing X11 cookie into a private file; no xhost."""
    display = env.get('DISPLAY', '')
    matched = re.fullmatch(r'(?:unix|unix/)?:(\d+)(?:\.(\d+))?', display, re.ASCII)
    if not matched:
        raise RuntimeError('GUI 容器需要本机 X11/XWayland DISPLAY（如 :0）；远程或纯 Wayland 请用 --headless')
    number, screen = matched.groups()
    if not Path(f'/tmp/.X11-unix/X{number}').is_socket():
        raise RuntimeError(f'本机没有 DISPLAY={display} 对应的 X11 socket')
    authority = Path(env.get('XAUTHORITY') or Path(env.get('HOME') or Path.home()) / '.Xauthority')
    if not authority.is_file() or not shutil.which('xauth', path=env.get('PATH')):
        raise RuntimeError('GUI 容器需要 xauth 和可读的 XAUTHORITY 文件（不会更改 X11 ACL）')
    cookie.touch(mode=0o600, exist_ok=False)
    local = f':{number}'
    extract = _run(['xauth', '-f', str(authority), 'extract', str(cookie), local], env)
    listing = _run(['xauth', '-f', str(cookie), 'list'], env)
    if (extract.returncode != 0 or listing.returncode != 0
            or not re.search(r'\sMIT-MAGIC-COOKIE-1\s', listing.stdout)):
        raise RuntimeError(f'无法为 DISPLAY={display} 提取现有的 X11 cookie（不会更改 X11 ACL）')
    return {'AGC_X11_DISPLAY': local if screen is None else f'{local}.{screen}',
            'AGC_X11_HOSTNAME': env.get('XAUTHLOCALHOSTNAME') or socket.gethostname(),
            'AGC_X11_COOKIE': str(cookie)}


def run_forwarded(argv, *, env=None, cwd=None):
    """Forward INT/TERM to our own command group; preserve shell exit status."""
    child = subprocess.Popen(argv, env=env, cwd=cwd, start_new_session=True)

    def forward(signum, _frame):
        try:
            os.killpg(child.pid, signum)
        except ProcessLookupError:
            pass

    handlers = {sig: signal.signal(sig, forward) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        rc = child.wait()
        return rc if rc >= 0 else 128 - rc
    finally:
        for sig, previous in handlers.items():
            signal.signal(sig, previous)


def _check_docker(env):
    if sys.platform != 'linux':
        raise RuntimeError('Docker 演示入口仅支持原生 Linux')
    if not shutil.which('docker', path=env.get('PATH')):
        raise RuntimeError('找不到 Docker CLI（需要 Docker Engine 和 Compose v2）')
    if _run(['docker', 'compose', 'version'], env).returncode != 0:
        raise RuntimeError('找不到 Docker Compose v2 插件')
    host = env.get('DOCKER_HOST') if not env.get('DOCKER_CONTEXT') else None
    if not host:
        context = _run(['docker', 'context', 'inspect', '--format', '{{.Endpoints.docker.Host}}'], env)
        host = context.stdout.strip() if context.returncode == 0 else ''
    if not host.startswith('unix://'):
        raise RuntimeError('X11、GPU 与证据绑定需要本机 Unix socket Docker context')


def _prepare_image(env):
    if image := env.get('AGC_WORKER_IMAGE'):
        if _run(['docker', 'image', 'inspect', image], env).returncode != 0:
            raise RuntimeError(f'找不到选定镜像 {image!r}；请先拉取或构建')
        return 0
    if not env.get('AGC_TOOLCHAIN_IMAGE'):
        pinned = _run([sys.executable, str(DOCKER / 'build-toolchain.py'), 'recipe-hash'], env)
        hash_ = pinned.stdout.strip()
        if pinned.returncode != 0 or not re.fullmatch('[0-9a-f]{64}', hash_):
            raise RuntimeError('无法计算工具链配方 hash：' + pinned.stderr.strip())
        tooling = f'agc-toolchain:{hash_}'
        if _run(['docker', 'image', 'inspect', tooling], env).returncode != 0:
            rc = run_forwarded(['docker', 'build', '--platform', 'linux/amd64', '-f',
                                str(DOCKER / 'toolchain.Dockerfile'), '-t', tooling, str(ROOT)], env=env)
            if rc != 0:
                return rc
        env['AGC_TOOLCHAIN_IMAGE'] = tooling
    return run_forwarded(['docker', 'compose', *_override('workers'), 'build', 'demo'], env=env, cwd=ROOT)


def run_demo(*, mode, headless, preset, backend, dry_run, argv, env):
    _check_docker(env)
    gpu_args, gpu_env = resolve_gpu(env, backend=backend)
    env = dict(env, **gpu_env)
    gui = headless == '0' or (headless == '' and preset == 'accept_gui')
    command = ['bash', './run_demo.sh']
    if mode == 'doctor':
        command += ['doctor', *(['--headless'] if not gui else []), *argv]
    else:
        command += [*argv, '--gui' if gui else '--headless']
    project = 'agc-demo-' + uuid.uuid4().hex[:12]
    check = 'probe' if mode == 'doctor' or dry_run else 'run'
    with tempfile.TemporaryDirectory(prefix='agc-x11-') as private:
        compose = ['docker', 'compose', *_override('workers'), *gpu_args]
        if gui:
            env.update(x11_environment(env, Path(private) / 'Xauthority'))
            env['AGC_NVIDIA_DRIVER_CAPABILITIES'] = 'graphics,utility,display'
            compose.extend(_override('gui-x11'))
        compose.extend(['-p', project])
        rc = _prepare_image(env)
        if rc != 0:
            return rc
        (ROOT / 'experiments' / 'demo-container').mkdir(parents=True, exist_ok=True)
        try:
            return run_forwarded([*compose, 'run', '--rm', '--no-deps', '-T', '-e',
                                  f'AGC_CONTAINER_RENDER_CHECK={check}', 'demo', *command], env=env, cwd=ROOT)
        finally:
            try:
                down = _run([*compose, 'down', '--timeout', '10'], env, timeout=20)
                if down.returncode != 0:
                    print(f'[run_demo] Compose 清理失败：{project}: {down.stderr.strip()}', file=sys.stderr)
            except (OSError, subprocess.TimeoutExpired) as exc:
                print(f'[run_demo] Compose 清理失败：{project}: {exc}', file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('start', 'doctor'), required=True)
    parser.add_argument('--headless', choices=('', '0', '1'), default='')
    parser.add_argument('--preset', default='')
    parser.add_argument('--backend', choices=('auto', 'software'), default='auto')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    try:
        return run_demo(mode=args.mode, headless=args.headless, preset=args.preset, backend=args.backend,
                        dry_run=args.dry_run, argv=args.command[1:], env=os.environ)
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        print(f'[run_demo] Docker 入口：{exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
