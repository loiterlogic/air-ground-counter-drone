#!/usr/bin/env python3
"""Check the effective renderer inside the container, before and after the command."""

import os
from pathlib import Path
import shutil
import subprocess
import sys

from container_runtime import ROOT, run_forwarded, _run
from perf_profile import FAIL, allow_software_from_env, is_software_renderer, probe_render_accel

sys.path.insert(0, str(ROOT / 'scripts' / 'tools'))
sys.path.insert(0, str(ROOT / 'src' / 'agc_sim'))
from agc_sim.gui_render_backend import SOFTWARE_ENV  # noqa: E402
from gui_renderer_evidence import probe, snapshot  # noqa: E402


def preflight(env):
    """Validate actual access from inside the Docker user/device namespace."""
    gui = env['AGC_CONTAINER_RENDER_MODE'] == 'gui'
    allowed = allow_software_from_env(env)
    if gui:
        xdpyinfo = shutil.which('xdpyinfo')
        if not xdpyinfo or not env.get('DISPLAY'):
            raise RuntimeError('GUI 容器需要本机 DISPLAY 与 xdpyinfo')
        if _run([xdpyinfo, '-display', env['DISPLAY']], env).returncode != 0:
            raise RuntimeError('容器无法连接 X11；请确认当前会话 cookie 和 socket')
    check = probe_render_accel(want_gui=gui, env=env)
    data = check['data']
    renderer = data['glx_renderer'] if gui else data['egl_renderer']
    if check['status'] == FAIL or (not renderer and not allowed) or (gui and not renderer):
        raise RuntimeError('容器渲染预检失败：' + check['detail'])
    print('[agc-render] ' + check['detail'], file=sys.stderr)


def check_actual(evidence, *, allowed):
    """Never treat a preflight probe as actual OGRE renderer evidence."""
    renderers = evidence['renderers']
    if any(is_software_renderer(name) for name in renderers) and not allowed:
        raise RuntimeError('OGRE 回退到未经授权的软件渲染：' + ', '.join(renderers))
    if renderers:
        print('[agc-render] 实测 OGRE renderer：' + ', '.join(renderers), file=sys.stderr)
    else:
        print(f"[agc-render] 未采集到 OGRE renderer（{evidence['status']}）", file=sys.stderr)


def main(command):
    env = dict(os.environ)
    try:
        home = Path(env['HOME'])
        home.mkdir(mode=0o700, parents=True, exist_ok=True)
        allowed = allow_software_from_env(env)
        if env.get('AGC_CONTAINER_FORCE_SOFTWARE') == '1':
            if not allowed:
                raise RuntimeError('强制软件渲染前须显式授权')
            env.update(SOFTWARE_ENV)
        preflight(env)
        if env['AGC_CONTAINER_RENDER_CHECK'] == 'probe':
            os.execvpe(command[0], command, env)
        baseline = snapshot(str(home / '.gz' / 'rendering' / 'ogre2.log'))
        rc = run_forwarded(command, env=env)
        try:
            check_actual(probe(baseline), allowed=allowed)
        except RuntimeError as exc:
            print(f'[agc-render] {exc}', file=sys.stderr)
            return rc or 2
        return rc
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        print(f'[agc-render] {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
