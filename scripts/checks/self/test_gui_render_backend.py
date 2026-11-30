"""ADR-0021：GUI 渲染后端选择单测（不启动 ROS / gz）。"""
import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, 'src', 'agc_sim'))

from agc_sim.gui_render_backend import SOFTWARE_ENV, describe, select_gui_render_env  # noqa: E402


def test_auto_keeps_system_default(monkeypatch):
    monkeypatch.setenv('DISPLAY', ':0')
    assert select_gui_render_env('auto') == {}
    assert describe('auto', {}) == 'gui_render_backend=auto -> system-default'


def test_software_forces_mesa_in_gui_and_headless(monkeypatch):
    monkeypatch.delenv('DISPLAY', raising=False)
    env = select_gui_render_env('software')
    assert env == SOFTWARE_ENV
    assert describe('software', env) == 'gui_render_backend=software -> software'
    env.clear()
    assert select_gui_render_env('software') == SOFTWARE_ENV


@pytest.mark.parametrize('backend', ['d3d12', 'vulkan'])
def test_unknown_backend_rejected(backend):
    with pytest.raises(ValueError, match=backend):
        select_gui_render_env(backend)
