"""工作台的 Gazebo GUI / RViz **独立开关**（离线回归，不启仿真、不起服务）。

守护四件事：

1. **默认值**：两块开关各自有默认（GUI 开、RViz 开），UI 不再把 RViz 绑在 GUI 上。
2. **argv 单点映射**：RViz 显式选择与 GUI 同向时不加参数（历史默认 argv 逐字不变）；
   只有选到相反状态才传 `--viz` / `--no-viz`。
3. **后端不静默兜底**：`rviz` 非布尔值必须 400。
4. **前端契约**：`index.html` 有两个独立 radio 组，`workbench.js` 提交并展示 RViz 字段。

运行：
  source install/setup.bash && python3 -m pytest scripts/checks/self/test_workbench_runtime_switches.py -q
"""

import os
import sys
import threading
from types import SimpleNamespace

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
DEMO = os.path.join(ROOT, 'scripts', 'demo')
UI = os.path.join(ROOT, 'workbench_ui')
sys.path.insert(0, DEMO)

import main as demo_main      # noqa: E402
import start as demo_start    # noqa: E402
import workbench as wb        # noqa: E402


class _Proc:
    pid = 4242

    def poll(self):
        return None


def _app(scratch):
    class Stub(wb.Workbench):
        def __init__(self):
            self.lock = threading.Lock()
            self.process = None
            self.config = None
            self.stopping = False
            self.status_path = scratch / 'status.json'
            self.log_path = scratch / 'runner.log'
            self.scenes = {'custom': {'label': '自定义', 'kind': 'main', 'map': 'yard',
                                      'target_motion': 'static'}}
            self.maps = {'main': ['yard'], 'validation': []}
            self.target_motions = {'static': '静止'}

    return Stub()


def test_options_exposes_rviz_default(tmp_path):
    assert _app(tmp_path).options()['default_rviz'] == 'on'


@pytest.mark.parametrize('gui,rviz,expected_flag', [
    (True, True, None),
    (True, False, '--no-viz'),
    (False, False, None),
    (False, True, '--viz'),
])
def test_start_maps_independent_switches_to_flags(tmp_path, monkeypatch, gui, rviz, expected_flag):
    calls = []
    app = _app(tmp_path)
    monkeypatch.setattr(wb.subprocess, 'Popen',
                        lambda argv, **kwargs: calls.append(argv) or _Proc())

    app.start({'scene': 'custom', 'gui': gui, 'rviz': rviz})

    argv = calls[0]
    assert ('--gui' in argv) is gui
    assert ('--headless' in argv) is (not gui)
    flags = [flag for flag in ('--viz', '--no-viz') if flag in argv]
    assert flags == ([expected_flag] if expected_flag else [])
    assert app.config['rviz'] is rviz


def test_start_rejects_non_boolean_rviz(tmp_path):
    app = _app(tmp_path)
    with pytest.raises(wb.RequestError) as err:
        app.start({'scene': 'custom', 'gui': False, 'rviz': 'yes'})
    assert 'RViz' in str(err.value)


def test_viz_override_is_independent_of_headless():
    assert demo_start.viz_enabled(False) is True      # GUI 默认开
    assert demo_start.viz_enabled(True) is False      # headless 默认关
    assert demo_start.viz_enabled(False, False) is False
    assert demo_start.viz_enabled(True, True) is True


def test_launch_argv_honours_explicit_viz_both_ways():
    base = dict(backend='full', scene='custom', world_map='yard')
    gui_off = ' '.join(demo_start.launch_argv(**base, headless=False, viz=False))
    head_on = ' '.join(demo_start.launch_argv(**base, headless=True, viz=True))
    assert 'viz:=false' in gui_off
    assert 'viz:=true' in head_on


def _demo_args(**overrides):
    values = {key: None for key in demo_main._FIDELITY_OPTIONS}
    values.update(headless=None, backend='', entities='', extra=[],
                  gui_render_backend='', allow_software_render=False)
    values.update(overrides)
    return SimpleNamespace(**values)


def test_preflight_treats_headless_plus_rviz_as_gui(monkeypatch):
    seen = []
    monkeypatch.setattr(demo_main.doctor, 'run_checks',
                        lambda **kwargs: seen.append(kwargs['want_gui']) or [])
    assert demo_main.cmd_preflight(_demo_args(headless=True, viz='true')) == 0
    assert demo_main.cmd_preflight(_demo_args(headless=True)) == 0
    assert seen == [True, False]


def test_ui_exposes_two_independent_switch_groups():
    html = open(os.path.join(UI, 'index.html'), encoding='utf-8').read()
    assert '<legend>Gazebo GUI</legend>' in html
    assert '<legend>RViz</legend>' in html
    assert 'name="mode"' in html and 'name="rviz"' in html

    js = open(os.path.join(UI, 'workbench.js'), encoding='utf-8').read()
    assert "rviz: rvizMode.value === 'on'" in js
    assert "['RViz', config.rviz === false ? '关闭' : '开启']" in js
