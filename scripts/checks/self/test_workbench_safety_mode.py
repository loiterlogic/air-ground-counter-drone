"""工作台的**安全层执行方式**选项（ADR-0045 (k)）：离线回归，不启仿真、不起服务。

守护三件事：

1. **选项存在且语义可读**：`/api/options` 必须给出 `safety_modes` 与 `default_safety_mode`，
   默认必须是执行臂（`enforce`）——观察臂不可作为默认。
2. **argv 映射是单点的**：`observe` 才传 `--safety-enforce off`，`enforce` **不传**任何参数，
   保证执行臂命令行逐字不变（否则每次默认运行都会多一个参数，历史 argv 不可比）。
3. **非法值被拒绝**，不静默兜底。

运行：
  source install/setup.bash && python3 -m pytest scripts/checks/self/test_workbench_safety_mode.py -q
"""

import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
DEMO = os.path.join(ROOT, 'scripts', 'demo')
sys.path.insert(0, DEMO)

import main as demo_main    # noqa: E402
import workbench as wb      # noqa: E402


# --------------------------------------------------------------------------------------
# 1. 选项登记
# --------------------------------------------------------------------------------------

def test_safety_modes_are_registered_and_default_is_enforce():
    assert wb.SAFETY_MODES, '工作台必须登记安全层执行方式'
    assert wb.SAFETY_MODES['enforce'] != wb.SAFETY_MODES['observe'], (
        '两种执行方式必须有可区分的文案，否则用户分不出选了什么')
    # 默认必须是**执行臂**：安全层默认保护，观察臂是显式选择。
    assert 'enforce' == next(iter(wb.SAFETY_MODES))
    assert wb.SAFETY_MODE_TO_ARG == {'enforce': 'on', 'observe': 'off'}


def test_options_endpoint_exposes_safety_modes():
    # 只读 `options()` 的返回值，不启进程：用最小桩替代真实 Workbench 的构造依赖。
    class Stub(wb.Workbench):
        def __init__(self):        # noqa: D107 —— 绕过 __init__ 的文件与地图读取
            self.scenes = {}
            self.maps = {'main': [], 'validation': []}
            self.target_motions = {}

    doc = Stub().options()
    assert doc['safety_modes'] == wb.SAFETY_MODES
    assert doc['default_safety_mode'] == 'enforce'


# --------------------------------------------------------------------------------------
# 2. argv 映射（单点，且执行臂不多传参数）
# --------------------------------------------------------------------------------------

def test_observe_maps_to_single_flag_and_enforce_adds_nothing():
    assert wb.SAFETY_MODE_TO_ARG['observe'] == 'off'
    # 执行臂**不**出现在映射里的可用值之外：`on` 也合法，但工作台刻意不传（见 start()）。
    assert 'enforce' not in [k for k, v in wb.SAFETY_MODE_TO_ARG.items() if v == 'off']


def test_start_rejects_unknown_safety_mode():
    """未知取值必须是 400，不是静默取默认。"""
    class Stub(wb.Workbench):
        def __init__(self):
            self.scenes = {'custom': {'label': '自定义', 'kind': 'main', 'map': 'yard',
                                      'target_motion': 'static'}}
            self.maps = {'main': ['yard'], 'validation': []}
            self.target_motions = {'static': '静止'}

    app = Stub()
    with pytest.raises(wb.RequestError) as err:
        app.start({'scene': 'custom', 'gui': False, 'safety_mode': 'sometimes'})
    assert '安全层执行方式' in str(err.value)


# --------------------------------------------------------------------------------------
# 3. 入口参数解析（run_demo.sh → main.py）
# --------------------------------------------------------------------------------------

def test_parse_safety_enforce_words():
    assert demo_main.parse_safety_enforce('') is None          # 缺省：不传，沿用 yaml
    assert demo_main.parse_safety_enforce('on') is True
    assert demo_main.parse_safety_enforce('true') is True
    assert demo_main.parse_safety_enforce('off') is False
    assert demo_main.parse_safety_enforce('false') is False
    assert demo_main.parse_safety_enforce('OFF') is False      # 大小写不敏感
    for bad in ('yes', 'no', '0', '1', 'enforce', 'observe'):
        with pytest.raises(ValueError):
            demo_main.parse_safety_enforce(bad)


def test_launch_argv_only_passes_flag_when_closed():
    """执行臂的启动命令行必须与改造前**逐字相同**（不多一个参数）。"""
    import start as demo_start
    base = dict(backend='full', scene='custom', world_map='yard', headless=True)
    assert 'safety_enforce:=' not in ' '.join(demo_start.launch_argv(**base))
    closed = ' '.join(demo_start.launch_argv(**base, safety_enforce=False))
    assert 'safety_enforce:=false' in closed
    opened = ' '.join(demo_start.launch_argv(**base, safety_enforce=True))
    assert 'safety_enforce:=' not in opened, '显式开启也不必多传一个等于默认值的参数'
