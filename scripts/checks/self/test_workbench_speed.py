"""工作台的**实时速度**显示：离线回归，不启仿真、不起服务。

守护四件事：

1. **主数值是实测**：`speed.speed_mps` 只来自 `/agc/ground/odom`（真值差分），
   命令值 `cmd_v_mps` 另存一栏。**不**拿命令冒充实测——这是本页最容易骗人的一格。
2. **超龄即消失**：实测超龄超过 `SPEED_MAX_AGE_S` 时 `speed_mps` 置 `None`，
   不把最后一帧当成当前速度（与 `cmd_vel_fresh` / `odom_valid` 同口径）。
3. **峰值只增不减**，且只在真收到实测后建立。
4. **前端字段齐备**：`index.html` 有三个承载节点，`workbench.js` 读 `state.speed`。

运行：
  python3 -m pytest scripts/checks/self/test_workbench_speed.py -q
"""

import os
import sys
import time
import types

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
DEMO = os.path.join(ROOT, 'scripts', 'demo')
UI = os.path.join(ROOT, 'workbench_ui')
sys.path.insert(0, DEMO)

import workbench_status as ws   # noqa: E402


class FakeMonitor:
    """`WorkbenchStatus.tick` 只读这几个属性（见 workbench_status 的实现）。"""

    def __init__(self, odom_age=0.0, speed=1.42, vx=1.42, peak=1.58,
                 cmd_age=0.0, cmd_v=1.5):
        self.state_name = 'GROUND_APPROACH'
        self.reason = 'ground_approach'
        self.state_rx = time.monotonic()
        self.odom_speed = speed
        self.odom_vx = vx
        self.odom_speed_rx = None if odom_age is None else time.monotonic() - odom_age
        self.odom_speed_max = peak
        self.cmd = None if cmd_age is None else time.monotonic() - cmd_age
        self.cmd_v = cmd_v
        self.cmd_w = 0.0


def _status(tmp_path, entities='all'):
    return ws.WorkbenchStatus(str(tmp_path / 'status.json'),
                              {'run_dir': str(tmp_path), 'run_id': 'r1', 'entities': entities})


def test_primary_speed_is_measured_not_commanded(tmp_path):
    """主数值必须等于实测，即使命令值不同。"""
    app = _status(tmp_path)
    app.tick(FakeMonitor(speed=0.0, vx=0.0, cmd_v=1.5, peak=1.58))
    assert app.speed is not None
    assert app.speed['speed_mps'] == 0.0, '车停着但命令 1.5 时，面板必须显示 0.00'
    assert app.speed['cmd_v_mps'] == 1.5, '命令值仍要可见，否则看不出"命令没被执行"'


def test_measured_speed_can_exceed_nominal_cap(tmp_path):
    """实测允许超过标称 1.5（真值差分有噪声）：如实显示，不 clamp。"""
    app = _status(tmp_path)
    app.tick(FakeMonitor(speed=1.62, vx=1.62))
    assert app.speed['speed_mps'] == 1.62


def test_stale_odom_clears_measured_speed(tmp_path):
    """实测超龄：`speed_mps` 为 None，但命令值仍可显示（两栏独立判龄）。"""
    app = _status(tmp_path, )
    app.tick(FakeMonitor(odom_age=ws.SPEED_MAX_AGE_S + 0.5, cmd_age=0.05))
    assert app.speed is not None
    assert app.speed['speed_mps'] is None
    assert app.speed['cmd_v_mps'] == 1.5


def test_both_stale_hides_row(tmp_path):
    app = _status(tmp_path)
    app.tick(FakeMonitor(odom_age=ws.SPEED_MAX_AGE_S + 1, cmd_age=ws.SPEED_MAX_AGE_S + 1))
    assert app.speed is None


def test_never_received_odom_has_no_measured_speed(tmp_path):
    app = _status(tmp_path)
    app.tick(FakeMonitor(odom_age=None, speed=None, vx=None, peak=None))
    # 有命令、无实测：行仍在（命令值可见），但**主数值必须是 None**，不许回退到命令。
    assert app.speed is not None
    assert app.speed['speed_mps'] is None, '无实测时不得拿命令冒充'
    assert app.speed['cmd_v_mps'] == 1.5


def test_row_hidden_when_nothing_received(tmp_path):
    app = _status(tmp_path)
    app.tick(FakeMonitor(odom_age=None, speed=None, vx=None, peak=None, cmd_age=None))
    assert app.speed is None


def test_speed_lands_in_status_document(tmp_path):
    """`publish()` 写出的文档必须带 `speed` 键，前端才读得到。"""
    app = _status(tmp_path)
    app.tick(FakeMonitor())
    doc = ws.common.read_json(app.path, {})
    assert 'speed' in doc
    assert doc['speed']['speed_mps'] == 1.42
    assert doc['speed']['peak_mps'] == 1.58


def test_frontend_has_speed_readout():
    html = open(os.path.join(UI, 'index.html'), encoding='utf-8').read()
    for node_id in ('speed', 'speed-now', 'speed-peak', 'speed-cmd'):
        assert f'id="{node_id}"' in html, f'缺少承载节点 #{node_id}'
    js = open(os.path.join(UI, 'workbench.js'), encoding='utf-8').read()
    assert 'state.speed' in js, '前端必须读取 status 的 speed 字段'
    assert 'speed_mps' in js, '主数值必须读实测字段'
    assert 'cmd_v_mps' in js, '命令值必须显示（否则看不出命令没被执行）'


def test_speed_max_age_matches_command_freshness():
    """与 `cmd_vel_fresh` 同一口径：两处阈值不同会造出「面板说在动、就绪门说断了」。"""
    import start as demo_start
    assert ws.SPEED_MAX_AGE_S == demo_start.CMD_FRESH_S


def test_monitor_records_measured_speed_and_peak():
    """`_on_ground_odom` 必须记模长 / 纵向分量 / 峰值，且峰值只增不减。"""
    import start as demo_start
    mon = types.SimpleNamespace(odom_speed=None, odom_vx=None, odom_speed_rx=None,
                                odom_speed_max=None)

    def odom(vx, vy=0.0):
        return types.SimpleNamespace(twist=types.SimpleNamespace(
            twist=types.SimpleNamespace(
                linear=types.SimpleNamespace(x=vx, y=vy, z=0.0),
                angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.0))))

    demo_start.TaskMonitor._on_ground_odom(mon, odom(1.5))
    assert mon.odom_speed == 1.5 and mon.odom_vx == 1.5
    assert mon.odom_speed_max == 1.5
    demo_start.TaskMonitor._on_ground_odom(mon, odom(0.4))
    assert mon.odom_speed == 0.4, '当前值必须更新'
    assert mon.odom_speed_max == 1.5, '峰值只增不减'
    # 侧向分量也进模长（差速车打滑 / 转向时的真实速度）
    demo_start.TaskMonitor._on_ground_odom(mon, odom(0.3, 0.4))
    assert abs(mon.odom_speed - 0.5) < 1e-9


def test_monitor_subscribes_ground_odom():
    """实测速度的数据源必须是 `/agc/ground/odom`，且只在 entities=all 时订阅。"""
    text = open(os.path.join(DEMO, 'start.py'), encoding='utf-8').read()
    assert "'/agc/ground/odom'" in text, '必须订阅地面里程计（实测速度来源）'
    assert '_on_ground_odom' in text
