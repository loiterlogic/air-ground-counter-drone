#!/usr/bin/env python3
"""卡死判据的两实验臂同源性：`rl.yaml` 与 `baseline.yaml` 的 `recovery.*` 必须逐项一致。

**为什么存在**：ADR-0054 裁定「恢复动作只在命令源内（RL 首版），基线只共享判据」。
"共享判据" 不是一句口号 —— 两个 YAML 各写一份门槛时，任何一侧被单独调参都会让
两实验臂的卡死统计**口径分叉**：同一段轨迹在 RL 算卡死、在基线算正常，对照实验失去意义。

核对的是三方：
 a) 两份 YAML 的判据键值相等（窗口 / 平移 / 转角 / 命令门限 / 换向角）；
 b) 两个节点源码都真的 `declare_parameter` 了这些键（YAML 里写了但没人读 = 摆设）；
 c) 分类字面一致（`recovery.py` 与 `progress_monitor.hpp` 的 idle / no_progress /
    tracking_mismatch / safety_stop 不得改名或分叉）。

纯静态、不启 ROS、秒级。运行：
  python3 -m pytest scripts/checks/self/test_recovery_criteria_parity.py -q
"""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
RL_CFG = ROOT / 'src' / 'agc_rl' / 'config' / 'rl.yaml'
BASE_CFG = ROOT / 'src' / 'agc_ground' / 'config' / 'baseline.yaml'
RL_NODE = ROOT / 'src' / 'agc_rl' / 'agc_rl' / 'inference_node.py'
BASE_NODE = ROOT / 'src' / 'agc_ground' / 'src' / 'ground_baseline.cpp'
RL_FSM = ROOT / 'src' / 'agc_rl' / 'agc_rl' / 'recovery.py'
CPP_MONITOR = ROOT / 'src' / 'agc_ground' / 'include' / 'agc_ground' / 'progress_monitor.hpp'

# 共享判据 = 决定"是否判为卡死"的数值；动作预算/对准参数只属 RL 臂，不参与同源比对。
CRITERIA = (
    'window_s',
    'progress_translation_m',
    'progress_rotation_rad',
    'cmd_v_eps',
    'cmd_w_eps',
    'yaw_flip_rad',
)

# 分类字面：两臂诊断的可比性依赖它们完全一致。
CLASSIFICATIONS = ('idle', 'no_progress', 'tracking_mismatch', 'safety_stop')


def _recovery(cfg, node_name):
    text = cfg.read_text(encoding='utf-8')
    data = yaml.safe_load(text)
    return data[node_name]['ros__parameters']['recovery'], text


def test_criteria_match_between_arms():
    rl, _ = _recovery(RL_CFG, 'ground_policy_rl')
    base, _ = _recovery(BASE_CFG, 'ground_baseline')
    for key in CRITERIA:
        assert key in rl, 'rl.yaml 缺少共享判据 %s' % key
        assert key in base, 'baseline.yaml 缺少共享判据 %s' % key
        assert rl[key] == base[key], (
            '判据分叉：%s rl=%r baseline=%r（ADR-0054 要求两臂同一口径）'
            % (key, rl[key], base[key]))


def test_both_nodes_declare_the_criteria():
    rl_node = RL_NODE.read_text(encoding='utf-8')
    base_node = BASE_NODE.read_text(encoding='utf-8')
    for key in CRITERIA:
        assert "'recovery.%s'" % key in rl_node, 'RL 节点未声明 recovery.%s' % key
        assert '"recovery.%s"' % key in base_node, '基线节点未声明 recovery.%s' % key


def test_classification_literals_are_identical():
    py = RL_FSM.read_text(encoding='utf-8')
    cpp = CPP_MONITOR.read_text(encoding='utf-8')
    for name in CLASSIFICATIONS:
        assert "'%s'" % name in py, 'recovery.py 缺少分类字面 %s' % name
        assert '"%s"' % name in cpp, 'progress_monitor.hpp 缺少分类字面 %s' % name


def test_baseline_has_no_recovery_actions():
    """基线只共享判据：不得出现第二条「恢复动作」实现（倒车/对准/请求重算）。"""
    base_node = BASE_NODE.read_text(encoding='utf-8')
    for token in ('replan_request', 'align', 'reverse', 'cmd_vel_raw_recovery'):
        assert token not in base_node, (
            '基线出现恢复动作实现（%s）：ADR-0054 首版恢复动作只在 RL 命令源内' % token)