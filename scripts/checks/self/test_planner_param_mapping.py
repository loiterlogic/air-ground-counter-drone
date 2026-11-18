#!/usr/bin/env python3
"""地面规划器参数映射：`ground.yaml` 与节点 `declare_parameter` 必须一一对应。

**为什么存在**：ADR-0048 (p) 裁定「参数落在 `ground.yaml` 的节点本地段，单一注入」。
这条裁定有两种静默失效方式，二者都不会让任何运行报错：

 1. 节点声明了参数、`ground.yaml` 里没有 —— 生产跑的是**代码默认值**，
    「配置文件是唯一来源」变成假话（标定值改了却没人知道配置没生效）；
 2. `ground.yaml` 里写了参数、节点没声明 —— 那一行是**摆设**，
    改它的人会以为改了行为。

`PlannerParams` 的默认值只服务离线回放与单测；生产口径由 `ground.yaml` 承载，
两者之间**没有**自动同步机制 —— 所以用静态核对拦住漂移。

**核对的是三方**：节点声明的名字集合 / YAML 段的键集合 / 向量参数的类型口径。
不启动 ROS、不联网，纯静态。

运行：
  python3 -m pytest scripts/checks/self/test_planner_param_mapping.py -q
"""

from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NODE = ROOT / 'src' / 'agc_ground' / 'src' / 'hybrid_astar_se2_planner.cpp'
CFG = ROOT / 'src' / 'agc_ground' / 'config' / 'ground.yaml'
SECTION = 'hybrid_astar_se2_planner'


def _node_declarations(text: str) -> dict[str, str]:
    """`declare_parameter<T>("name", ...)` → {name: T}（第一次出现为准）。"""
    out: dict[str, str] = {}
    for m in re.finditer(
            r'declare_parameter<\s*([A-Za-z_][\w:<>]*)\s*>\s*\(\s*"([a-z0-9_]+)"', text):
        out.setdefault(m.group(2), m.group(1))
    # 少数写法的 T 可省（这里不存在，但显式失败比静默漏检好）
    return out


def _yaml_section_keys(text: str, section: str) -> dict[str, str]:
    """节点本地段的键 → 值的形状（`list` / `scalar`）。只读这一段的缩进。"""
    out: dict[str, str] = {}
    inside = False
    for raw in text.splitlines():
        line = raw.split('#', 1)[0].rstrip()
        if not line.strip():
            continue
        if re.match(r'^%s:' % re.escape(section), line):
            inside = True
            continue
        if inside:
            if not line.startswith(' '):
                break                     # 下一段顶层键
            if not line.startswith('    '):
                continue                  # `ros__parameters:` 这类分组名，不是参数
            m = re.match(r'^\s{4,}([a-z0-9_]+):\s*(.*)$', line)
            if not m:
                continue
            key, val = m.group(1), m.group(2).strip()
            out[key] = 'list' if val.startswith('[') else 'scalar'
    return out


def test_planner_param_mapping_is_one_to_one():
    declared = _node_declarations(NODE.read_text(encoding='utf-8'))
    configured = _yaml_section_keys(CFG.read_text(encoding='utf-8'), SECTION)

    missing_in_yaml = sorted(set(declared) - set(configured))
    assert not missing_in_yaml, (
        '节点声明了但 `ground.yaml` 未配置（生产会跑代码默认值，'
        '「配置单一注入」成为假话）：%s' % missing_in_yaml)

    orphan_in_yaml = sorted(set(configured) - set(declared))
    assert not orphan_in_yaml, (
        '`ground.yaml` 写了但节点没声明（改它不会改变行为）：%s' % orphan_in_yaml)


def test_vector_parameters_are_declared_as_vectors():
    """曲率档 / 速度档 / 角速度档是数组；标量声明会静默读不到。"""
    declared = _node_declarations(NODE.read_text(encoding='utf-8'))
    configured = _yaml_section_keys(CFG.read_text(encoding='utf-8'), SECTION)
    for key, shape in configured.items():
        if shape != 'list':
            continue
        assert declared.get(key) == 'std::vector<double>', (
            '%s 在 YAML 里是列表，节点必须 declare_parameter<std::vector<double>>'
            '（实际 %r）' % (key, declared.get(key)))


def test_primitives_and_budgets_are_exposed():
    """ADR-0048 未决 #3 的标定量必须是**配置项**而不是代码常量。"""
    configured = _yaml_section_keys(CFG.read_text(encoding='utf-8'), SECTION)
    for key in (
            'v_set', 'curvature_fractions', 'omega_set', 'allow_in_place_rotation',
            'primitive_dt', 'primitive_max_step_m', 'search_time_budget_s',
            'max_expanded_nodes', 'analytic_min_turn_radius_m',
            'analytic_connect_max_dist_m', 'seam_heading_tol_rad',
            'smoothing_passes', 'smoothing_window_m', 'optimization_max_step_m',
            'optimization_time_budget_s'):
        assert key in configured, '标定量 %s 未在 ground.yaml 暴露' % key
