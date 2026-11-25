#!/usr/bin/env python3
"""自车证据误差带与规划器 footprint 外扩量**必须同值**（ADR-0063 决策 2 的机械守护）。

## 为什么存在

`agc_perception/config/perception.yaml` 的 `self_filter_margin_m` 与
`agc_ground/config/ground.yaml` 的 `hybrid_astar_se2_planner.footprint_margin`
是**同一条数值**的两个消费者：

* 感知端用它把「车体 + 误差带」内的未知格标成自车格（起步门据此放行）；
* 规划端用它把车体矩形外扩后再判 footprint / 起步检查。

两者不相等时，证据侧覆盖不到规划侧的判据圈。表现为起步门每拍
`start_collision` → 自车证据等待窗空转，车一毫米不动。

实测：`20261125-custom-0-172227-5781` 80 次等待 / 0 次搜索 / 路程 0 m。

## 判据

两侧都从**配置文件**读（不读代码默认值，默认值相等不算证明）：

1. 两值相等；
2. 都 > 0（`0` 是"仅车体"的关断档，与另一侧 0.3536 配对就是失配）；
3. 消费端 `ground_map_snapshot.hpp` 仍以「消费者与生产者取较小值」核验
   ——该句存在即说明两侧数值必须同源。

纯静态、只读、不启 ROS。
"""

from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PERCEPTION = ROOT / 'src' / 'agc_perception' / 'config' / 'perception.yaml'
GROUND = ROOT / 'src' / 'agc_ground' / 'config' / 'ground.yaml'
SNAPSHOT_VIEW = ROOT / 'src' / 'agc_ground' / 'include' / 'agc_ground' / 'ground_map_snapshot.hpp'


def _scalar(text: str, key: str) -> float:
    """取 `key: <number>` 的最后一个出现（节点参数段可能在文件里出现多次）。"""
    hits = re.findall(r'^\s*%s:\s*([-+0-9.eE]+)\s*(?:#.*)?$' % re.escape(key), text, re.M)
    assert hits, '未在配置中找到 `%s`' % key
    return float(hits[-1])


def test_perception_self_filter_margin_matches_planner_footprint_margin():
    perceived = _scalar(PERCEPTION.read_text(encoding='utf-8'), 'self_filter_margin_m')
    planner = _scalar(GROUND.read_text(encoding='utf-8'), 'footprint_margin')
    assert perceived > 0.0, 'self_filter_margin_m 必须 > 0（0 = 仅车体，覆盖不到规划判据圈）'
    assert planner > 0.0, 'footprint_margin 必须 > 0'
    assert perceived == planner, (
        '两侧误差带失配：self_filter_margin_m=%s vs footprint_margin=%s。'
        'ADR-0063 决策 2 要求同值，理由是证据侧必须覆盖起步门的判据圈。' % (perceived, planner))


def test_snapshot_view_keeps_consumer_min_guard():
    """消费者不得放宽生产者的承诺：取两者较小值。"""
    source = SNAPSHOT_VIEW.read_text(encoding='utf-8')
    compact = re.sub(r'\s+', '', source)
    assert 'std::min(body.half_length,snapshot.half_length_m)' in compact
    assert 'std::min(body.half_width,snapshot.half_width_m)' in compact