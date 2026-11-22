#!/usr/bin/env python3
"""把**生产地图几何**栅格化成 `planner_replay` 的输入（回放取证用的人工工具）。

为什么需要它：`planner_replay`（`src/agc_ground/test/planner_replay.cpp`）读一份纯文本
栅格 + 起终点，跑**生产规划器二进制**。真实地图的栅格来自 `/agc/map`（感知侧在线产出），
离线回放要能复现同一份风险图，就必须按**同一口径**从几何重新栅格化：

* 真值栅格：`scripts/lib/perception_quality._load_truth_at`（与 `map_adapter` 同源）；
* 距离场：`scripts/lib/grid_geometry.distance_field_meters`；
* 分档 / 取值：`agc_perception/include/agc_perception/inflation_field.hpp`
  （`robot_radius 0.6` / `inflation_radius 1.0` / `cost_scaling 3.0`，ADR-0041）。

**未知格不造**：本工具假定几何全部被观测（离线取证的口径，不是在线运行的口径）。
「未知禁入」由 gtest（`test_planning_unknown_policy` / 合成栅格用例）守护，不靠这里。

用法：

    python3 scripts/tools/planner_replay_grid.py --map yard --out /tmp/yard.txt
    install/agc_ground/lib/agc_ground/planner_replay /tmp/yard.txt

输出格式：`resolution origin_x origin_y width height` / `w×h` 个格值 / `x y yaw` / `gx gy`。
"""

from __future__ import annotations

import argparse
import importlib.util
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'lib'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'agc_sim', 'launch'))

import grid_geometry as G  # noqa: E402
from world_map import WORLD_MAPS  # noqa: E402

_spec = importlib.util.spec_from_file_location(
    'pq', os.path.join(ROOT, 'scripts', 'lib', 'perception_quality.py'))
pq = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pq)

# 与 `inflation_field.hpp` 的 `InflationParams` 同值（ADR-0041 的三档语义）。
ROBOT_RADIUS_M = 0.6
INFLATION_RADIUS_M = 1.0
COST_SCALING = 3.0

def risk_values(truth, width, height, resolution):
    """几何真值 → `/agc/map` 的取值（0 / 1–98 / 99 / 100）。"""
    occupied = [1 if truth[y][x] else 0 for y in range(height) for x in range(width)]
    dist = G.distance_field_meters(width, height, resolution, occupied)
    values = []
    for d in dist:
        if not math.isfinite(d):
            values.append(0)
        elif d <= 0.0:
            values.append(100)
        elif d <= ROBOT_RADIUS_M:
            values.append(99)
        elif d <= INFLATION_RADIUS_M:
            span = max(1e-9, INFLATION_RADIUS_M - ROBOT_RADIUS_M)
            t = min(1.0, max(0.0, (d - ROBOT_RADIUS_M) / span))
            v = int(round(98.0 * math.exp(-COST_SCALING * t)))
            values.append(min(98, max(1, v)))
        else:
            values.append(0)
    return values


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--map', required=True, choices=WORLD_MAPS, help='生产地图名')
    ap.add_argument('--out', required=True, help='输出 txt（喂给 planner_replay）')
    args = ap.parse_args(argv)

    pq._apply_map_geometry(args.map)
    truth, _per_obstacle, width, height = pq._load_truth_at(pq.RES)
    values = risk_values(truth, width, height, pq.RES)
    spawn = pq._spawn_layout(args.map)
    if spawn is None:
        raise SystemExit('spawn_layout 缺失：无法给出起终点')
    sx, sy = spawn['start_world']
    gx, gy = spawn['goal_world']
    yaw = math.atan2(gy - sy, gx - sx)

    with open(args.out, 'w', encoding='utf-8') as f:
        f.write('%.6f %.6f %.6f %d %d\n' % (pq.RES, pq.OX, pq.OY, width, height))
        for y in range(height):
            f.write(' '.join(str(v) for v in values[y * width:(y + 1) * width]) + '\n')
        f.write('%.6f %.6f %.6f\n' % (sx, sy, yaw))
        f.write('%.6f %.6f\n' % (gx, gy))

    print('map=%s res=%.2f %dx%d start=(%.2f,%.2f,yaw=%.3f) goal=(%.2f,%.2f) '
          'free=%d inscribed=%d lethal=%d -> %s' % (
              args.map, pq.RES, width, height, sx, sy, yaw, gx, gy,
              values.count(0), values.count(99), values.count(100), args.out))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
