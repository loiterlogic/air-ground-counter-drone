<a id="top"></a>
# 地图几何的两极：`sparse_map` 作可通行正例，`dense_map` 作几何不可行负例

> **结论**：密图是**几何不可行负例**、稀疏图是**可通行正例**，两者用同一套判据构成对照；稀疏图的整链到达发生过但不可稳定复现，如实登记。

## Status

accepted（2026-11-14）

## 背景

[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top) 落地地面全局规划器后，`dense_map` 上暴露了一个**地图与车体几何的矛盾**，且它无法通过调规划器解决：

```text
dense_map 最小障碍中心距 = 2.646 m（ADR-0037）
ADR-0041 的 99 环每侧 0.6 m ⇒ 每道缝被吃掉 1.2 m
剩余自由带 0.25–0.85 m，而本车需要 0.93 m（半对角 + margin）
0.5 m max-pool 再量化掉剩余部分
```

圆盘连通性扫描（0.5 m 规划层，4 连通）：

| 圆盘半径 | 能否从车位到目标 |
|---|---|
| ≤ 0.70 m | 能 |
| ≥ 0.80 m | **不能** |

本车需要 0.93 m ⇒ **`dense_map` 在当前 band 语义下对本车不可通行**。

这与 [ADR-0047](0047-directional-safety-tier-semantics.md#top) 已登记的事实一致：
「0.5 m 规划层分辨不了 < 1.5 m 的缝」，用户裁定的验收下限是「≥ 1.5 m 间隙」，
而 `dense_map` 的最小缝在扣掉 99 环后是 0.246 m。

**问题**：规划器的出口判据要求「多障碍绕行」的整链证据，而在该图当前语义下**不可能**。并且若只有一张能力图，规划器「失败」与「规划器坏了」无法区分。

## 决策

### (a) `dense_map` 的定位收窄为**高密度感知压力图 + 几何不可行负例**

它的价值不是"证明车能过"，而是：

1. **感知压力**：486 个小障碍、面积覆盖 7.2%，压测感知的漏检/误覆盖/稳定性（ADR-0035–0043 的全部指标在这张图上量）；
2. **负例**：证明规划器在**几何不可行**的地图上**正确拒绝**而不是硬凑一条穿障路径。

规划器在 `dense_map` 上失败是**正确行为**，不得记为缺陷。

### (b) 新增 `sparse_map` 作**可通行正例**

`src/agc_sim/config/maps/sparse_map.yaml`，由 `scripts/tools/maps/gen_sparse_map.py` 一次性生成
（固定种子 `20261114`，产物 yaml 是唯一来源）。

与 `dense_map` 的**唯一变量是障碍密度**：同 100×100 m 作业区、同目标 `(0,0)`、
同出生位 `车 (-34,-6) / 己方机 (-34,-2)`、同构件尺寸与高度档。

### (c) 最小中心距**按公式推导**，不靠"看着挺空"

```text
D_center >= 2·r_vehicle + 2·r_inflation + δ_grid + δ_margin
```

| 项 | 值 | 依据 |
|---|---|---|
| `r_vehicle` | 0.933 m | `hypot(0.5037, 0.28545) + 0.3536`（半对角 + 半格量化） |
| `r_inflation` | 0.6 m | ADR-0041 的 `99` 环半径 |
| `δ_grid` | 0.5 m | 规划层格宽（max-pool 量化） |
| `δ_margin` | 0.2 m | 额外安全裕量 |

⇒ `D_center >= 3.765 m`。**取 4.0 m**，留 0.235 m 吸收「任意航向」的离散误差
（外接圆 1.069 m 与半对角 0.933 m 之间还有 0.136 m 的航向依赖）。

实际落点：150 个实体，实测最小中心距 **4.516 m**（> 3.765 m）。

### (d) 用核验器而非公式拍定实际值

`scripts/checks/check_sparse_map_layout.py` 的 7 项机械判据：最小中心距 ≥ 公式下限、`dense_map` 更紧（负例对照仍成立）、真实 footprint 膨胀后可放置、**任意航向** ≥ 12/16 可放、起点→目标连通（4 连通圆盘 BFS）、`dense_map` 在同一判据下**不可达**、最窄通道宽度 ≥ 车需。

其中「`dense_map` 同判据不可达」是关键：**同一套判据**下 `sparse_map` 通、`dense_map` 不通，才证明两者构成正 / 负对照，而不是「一个松一个紧」。

### (e) 场景：`sparse_scene` 与 `dense_scene` 成对

`sparse_scene`（`world_map: sparse_map`）与 `dense_scene`（`world_map: dense_map`）
**逐值相同**的出生位与任务参数，唯一变量是障碍密度。

两者的 `expected_terminal` 当前都是 `MISSION_FAILED / TIMEOUT`。

### (f) 整链实测结果与**不可复现**的如实登记

`sparse_scene`（`backend:=full`，GUI）曾到达 **`TRACKING_SUCCESS`**：车从 34.2 m 推进到 2.9 m，`collision_count = 0`，规划成功 53 次（31.6–33.9 m 路径），安全层有 `SLOW` / `STOP_COLLISION` 转换但**未绕过**。

**但同配置的多次 run 得到 `TRACKING_SUCCESS` / `MISSION_FAILED` / `IDLE` 三种结果**，因此单次成功**不足以**作为回归判据。差异定位到**起步 footprint 是否落在碰撞格**：

| 核对项 | 失败 run | 成功 run |
|---|---|---|
| 参数快照 / `t_max_s` / `d_track_m` / 地图 / commit / seed | **逐字节相同** | **逐字节相同** |
| 规划成功次数 | 4 | 53 |
| 主要失败原因 | `start_collision`（起始 footprint 落在碰撞格）× 35、`goal_not_free`、`odom_valid_false` | `odom_stale`、`start_not_free` |

规划器按「起点即碰撞」**正确拒绝**（1 ms 返回），于是一次都规划不出来，车推进不了 ⇒ 攒不满 dwell ⇒ 到时限判 `TIMEOUT`。**`TIMEOUT` 是下游症状，不是病因。**

至于两次起步状态为何不同（同 seed、同出生位），**当前证据不足以定因**：失败 run 的 `odom_valid_ratio` 更低，提示起步阶段地图 / 里程计新鲜度更差、起点格被邻域膨胀覆盖的窗口更长。**这属未定位项，不得写成「已知原因」，也不得用「重跑一次就好」掩盖。**

**如实解读（不得夸大）**：

- 这一轮证明了「规划器 → 路径话题 → 既有消费者 → 车」整链**真的跑通了**，且车**实际绕过障碍**到达跟踪圈；
- **不得**据此宣称 `dense_map` 也能过（两者几何不同，`dense_map` 仍是负例）；
- **不得**据此宣称感知能力提升：`sparse_map` 只有 150 个障碍，感知压力远低于 `dense_map`；
- `sparse_scene` 的 `expected_terminal` 仍是 `MISSION_FAILED`，与实测终态**不一致**，属**待裁定项**（未决 #1）。

## 不做什么

- **不改 `dense_map` 的间距 / band 语义**让它"变得可通行"。它是负例，不是待修的图。
- **不新增 `dense_map_mode` / `planner_mode` 等运行时开关**。
- **不为了 `sparse_map` 通过而放宽核验器判据**（如把「任意航向」从 12/16 降到 6/16）。
- **不把 `sparse_map` 的通过读成"`dense_map` 也能过"**：两者是不同几何。
- **不在 `sparse_map` 上宣称感知能力**：它只有 150 个障碍，感知压力远低于 `dense_map`。

**被否方案**：

- **调 `dense_map` 的间距到 4.0 m** —— 被否：会推翻 ADR-0037（用户 2026-11-12 裁定的 2.645 m），
  且失去高密度感知压力图的用途。一张图不能同时承担"高密度感知"与"可通行规划"。
- **调 `dense_map` 的 band 语义（`99` 环缩到 0.3 m）** —— 被否：`99` 是 ADR-0041 的安全膨胀，
  缩它会改变安全语义；且会推翻 ADR-0047 的方向化定档结论。
- **接受"规划器只在 `yard` 上取证"** —— 被否：`yard` 主场景车位到目标 12.5 m 直线上
  **没有任何障碍**，测不到绕障；`s19` 的 goal 在感知覆盖外（39.8 m > 28.28 m）。
- **放宽「顶层脚本 ≤ 12」的上限来放 `gen_sparse_map.py`** —— 被否：该上限是防平铺护栏，
  每加一个就提一次等于取消护栏。改为归入 `scripts/maps/`。
- **把生成器当成一次性脚本归档掉** —— 被否：它仍是长期作者工具（与 `gen_dense_map.py` 同级），
  放 archive 等于宣称退役。

## Consequences

### 正面

- 规划器有了**正/负双向证据**：`sparse_map` 必须成功（34.20 m 绕障路径，曲率 0.45），
  `dense_map` 必须显式失败。两者一起排除了"一律失败"与"一律成功"两种退化。
- 最小中心距第一次是**推导出来的**（3.765 m）而不是试出来的，且有核验器守它。
- `dense_map` 的定位被收窄到它真正能证明的东西，不再被误读成"通行能力图"。

### 代价 / 限制（如实登记，不得据此宣称能力）

- **`sparse_map` 不是 `dense_map` 的替代**：它的感知压力只有 150 个障碍，
  不能用于 ADR-0035–0043 的任何感知指标。
- **`sparse_scene` 的整链到达是「实测发生过、但不可稳定复现」**（见 (f)）：同配置多次 run 分别得到
  `TRACKING_SUCCESS` / `MISSION_FAILED` / `IDLE`，差异出在**起步 footprint 是否落在碰撞格**，成因未定位
  ⇒ 单次成功不足以作为回归判据，也**不得**据此说「`sparse_scene` 已可达」。
- **`sparse_map` 的"任意航向"判据是 12/16 而非 16/16**：留了 4 个航向的余量，
  因为外接圆口径（1.069 m）比半对角（0.933 m）保守 —— 真实车体不是圆盘。
- 地图作者工具统一在 `scripts/tools/maps/`（[ADR-0052](0052-script-single-tree-and-base-lib.md#top)）。

### 未决（不得靠默认值掩盖）

| # | 未决项 | 归宿 |
|---|---|---|
| 1 | `sparse_scene` 的 `expected_terminal` 何时改为 `TRACKING_SUCCESS` | 已实测到达一次但**不可稳定复现**（见 (f)）；改期望值是独立裁定。**前置条件**：先定位「起步 footprint 落在碰撞格」的成因并让它稳定通过，否则等于把期望绑在一次侥幸上 |
| 2 | 是否需要一张「目标在感知覆盖内 + 路径有障碍」的专用整链场景 | `sparse_scene` 的可复现性未解决前**建议做**（属独立决策，不在本篇） |

## 代码位置

- 地图真源：`src/agc_sim/config/maps/sparse_map.yaml`、`dense_map.yaml`
- 生成器：`scripts/tools/maps/gen_sparse_map.py`（固定种子，产物 yaml 即真源）
- 核验器：`scripts/checks/check_sparse_map_layout.py`（7 项机械判据）、`scripts/checks/check_dense_map_layout.py`
- 场景：`src/agc_task/config/scenarios.yaml`（`sparse_scene` / `dense_scene`）

## 参考

- 地图几何：[ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)（单一真源）、
  [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top)（按地图派生出生位）、
  [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top)（随机撒点范式）、
  [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top)（`dense_map` 间距）
- 规划与安全：[ADR-0041](0041-geometry-metadata-instances-and-risk-map.md#top)（风险分档与 `99` 环）、
  [ADR-0047](0047-directional-safety-tier-semantics.md#top)（0.5 m 层分辨不了 < 1.5 m 的缝）、
  [ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)（规划器与它的走廊判据）
- 规范：[路线分支治理](../conventions/路线分支治理.md#rule)、
  [包边界 #layers](../conventions/包边界.md#layers)
- 生成器：`scripts/tools/maps/gen_sparse_map.py`（本图的作者工具）
- 核验器：`scripts/checks/check_sparse_map_layout.py`（7 项机械判据）
