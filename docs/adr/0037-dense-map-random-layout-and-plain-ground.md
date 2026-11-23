<a id="top"></a>
# `dense_map` 与 `sparse_map`：压力图定位、随机布局、间距与几何正负例

> **结论**：`dense_map` 用于压力测试和几何负例。布局为固定种子的随机撒点，最小间距 `2.645 m`、实体数 `486`、撒点区 `70×70 m`。出生位是地图属性，环带判据用门控口径。`dense_map` 只承担高密度感知压力与几何**不可行负例**（不修它去「变得可通行」），可通行正例是 `sparse_map`（`sparse_survey` 场景键），两图用同一套 7 项核验器构成正负对照。

## Status

accepted（2026-11-10）

## 决策

### (a) 定位：压力图与几何负例

`src/agc_sim/config/maps/dense_map.yaml` 在 `world_map.MAP_GEOMETRY_FILES` 登记。用途是压测密排小件下的感知和安全行为，以及验证几何负例。高密度实验场景见 [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#scenarios)。演示主地图是 `yard`。

`dense_scene` 使用 `world_map: dense_map`，`expected_terminal` 为 `MISSION_FAILED` / `TIMEOUT`。该图允许几何负例出现无法通行的结果，验收边界见 [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top)。

### (b) 布局：固定种子的随机撒点

范式取自 `refs/Fast-Planner/uav_simulator/map_generator/src/random_forest_sensing.cpp`：`uniform_real_distribution` 均匀撒点 + 与已放置点做距离拒绝采样。只借鉴范式，不抄资产 / 尺度。

- 固定种子 `SEED = 20261110`，同种子同输出；随机 ≠ 不可复现。
- 尺寸 / 高度 / 朝向 / 配色 / 形状（box / cylinder）全部随机抽取。
- 最小间距 `MIN_GAP = 2.645`，撒点区 `CORE_HALF = 35.0`（`70×70 m`），实体数 `TARGET_OBSTACLES = 486`。
- 判据是**拒绝采样的下限**（不是均值），并保留「足迹不穿插」的保守外扩 `0.05 m`。
- 面积是硬约束：`70×70 m` 内 gap=2.645 的容量上限约 490；要同时保住 620 个实体只能扩到 90×90，当前不做。
- `TARGET_OBSTACLES` 取不到即**报错退出**，不静默少放。

### (c) 地表按地图派生

地图字段 `ground_style` 取值为 `layered`（默认）、`plain` 或 `untextured`，非法值拒绝运行。`layered` 保留基础世界地表，`plain` 按模型名前缀剥离地表装饰族并保留 `ground_plane` 的基层材质。`untextured` 进一步移除基层贴图，供 [ADR-0007](0007-scene-geometry-single-source-and-layout.md#top) 的 `empty_field` 使用。地表选择独立于静态障碍开关。

### (d) 出生位是地图属性

某张图上「车从哪出发」是地图事实，写进全局文件就是第二来源。

- 顶层 `car` / `target` / `own_uav` 是完整缺省；`per_map.<map>` 只写要覆盖的键（深合并一层）。
- 解析单一实现 `load_spawn_layout(world_map=…)`；`per_map` 结构无条件校验，拼错实体段拒绝运行。
- 没有逐地图出生覆盖时使用顶层坐标。
- `dense_map` 的车位为 `(-40,-6)`，目标位为 `(0,0)`，己方机位为 `(-34,-2)`，派生任务目标为 `(-2.5,0)`。车↔目标 40.45 m，己方机↔目标 34.06 m，车↔己方机 7.21 m。
- 场景不得覆盖出生位。

### (e) 环带判据用门控口径

先按 `z_gate ≥ z_top + c_clear` 移除障碍，再算环带可行率与最长连续可行弧；二维口径并列登记在 JSON 的 `two_d_feasible_pct` / `two_d_max_free_arc_deg`，**不参与 pass**。

能力收窄（如实登记）：任何「最高障碍顶 + `c_clear` ≤ 飞行高度」的地图都会 100% 通过，判据只能抓「有高于飞行高度的障碍挡在环带上」这一种情况。

### (f) 「高密度」按图立断言

| 判据 | 阈值 | 依据 |
|---|---|---|
| 实体数 | ≥ 200 | ≥ `yard` 上限（46）的 4 倍 |
| 最近邻中位数 | ≤ 3.0 m | 「密」是间距属性 |
| 水平尺寸最大 | ≤ 2.5 m | 「小障碍」 |
| 顶面高度最大 | ≤ 3.0 m | 用户裁定 |
| 复合体 | 0 个 | 不做精致建模 |

覆盖率不套用 `yard` 的 5–12%，只要求 > 0。

### (g) 地图白名单只有一份

地图清单由 `world_map.WORLD_MAP_GROUPS` 派生为 `MAP_GEOMETRY_FILES` 与 `WORLD_MAPS`。工作台、入口、测试与核查使用同一登记，`dense_map` 属于功能验证组。

> 操作规则正文：[地图设计技能](../../.agents/skills/map-design/SKILL.md)、[实验产物规范](../conventions/实验产物规范.md#top)。

<a id="scenarios"></a>
### (z) `sparse_map` 正例、`sparse_survey` 场景与几何负例

- **`dense_map` 定位收窄为高密度感知压力图 + 几何不可行负例**：486 个小障碍、面积覆盖 7.2%，压测感知的漏检/误覆盖/稳定性；同时证明规划器在几何不可行的图上**正确拒绝**而不是硬凑穿障路径。圆盘连通性核验（0.5 m 规划层、4 连通）：半径 ≤ 0.70 m 能从车位到目标、≥ 0.80 m **不能**；本车保守圆盘半径约 0.93 m，扣掉 `99` 环后最小缝 **0.246 m**（`0.5 m` 规划层分辨不了 < 1.5 m 的缝，与其自洽）。
- **`sparse_map` 是可通行正例**：`src/agc_sim/config/maps/sparse_map.yaml`，由 `scripts/tools/maps/gen_sparse_map.py` 一次性生成（固定种子 `20261114`，产物 yaml 即真源）；与 `dense_map` 同 100 × 100 m 作业区、同构件尺寸与高度档，只有数量与间距不同。
- **最小中心距按公式推导**：`D ≥ 2·r_vehicle + 2·r_inflation + δ_grid + δ_margin`，`r_vehicle = 0.933`（半对角 + 半格量化）、`r_inflation = 0.6`（`99` 环）、`δ_grid = 0.5`、`δ_margin = 0.2` ⇒ **≥ 3.765 m**，取 **4.0 m** 吸收任意航向的离散误差（外接圆 1.069 m 与半对角 0.933 m 差 0.136 m）。实测落点 150 个实体、最小中心距 **4.516 m**。
- **用核验器而不靠公式拍定**：`scripts/checks/check_sparse_map_layout.py` 7 项机械判据（最小中心距、`dense_map` 更紧、真实 footprint 膨胀后可放置、任意航向 12/16、起点→目标 4 连通 BFS、**同一判据下 `dense_map` 不可达**、最窄通道 ≥ 车需）。「同判据下一通一不通」才构成正负对照，而不是一松一紧。
- **场景键与出生位**：`sparse_survey` 是高密度实验场景键（`world_map: sparse_map`）；`sparse_scene`（车 `(-34,-6)`）与 `dense_scene`（车 `(-40,-6)`）目标均为 `(0,0)`，两者 `expected_terminal` 当前都是 `MISSION_FAILED / TIMEOUT`。
- **不可复现如实登记**：`sparse_scene` 曾到达 `TRACKING_SUCCESS`（推进 34.2 → 2.9 m、`collision_count = 0`、规划成功 53 次），但同配置多次 run 出现 `TRACKING_SUCCESS` / `MISSION_FAILED` / `IDLE` 三种结果，差异定位到**起步 footprint 是否落在碰撞格**、成因未定。单次成功不作回归判据，也不据此宣称 `dense_map` 能过或感知能力提升。
- **不做什么**：不改 `dense_map` 间距/band 让它「可通行」（它是负例）；不加 `dense_map_mode` / `planner_mode` 运行时开关；不放宽核验器判据（如「任意航向」12/16 → 6/16）；不把 `sparse_map` 通过读成 `dense_map` 也能过；不在 `sparse_map` 上宣称感知能力（只有 150 个障碍）。**被否**：把 `dense_map` 间距调到 4.0 m（推翻本篇 2.645 m、失去高密度感知用途）；把 `99` 环缩到 0.3 m（改变安全语义、推翻 [ADR-0045](0045-ground-safety-layer-self-owned.md#directional)）；只接受「规划器只在 `yard` 取证」；放宽顶层脚本上限或把生成器归档。

## 不做什么

- `dense_map` 的压力测试与 `yard` 的日常使用分开。
- **不**为某张地图开例外判据；判据是全局改，不按图开洞。
- **不**在场景层覆盖出生位。
- **不**把 `dense_scene` 的 `MISSION_FAILED` 读成能力缺陷。
- **不**把二维口径的环带可行率当运行期行为引用。
- **不**为让车直连而在撒点阶段挖通道，也不把终态改成 `TRACKING_SUCCESS`。

## Consequences

- **正面**：新图有独立出生位而不动历史基线；环带判据与运行期语义一致；「高密度」可机械判定；地图清单只有一处；随机布局可复现。
- **代价 / 限制**：`per_map` 的深合并只有一层；环带判据的证伪能力收窄；实体数从 620 降到 486（区域不变）；`plain` 地面失去地表视觉线索。
- **验证**：`scripts/checks/check_dense_map_layout.py`、`scripts/checks/check_scene_geometry.py`、`scripts/checks/self/test_scene_config_invariants.py`。

## 代码位置

- 地图真源：`src/agc_sim/config/maps/dense_map.yaml`；清单 `src/agc_sim/launch/world_map.py`
- 布局生成：`scripts/tools/gen_dense_map.py`（`SEED` / `MIN_GAP` / `CORE_HALF` / `TARGET_OBSTACLES`）
- 出生位：`src/agc_task/config/spawn_layout.yaml`（`per_map`）、`src/agc_task/launch/scene_spawn.py`（`load_spawn_layout`）
- 场景：`src/agc_task/config/scenarios.yaml`（`dense_scene`）
- 地面剥离：`src/agc_sim/launch/world_bringup.launch.py`（`_strip_ground_decor`、`ground_style`）
- 门控实现：`src/agc_ground/include/agc_ground/safety_policy.hpp`

## 参考

- 地图真源：`src/agc_sim/config/maps/sparse_map.yaml`、`dense_map.yaml`；生成器 `scripts/tools/maps/gen_sparse_map.py`；核验器 `scripts/checks/check_sparse_map_layout.py`
- 几何单一真源与高度派生：[ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)
- 感知地图表示与未知空间策略：[ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)
- 方向化安全档语义：[ADR-0045](0045-ground-safety-layer-self-owned.md#directional)
- 全局路径规划：[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)
- 并入：《高密度障碍图与出生位按地图派生》
- 并入：《`dense_map` 间距第二轮加宽》
- 并入：《高密度实验场景 `sparse_survey` 与 `dense_map` 几何负例》
