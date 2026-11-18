<a id="top"></a>
# `dense_map`：能力图定位、随机布局、间距与出生位派生

> **结论**：`dense_map` 是能力 / 压测图（不顶替演示主地图）；布局为固定种子的随机撒点，最小间距 `2.645 m`、实体数 `486`、撒点区 `70×70 m`；出生位是**地图属性**；环带判据用门控口径。

## Status

accepted（2026-11-10）

## 决策

### (a) 定位：能力 / 压测图

`src/agc_sim/config/maps/dense_map.yaml` 在 `world_map.MAP_GEOMETRY_FILES` 登记。用途是承载高密度规划实验、压测安全层在密排小件下的行为。**演示主地图仍是 `yard`**，`s04` 的终态基线不动。

场景 `dense_scene`：`world_map: dense_map`，`expected_terminal: MISSION_FAILED` / `TIMEOUT`。本图不留走廊 ⇒ 车辆无法直连到目标 ⇒ 跟踪终态几何上不可达，这是**设计意图**。

### (b) 布局：固定种子的随机撒点

范式取自 `refs/Fast-Planner/uav_simulator/map_generator/src/random_forest_sensing.cpp`：`uniform_real_distribution` 均匀撒点 + 与已放置点做距离拒绝采样。只借鉴范式，不抄资产 / 尺度。

- 固定种子 `SEED = 20261110`，同种子同输出；随机 ≠ 不可复现。
- 尺寸 / 高度 / 朝向 / 配色 / 形状（box / cylinder）全部随机抽取。
- 最小间距 `MIN_GAP = 2.645`（累积两轮 ×1.15），撒点区 `CORE_HALF = 35.0`（`70×70 m`），实体数 `TARGET_OBSTACLES = 486`。
- 判据是**拒绝采样的下限**（不是均值），并保留「足迹不穿插」的保守外扩 `0.05 m`。
- 面积是硬约束：`70×70 m` 内 gap=2.645 的容量上限约 490；要同时保住 620 个实体只能扩到 90×90，当前不做。
- `TARGET_OBSTACLES` 取不到即**报错退出**，不静默少放。

### (c) 地面按地图纯色化

新增地图级可选字段 `ground_style`，取值 `layered`（缺省）/ `plain`：

- `layered` 保留全部地表分层模型（`minimal` / `yard` / `open_field` 不变）；
- `plain` 在生成世界时按**模型名前缀**剥离地表装饰族（`road_` / `apron_` / `curb_` / `bay_` / `drain_` / `gravel_` / `green_`），只留 `ground_plane` 纯色；非法值拒绝运行。
- 用文本块剥离而非 XML 重写，避免丢注释、破坏逐字节对比。
- 纯视觉，不改物理：地表装饰不进障碍几何 / 空中安全层 / 占位栅格。

### (d) 出生位是地图属性

某张图上「车从哪出发」是地图事实，写进全局文件就是第二来源。

- 顶层 `car` / `target` / `own_uav` 是完整缺省；`per_map.<map>` 只写要覆盖的键（深合并一层）。
- 解析单一实现 `load_spawn_layout(world_map=…)`；`per_map` 结构无条件校验，拼错实体段拒绝运行。
- 未登记的地图回落顶层缺省 ⇒ `minimal` / `yard` / `open_field` 逐值不变。
- `dense_map` 坐标：车 `(-34,-6)`、目标 `(0,0)`、己方机 `(-34,-2)`；派生任务目标 `(-2.5,0)`。车↔目标 `34.53 m ≥ 30`、己方机↔目标 `34.06 m ≥ 25`、车↔己方机 `4.00 m ∈ [3,8]`。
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

地图清单一律经 `world_map.MAP_GEOMETRY_FILES` / `WORLD_MAPS` 派生，禁止在入口、测试或核查里再写死一份元组。新图不进清单 = 加了图但没被任何断言覆盖。

> 操作规则正文：[地图设计技能](../../.agents/skills/map-design/SKILL.md)、[实验产物规范](../conventions/实验产物规范.md#top)。

## 不做什么

- **不**改 `yard` / `minimal` / `open_field` 的几何、出生位、高度、地面。
- **不**改 `s04` 的主地图与终态基线；`dense_map` 不顶替演示位。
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
- 门控实现：`src/agc_ground/src/safety_shield.cpp`（`deriveRings`）

## 参考

- 几何单一真源与高度派生：[ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)
- 感知地图表示与未知空间策略：[ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)
- 方向化安全档语义：[ADR-0047](0047-directional-safety-tier-semantics.md#top)
- 全局路径规划：[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)