<a id="top"></a>
# 高密度障碍图与出生位按地图派生

> **结论**：`dense_map` 是能力 / 压测图（不顶替演示主地图）；出生位从全局配置升格为**地图属性**（`spawn_layout.per_map`）；环带判据改为**垂直门控口径**；「高密度」由按图立的断言 (r) 判定。

## Status

accepted（2026-11-10；布局与间距数值由 [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top) / [ADR-0044](0044-dense-map-second-gap-widening.md#top) 更新）

## 背景

需要一张「小障碍高密度」图，用于压测地面安全层在密排小件下的行为，并承载高密度规划实验。落地时暴露出三条与「高密度铺满」直接冲突的既有事实：

1. **出生位是全局的**：一处定义车 / 目标 / 己方机，所有地图所有场景共用，核查 (g) 也用同一组坐标判**每一张**图。把全局值改成为密图服务，会同时改掉 `yard` / `minimal` / `open_field` 的出生位与全部历史基线。
2. **核查 (i) 不建模垂直门控**：安全层在 `z_gate ≥ z_top + c_clear` 时**根本不把该障碍放进圆盘集**，而 (i) 是**纯二维圆盘**口径。密图上 14 m 高度下 100% 障碍被门控移除，二维口径却算出环带可行率 0% ⇒ 判据与运行语义不符。
3. **「不留走廊」与跟踪终态互斥**：地面规划是占位直连（不避障），而 `TRACKING_SUCCESS` 要求车接近目标到 `d_track`；不留走廊时车在很小行程比例处即进碰撞档停车 ⇒ 跟踪终态**几何上不可达**。

## 决策

### (a) `dense_map` 的定位

`src/agc_sim/config/maps/dense_map.yaml` 在 `world_map.MAP_GEOMETRY_FILES` 登记。定位是**能力 / 压测图**：承载高密度规划实验 + 压测 `collision_monitor` 在密排小件下的行为。**演示主地图仍是 `yard`**，`s04` 的终态基线不动。

布局范式（随机撒点 70×70、固定种子）与间距 / 实体数（2.645 m / 486）由 [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top) 与 [ADR-0044](0044-dense-map-second-gap-widening.md#top) 承载，本篇不复述；现行值跑 `scripts/checks/check_dense_map_layout.py` 读 JSON。

### (b) 出生位升格为**地图属性**

某张图上「车从哪出发」是**地图事实**，写进全局文件就是第二来源。

- 顶层 `car` / `target` / `own_uav` 仍是**完整缺省**；`per_map.<map>` **只写要覆盖的键**（深合并一层）；
- 解析口径单一实现：`load_spawn_layout(world_map=…)`；
- `per_map` 的**结构无条件校验**（拼错实体段一律拒绝运行，不必等到选中那张图）；
- 未在 `per_map` 登记的地图 → 回落顶层缺省 ⇒ `minimal` / `yard` / `open_field` **逐值不变**；
- `main.launch.py` 与 `check_scene_geometry.py` (g) 都走这一条路径（核查不再拿 `yard` 的出生位去验别的图）。

`dense_map` 坐标：车 **(−34,−6)**、目标 **(0,0)**、己方机 **(−34,−2)**；派生任务目标 **(−2.5, 0)**。三条设计目标全部满足且未放宽判据：车↔目标 34.53 m ≥ 30、己方机↔目标 34.06 m ≥ 25、车↔己方机 4.00 m ∈ [3, 8]。

### (c) 环带判据改为**门控口径**

判据换成运行期真实生效的那条：先按 `z_gate ≥ z_top + c_clear` 移除障碍，再算环带可行率与最长连续可行弧。二维口径（旧判据）**并列登记**在 JSON 的 `two_d_feasible_pct` / `two_d_max_free_arc_deg`，**不参与 pass**。

- **为什么改**：判据与实现不符会让「核查绿了但运行期不成立」（或反之），两者都是证据失真。
- **能力收窄（如实登记，不得外推）**：改为门控口径后，任何「最高障碍顶 + `c_clear` ≤ 飞行高度」的地图都会自动 100% 通过 ⇒ (i) **从此只能抓「有高于飞行高度的障碍挡在环带上」这一种情况**，不再能证伪「二维圆盘把空域吃光」。要看那一面，读 `two_d_*` 两列。
- **历史值仍可追溯**：`yard` 的旧百分比都是二维口径值，现由 `two_d_feasible_pct` 列承载。

### (d) 场景 `dense_scene` 作为本图消费者

`world_map: dense_map`、`expected_terminal: MISSION_FAILED` / `TIMEOUT`。场景 id 用短名（用户裁定），语义由场景段注释承载。**为什么是 `MISSION_FAILED`**：本图不留走廊，车进不去 ⇒ 跟踪终态几何上不可达，这是**设计意图**（写成 `TRACKING_SUCCESS` 会让回归永远红着）。场景**不覆盖出生位**——随地图派生（见 (b)）。

### (e) 断言 (r)「高密度」——第一次可判定

此前没有断言能判「高密度」：(o) 是 `yard` 专属，套用到密图会直接判超标。故**按图**立独立断言：

| 判据 | 阈值 | 依据 |
|---|---|---|
| 实体数 | ≥ **200** | ≥ `yard` 上限（46）的 4 倍 —— 「高密度」不是「稍多几个」 |
| 最近邻中位数 | ≤ **3.0 m** | 「密」是**间距**属性，不是数量属性 |
| 水平尺寸最大 | ≤ **2.5 m** | 「小障碍」 |
| 顶面高度最大 | ≤ **3.0 m** | 用户裁定「不要超过 3 m」 |
| 复合体 | **0** 个 | 「不需要做的太精致」的量化形态 |

覆盖率**不套用** `yard` 的 5–12%（那是 `yard` 专属），只要求 > 0。

### (f) 地图白名单只有一份

地图清单一律经 `world_map.MAP_GEOMETRY_FILES` / `WORLD_MAPS` 单一来源派生，**禁止**在入口、测试或核查里再写死一份元组。新图若不进这份清单，就是「加了图但没被任何断言覆盖」的静默缺口。

## 不做什么

- **不**改 `yard` / `minimal` / `open_field` 的任何几何、出生位、高度值（逐值不变）。
- **不**改 `s04` 的主地图与终态基线；`dense_map` 不顶替演示位。
- **不**为某张地图开例外（不写「`dense_map` 豁免 (i)」之类）：判据是**全局改**，不是按图开洞。
- **不**在场景层覆盖出生位（单一来源不变）。
- **不**把 `dense_scene` 的 `MISSION_FAILED` 读成能力缺陷：它是设计意图。
- **不**把「二维口径的环带可行率」当运行期行为引用。

## Consequences

- **正面**：新图有独立的出生位而不动历史基线；环带判据与运行期语义一致；「高密度」首次可机械判定；地图清单只有一处。
- **代价 / 限制**：(i) 的证伪能力收窄（见 (c)）；`per_map` 的深合并只有一层，跨层组合需显式写全。
- **验证**：`scripts/checks/check_dense_map_layout.py`（命名 / 间距 / 密度 / 出生净空 / 环带门控口径）、`scripts/checks/check_scene_geometry.py`（(g) 出生净空、三图一致）、`scripts/checks/self/test_scene_config_invariants`（白名单单一来源）。

## 代码位置

- 地图真源：`src/agc_sim/config/maps/dense_map.yaml`；清单 `src/agc_sim/launch/world_map.py`
- 出生位：`src/agc_task/config/spawn_layout.yaml`（`per_map`）、`src/agc_task/launch/scene_spawn.py`（`load_spawn_layout`）
- 场景：`src/agc_task/config/scenarios.yaml`（`dense_scene`）
- 门控实现：`src/agc_ground/src/safety_shield.cpp`（`deriveRings`）
- 核查：`scripts/checks/check_dense_map_layout.py`、`scripts/checks/check_scene_geometry.py`

## 参考

- 地图布局与间距：[ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top)、[ADR-0044](0044-dense-map-second-gap-widening.md#top)
- 几何单一真源与高度派生：[ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)
- 感知地图表示与未知空间策略：[ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)
- 方向化安全档语义（环带门控的运行期口径）：[ADR-0047](0047-directional-safety-tier-semantics.md#top)
