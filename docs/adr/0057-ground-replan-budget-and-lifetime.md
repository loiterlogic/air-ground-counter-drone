<a id="top"></a>
# 地面重规划预算与寿命：端到端硬 deadline、提交时刻打戳、逐拍寿命限速与提交门未知视界

> **结论**：规划器一次重规划受**一个**端到端单调墙钟硬预算约束（`plan_budget_s`，快照 / 预处理 / 搜索 / 优化 / 锚点回退 / 提交复核共用），超时**不发布**、不刷新旧路径戳；`/agc/ground/path` 的 `header.stamp` 与内部 `last_commit_s_` 取**同一个提交时刻**。`replan_period_s = 4.0`、`max_path_age_s = 9.0`（仿真钟、从真正提交起算），消费端按 `v·τ + v²/(2a) + margin ≤ A − age` 逐拍反解速度上界。锚点提前量按 `L = v·(τ + plan_budget) + v²/(2a) + margin` 算（不固定 2 m）。提交门的走廊判据分两档：纵向间隙只挡 `kLethal`（质量偏好，`2.0 m`），**制动视界内不得有未知**（`commit_unknown_scan_m ≈ 1.7 m`，与安全层 `swept_unknown` 同向）。

## Status

accepted（2026-11-19）

## 背景

现状不是简单的「3.0 s 预算 > 2.0 s 周期」：

1. **打戳错位**。规划器 tick 同步搜索，内部用 tick **开始**时刻做尝试与提交计时，发布的 `Path` 却用**发布时刻**打戳。一次算了 3 s，内部的 2 s 周期可能已经到点，消费端却看见一条年龄近零的「新路径」——寿命门对它失效。
2. **消费端再拿终点比实时 goal**。目标机每拍都在动，`goal_consistent_with_path` 于是一条刚发布的路径也可能立刻被拒。只调大 `max_path_age_s` 修不了这两个问题。
3. **两段预算各自为政**。`search_time_budget_s` + `optimization_time_budget_s` 是两个独立上限，锚点回退与拼接复核不在任何预算内；总耗时可以远超两者之和。
4. **固定锚点提前量**。`replan_anchor_ahead_m = 2.0` 在 1.5 m/s 下不够：等待期间车会越过尚未提交的锚点。
5. **提交门与安全层的阻挡集不同向**。规划走廊只挡 `100`、且扫到 `6 m`；安全层还挡 `99` 与未知、且按制动扫掠裁决。于是会发布「安全层一进去就挡停」的可行驶段。

## 决策

### (a) 预算管计算：一个 deadline

`plan_budget_s`（默认 `3.6 s`，单调墙钟）是**唯一**的端到端上限，覆盖快照、地图预处理、搜索、优化、锚点回退与提交复核。内部两段是它的**分配**：

| 量 | 首轮值 | 口径 |
|---|---:|---|
| `plan_budget_s` | 3.6 s | 端到端硬预算；超时整次失败 |
| `plan_budget_search_s` | 3.0 s | 搜索分配（同时夹到 `search_time_budget_s`） |
| `plan_budget_optimization_s` | 0.35 s | 优化分配 |
| `plan_budget_commit_s` | 0.25 s | 调度与交接余量；锚点回退不得吃掉它 |

- 锚点回退只拿 `remaining() − plan_budget_commit_s`，**不**另起一个完整搜索。
- 任一阶段超时 → 结果置 `kSearchTimeout`，**不发布**、不刷新旧路径戳、不发布半成品。
- 快于实时的仿真按实测 `Δsim/Δwall` 换算预算；暂停或复位后的结果必须重新校验。

### (b) 寿命管执行：提交时刻打戳 + 逐拍限速

- `Path.header.stamp` = **提交时刻**，与 `last_commit_s_` 同一个 `rclcpp::Time`。发布时刻、tick 开始时刻都不允许用来打戳。
- `replan_period_s = 4.0`（从成功提交到下一次常规启动）；`max_path_age_s = 9.0`，与消费端 `path.max_age_s` **同值**（两边不同会造出「规划器认为还有效、消费端已过期」的窗口）。
- 消费端每拍反解 `v·τ + v²/(2a) + margin ≤ A − age`：

  `v_max_life = −aτ + √((aτ)² + 2a(A − age − margin))`

  `τ = 0.2341 s`（实测 p95 `0.1841` + `0.05`），`a = 1.0 m/s²`（实测 `3.2754` 的保守下界），`margin = 0.20 m`。剩余不足裕量 → `0`（零速），不是负数、不是继续跑。
- **启动规划与开始降速必须分开**：常规换路最晚在旧路年龄 `4.0 + 3.6 + 0.25 = 7.85 s` 提交，此时 `A=9 s` 只剩 `1.15 s`，按上式车速至多约 `0.92 m/s`。若验收要求换路时保持 `1.5 m/s`，要么把常规启动提前到 `3.4 s` 或更早，要么把寿命上限提到至少 `9.6 s`；**但逐拍校验不得放松**。

### (c) 锚点提前量按预算选

`L = clamp(v·(τ + plan_budget_s) + v²/(2a) + margin, min, max)`，`v` 取**规划期间执行的速度上界**（本拍车速），不是起算瞬间的车速。

- 用 (b) 的保守执行能力，`1.5 m/s` 要约 `7.45 m`，现有 `2–3 m` 锚点不够；`replan_anchor_max_m` 因此放到 `8.0`。
- 若只验证得到 `3 m` 前缀，等待期间可先限到 `0.60 m/s`（约需 `2.83 m`）；前缀不足就提前减速或停车，从确认的当前位姿重算。
- `replan_anchor_adaptive: true` 为默认；置 `false` 才用固定 `replan_anchor_ahead_m`。

### (d) 提交门：两档走廊，阻挡集与安全层同向

提交门（`validatePath` 的 ②）分两档，**不合并成一个数**：

| 档 | 阻挡集 | 视界 | 语义 |
|---|---|---|---|
| 纵向间隙 | `kLethal`（`>=100`） | `corridor_max_scan_m = 6.0 m` | **质量偏好**：与搜索内同一口径，阈值 `corridor_clearance_m = 2.0 m` |
| 可停性 | `kLethal` + `kUnknown` | `commit_unknown_scan_m ≈ 1.7 m` | 制动视界内不得有未知；未知 = 没证明能停住 |

- `1.7 m ≈ v_cap·τ + v_cap²/(2a) + margin = 1.5·0.2341 + 1.125 + 0.20`。
- **不**把未知档抬到 `6 m`：探索前沿永远有未知，抬上去会让前沿推进无法规划。
- 搜索内的乐观近似仍只挡 `kLethal`（`corridorClearance(..., block_unknown=false)`）；**发布与近场执行**用 `true`。两者是同一个几何定义 + 同一份栅格分类，差别只在未知格是否参与阻挡。
- 原地旋转段不套平移的纵向门槛，由旋转扫掠裁决（与安全层一致）。
- `99` 的处置不变：走廊里不算阻挡（膨胀环会让 `dense_map` 无解），footprint 里挡（车心进入即擦碰）。

### (e) 净空的横向口径：车体边缘，不是 2 m

- 车体半宽 `0.28545 m`；`0.50 m` 规划栅格的格心模型量化余量 `q = 0.50/√2 = 0.354 m`。规划 `footprint_margin = 0.3536 m` **数值上已基本用完这笔量化预算**，不能再把它算作跟踪余量。
- 格心模型下，直行带半宽 = `0.28545 + 0.354 + 定位/跟踪/航向角点误差预算`；若误差预算取 `0.20 m`，两侧以阻挡格心计约需 `1.68 m`。直接对占用格方形做几何检测则不再加 `q`，同一误差预算下真实边界间宽度约 `0.97 m`。**这是两种表示，不是两层叠加。**
- `clearance_target_m = 1.2 m` 保留为**软偏好**；`0.20 m` 的误差预算必须用实测误差包络替换后才能写进硬判据。

### (f) 制动力：区分实测与可保证执行能力

安全层配置 `τ = 0.1841 s`、`a = 3.2754 m/s²`（`1.5 m/s` 名义停车距离约 `0.62 m`）是**实测名义值**，其中 `τ` 是 p95 不是最坏上界。执行预算用 `a = 1.0 m/s²`、`τ = 0.2341 s`，得 `1.48 m`，加 `0.20 m` 纵向裕量得 `1.68 m`。

**整链实测复核**（`sparse_survey`、`backend:=full`、headless、seed 0，`check_safety_calibration.py`）：`a_brake` 有效样本 6 个（`v_settle ≥ 1.2 m/s`）= 3.273 / 3.274 / 3.596 / 3.952 / 3.997 / 4.040 m/s²，中位 **3.774**、最小 **3.273**——与配置的 `3.2754` 一致，取最小值的方向（安全）成立。`t_react` 有效样本 3 个 = 0.143 / 0.159 / 0.159 s，最大 **0.159 s**，低于配置的 `0.1841`（p95）。

**结论**：`a = 1.0`、`τ = 0.2341` 这组执行预算**仍在实测值的保守一侧**（比实测最小 `a` 低 3.27 倍、比实测最大 `τ` 高 0.075 s），因此作为**执行预算**保留，不因实测而收紧；它仍不是实测安全证明。

这个算式**不替代**原有 `2.0 m` 硬门，也不是实测安全证明；整链最坏延迟、降速期间的实际速度与制动下界仍需实测。

## 不做什么 / 被否方案

- **把规划器全向离障抬到 2 m** —— 否因：会造出全向 2 m 禁行区（[ADR-0047](0047-directional-safety-tier-semantics.md#top) 的教训），且与「净空是方向化的」直接冲突。
- **下调 `d_collision` / `corridor_clearance_m` 换取通行** —— 否因：那是拿安全判据补规划的账。
- **超时后重发旧路径并改戳** —— 否因：把「没算出来」伪装成「刚算出来」，寿命门随之失效。
- **未知档扫到 `corridor_max_scan_m`** —— 否因：探索前沿永远有未知，会让前沿推进永远失败。
- **规划器内起异步候选线程** —— 本轮不做：单线程 + 硬预算已能给出「旧前缀有界执行」的可证语义；异步候选与伴随有效性消息作为独立提案，须同时改 [ADR-0013](0013-ground-planning-path-contract.md#top) 与 [ADR-0053](0053-ground-replan-anchor-continuity.md#top) 的提交语义。

## Consequences

- **正面**：寿命门的时钟与语义一致（提交时刻起算）；一次超时不会伪装成新路径；换路不再靠急停收场；锚点提前量随速度自适应；发布的可行驶段不会一进安全层就被挡停。
- **代价 / 限制**：`max_path_age_s = 9 s` 意味着临近截止必须预减速，**不承诺**一次整轮超时后还能不停；`commit_unknown_scan_m` 只覆盖制动视界，`6 m` 外的未知仍可能让车在下一拍被安全层拦停（那是安全层的职责，不是提交门的）。
- **实测替换（`0.20 m` → `0.43 m`）**：整链跟踪横向误差 `|e_y|`（`sparse_survey`、`full`、headless、seed 0、`n = 3431` 拍、口径 `ground_lateral_ey_v1`）实测 `p50 = 0.072`、`p95 = 0.429`、`max = 1.084 m`。纵向裕量取 **p95 = 0.43 m**（覆盖尾部主体，不用 max：max 含换路瞬间的一次性跳变）。原 `0.20 m` 低估一倍以上，`1.48 + 0.20 = 1.68 m` 相应变为 `1.48 + 0.43 = 1.91 m`，仍小于既有 `2.0 m` 硬门——**硬门不变**。
- **未决**：异步候选工作者未实现；`p95` 只来自 `sparse_survey` 一个场景，`yard` / `dense_map` 的包络未测。
- **已实测确认**：`a = 1.0 m/s²` 与 `τ = 0.2341 s` 经整链标定，落在实测值的保守侧（实测 `a` 最小 3.273、`τ` 最大 0.159 s），作为执行预算维持不变。
- **产物字段**：`summary.json` 的 `ground_motion_metrics.lateral_error_m`（`n` / `mean` / `max` / `p50` / `p95`，口径 `ground_lateral_ey_v1`）由 `run_logger` 从 `/agc/ground/path` + `/agc/ground/odom` 现算，投影口径与 `pursuit.reference` 同式（线段投影 + 车体系横向分量）。只统计车在路径 5 m 内的拍；样本为空时输出 `null`，不用 0 冒充。

## 代码位置

- `src/agc_ground/src/hybrid_astar_se2_planner.cpp`：`plan_budget_*` 声明与 tick 内的 `remaining()` / 端到端超时判定；`publishPath(result, stamp)` / `publishDegeneratePath(stamp)` 的提交时刻打戳；`anchorAheadFor`（锚点提前量）。
- `src/agc_ground/include/agc_ground/planner_engine.hpp`：`validatePath` ② 的两档走廊。
- `src/agc_ground/include/agc_ground/footprint_checker.hpp`：`corridorClearance(..., block_unknown)`。
- `src/agc_ground/include/agc_ground/planner_types.hpp`：`commit_unknown_scan_m`。
- `src/agc_rl/agc_rl/path_consumer.py`：`path_life_speed_limit`、`pilot_binding_ok`。
- `src/agc_rl/agc_rl/inference_node.py`：逐拍寿命限速接线、领航点版本绑定、`_path_progress_s`。
- `src/agc_ground/config/ground.yaml`：`plan_budget_*` / `replan_*` / `max_path_age_s` / `commit_unknown_scan_m` / `replan_anchor_*`。
- `src/agc_rl/config/rl.yaml`：`path.max_age_s` / `path.life_*`。
- 测试：`src/agc_ground/test/test_planner_algorithms.cpp`（`PlannerCorridor.UnknownBlocksOnlyWhenCommitGateAsks`、`PlannerCommitGate.*`）；`src/agc_rl/test/test_path_consumer.py`（寿命限速与绑定）。
