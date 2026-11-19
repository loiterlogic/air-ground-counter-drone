<a id="top"></a>
# 地面重规划连续锚点：保留经复核的旧路径前缀 + 锚点起算的新后缀，拼接后统一复核

> **结论**：重规划以「旧已提交路径投影点 + 2 m 提前量」为锚点，桥段与以锚点起算的新后缀合为一条完整路径，拼接后走与规划器相同的发布前复核；任何不成立即回退当前位姿重算；默认为开，`replan_anchor_enabled: false` 即退出该路径。

## Status

accepted（2026-11-18）

## 背景

现行主链每次重规划都把实时车位姿当 `PlannerSnapshot.start`，因此目标位移、地图刷新或周期到期都会让路径首段在车头前跳向另一条线：速度骤降、方向突变，且旧路径实际上仍有一段几何可用。

路径契约要求 `/agc/ground/path` 整条替换、失效即零速、不得沿用旧路径；所以不能把规划起点向前平移后直接发布裸后缀 —— 消费者会看到一条从车头「跳开」的路径，安全层也无法证明车到后缀首点的连接段。

## 决策

### (a) 锚点 = 旧**已提交**路径投影点 + 提前量

- 缓存最近一次成功发布的完整路径与累计弧长表，以 `path_revision` 记世代。
- 投影到**线段**而非最近离散点；在有上一进度时，只在 `[s_prev − replan_track_back_m, s_prev + replan_track_fwd_m]`（1.0 / 6.0 m）内搜索，横向误差与切线航向共同排除折返、平行支路（默认上限 **0.60 m** / 1.2 rad）。
- **横向阈值是「车还算不算在这条线上」的判据，不是跟踪精度指标**：跟踪律在 1.3–1.5 m/s 下的稳态横向误差本身就在 0.1–0.3 m 量级，取 0.35 m 会把「正常跟线但有一点偏差」判成投影不可信，于是每次重规划都退回当前位姿重算 —— 那正是轨迹跳变的来源。0.60 m 仍能排除平行支路（`sparse_map` 最小中心距 4.5 m），又不与跟踪误差同量级。
- 本地图中 `Δs = 0` 且 `|Δyaw| ≥ 1e-3` 的点串是**原地旋转**：锚点不得跨过尚未执行的旋转段（`rotation_barrier`）。
- `s_anchor = s_proj + L`，`L = clamp(v·(τ + plan_budget_s) + v²/(2a) + margin, min, max)`，`v` 取**规划期间执行的速度上界**（本拍车速），`τ = 0.2341 s`、`a = 1.0 m/s²`、`margin = 0.20 m`、范围 `[1.0, 8.0]`。`1.5 m/s` 时约 `7.45 m` —— 固定 2 m 会让车在等待期间越过尚未提交的锚点。`replan_anchor_adaptive: true` 为默认，置 `false` 才用固定 `replan_anchor_ahead_m`。见 [ADR-0057](0057-ground-replan-budget-and-lifetime.md#top)。
- 拒绝条件：投影不可信、锚点之后旧路径剩余 < `replan_anchor_min_remaining_m`（3.0 m）、旋转屏障、桥段命中阻挡或未知、路径已超 `max_path_age_s`、跨 episode、恢复/拼接失败后未重新提交。

### (b) 输出是「桥段 + 新后缀」的一条完整路径

- 桥段 = 旧路径 `[s_proj, s_anchor]`，按 `replan_anchor_bridge_step_m`（0.1 m）重采样，保留原地旋转点；后缀 = 以锚点位姿（航向 = 旧路径切线）为 start 的完整规划。
- 拼接处去重并统一「每点航向 = 到下一段方向」；接缝切线夹角超过 `seam_heading_tol_rad`（0.15 rad）即拒绝。锚点与后缀首点不一致 → 拒绝，不用直线补洞。
- **任何拼接失败都不发布半成品**：退回当前位姿重算，且本次总预算内共用剩余时间（不连跑两个完整搜索）。
- 拼接后路径走**与规划器相同**的发布前复核（footprint → 走廊 → 曲率 → 时间参数化，起速取真实车速），不在节点里另写更松的检查。

### (c) 提交门与触发语义

- `last_attempt`（尝试）与 `last_commit`（成功发布）分开：失败只影响重试节拍，不刷新已提交路径的寿命；也不重发旧路径改戳。
- 锚点仅在「已提交路径存在、未 suspend、`age ≤ max_path_age_s`」时尝试；目标位移 / 周期 / 远场地图变化允许复用**重新证明有效**的前缀。路径超龄 → 必从当前位姿重算。
- 锚点尝试失败（后缀失败 / 接缝 / 复核不过）即对本世代 `anchor_suspend`，下一次从当前位姿重算；进入 `GROUND_APPROACH` 的新 episode 清空路径前缀。
- 规划器仍单线程同步（快照由拓扑保证）。每次尝试受**单个端到端硬预算** `plan_budget_s` 约束（搜索 / 优化 / 锚点回退 / 提交复核共用），超时即整次失败、**不发布**、不刷新已提交路径的寿命；提交成功的 `Path.header.stamp` 就是提交时刻。见 [ADR-0057](0057-ground-replan-budget-and-lifetime.md#top)。
- 「后台算候选、前台只走仍有效的已提交前缀」需要异步候选工作者与伴随有效性消息，当前**不在**实现范围；单线程 + 硬预算给出的是「旧前缀有界执行、过期结果零接受」的可证语义。引入异步须同时改本篇与 [ADR-0013](0013-ground-planning-path-contract.md#top) 的提交语义。

### (d) 灰度与参数

`replan_anchor_enabled` 默认 `true`，置 `false` 即退回逐次当前位姿重算；全部数值在 `hybrid_astar_se2_planner` 节点本地段，节点声明与 `ground.yaml` 键一一对应（参数映射核查脚本强制）。

### (e) 整链实测登记：锚点生效度与当前瓶颈

`sparse_survey`（`sparse_map`、`backend:=full`、headless、seed 0）实测锚点接受率与运动连续性：

| 工况 | 锚点接受 / 尝试 | 累计路程 | 有效运动窗口 |
|---|---|---|---|
| `replan_anchor_max_lateral_error_m = 0.35` | 5 / 87 | 13.1 m | 21 s |
| 同上 `= 0.60` | 5 / 101（`lateral` 拒绝 29 → 0） | **42.8 m** | 49 s |

放宽横向阈值后，运动路程提升 3.3 倍、`lateral` 拒绝清零，证明「保留旧前缀」这条链是轨迹连续性的有效杠杆。

**当前瓶颈不在锚点，而在感知把地面车自身写进了 `/agc/map`**：下视相机不排除本车，车的 1.0 × 0.57 m 轮廓被判为障碍，于是规划器 `start_collision`、安全层 `corridor d=0.000 < emergency`，车被钉在原地直至 TIMEOUT（实测单次 run 内 2146 拍 `start_collision`、位置恒定不变）。这条与锚点无关，属感知层的独立决策，不得在本篇内改判。

## 不做什么 / 被否方案

- **裸后缀** —— 否因：消费者从首点起算，会看到路径离开车体；安全层无法证明连接段。
- **超龄路径仍做锚点** —— 否因：旧路径已过契约寿命，前缀几何不能作为安全依据。
- **拼接失败时发布锚点起算的后缀** —— 否因：那是半成品，等价于跳线。

## Consequences

- **正面**：重规划不再把整条路径首段换掉；路径首段方向跳变与速度骤降有望下降；失败可归因（`anchor_mode` / `anchor_reject` / `bridge` / `seam`）。
- **代价 / 限制**：每次重规划多一次短后缀搜索与整条复核；锚点失败会 suspend 一个世代；前缀复用要求当前地图上重新复核通过。
- **验证**：`test_path_continuity`（投影 / 限界 / 旋转屏障 / 拼接 / 桥段分类 / 确定性）；`planner_replay --anchor` 在 `yard` / `sparse_map` 上输出桥段与拼接复核；运行图证据见 planner status 的 `anchor_*` 字段。

## 代码位置

- `src/agc_ground/include/agc_ground/path_continuity.hpp`：`buildArcLengthTable` / `projectOntoPath` / `selectAnchor` / `extractByArcLength` / `assemblePath` / `classifySweep`。
- `src/agc_ground/src/hybrid_astar_se2_planner.cpp`：`prepareAnchor` / `commitPath` / `clearCommittedPath` / `needReplan`（attempt/commit 分离）/ `publishStatus`（`anchor_*`、`path_revision`）。
- `src/agc_ground/config/ground.yaml`：`replan_anchor_*` / `replan_track_*`。
- `src/agc_ground/test/test_path_continuity.cpp`、`src/agc_ground/test/planner_replay.cpp`。

## 参考

- 路径契约：[ADR-0013](0013-ground-planning-path-contract.md#top)；主链规划与重规划判据：[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)(h)。
- 语义边界以[硬约束](0020-package-boundaries-and-runtime-topology.md#hard-constraints)与 [ADR-0045](0045-ground-safety-layer-self-owned.md#top) 为准；安全层仍只裁剪，不参与规划。