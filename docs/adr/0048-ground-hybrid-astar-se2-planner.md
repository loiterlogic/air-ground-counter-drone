<a id="top"></a>
# 地面全局路径规划：Hybrid A* on SE(2) 的四阶段链、双阻挡集与双判据重规划

> **结论**：规划器按方法命名（`hybrid_astar_se2_planner`），采用 `IPlanner` + `PlannerRegistry` / `standalone_node` 双层插拔；栅格按风险分档（车心挡未知/内切/占据、外扩矩形探针只挡未知/占据以消除 `99` 环双重膨胀并对齐 ADR-0066，起点与目标均允许 `kFree`/`kCost`，走廊只挡占据）；四阶段链固定（搜索 → 守卫平滑 → 弹性带优化 → 固定顺序最终复核）；重规划采用「新增阻挡 + 自由面积」双判据，支持连续锚点拼接、弧长截断对齐、不可通行目标粘滞改选与未知目标部分路径。

## Status

accepted（2026-11-14）

## 决策

### (a) 命名与双层插拔（不用 pluginlib）
- 节点名 / 可执行名 / `ground.yaml` 参数段统一为 `hybrid_astar_se2_planner`（按方法命名，不占通用主方案位）。
- 算法抽象为零 ROS 依赖的 `IPlanner` + 包内 `PlannerRegistry`，统一由 `src/agc_task/config/ground_algorithms.yaml` 登记：
  1. `host_plugin`（默认）：宿主节点按 `planner_algorithm` 构造 `IPlanner`，自动继承输入门、墙钟预算、目标投影、锚点拼接与提交复核；离线 `planner_replay` 共用同一注册表。未知算法名启动即拒绝。
  2. `standalone_node`：登记表含 `package` + `executable` 时，`ground_bringup` 互斥启动独立节点替换宿主，保证 `/agc/ground/path` 单发布者。

### (b) 栅格风险分档与双阻挡集
沿用 [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top) 风险分档，不复用全禁中间档的 `classifyCell`：

| 值 | 档 | footprint 复核 | 走廊偏好 | 代价 |
|---|---|---|---|---|
| `<0` | `kUnknown` | **挡** | 不挡 | — |
| `0` | `kFree` | 通行 | 通行 | 0 |
| `1–98` | `kCost` | 通行 | 通行 | 归一代价 |
| `99` | `kInscribed` | **仅挡车心**（外扩探针按代价计） | 不挡 | 高代价 |
| `>=100` | `kLethal` | **挡** | **挡** | — |

- **原因**：`99` 是已按 `robot_radius` 外扩的「车心进入即擦碰」内切环，因此只对车心位姿作硬阻挡；外扩矩形探针（含 `footprint_margin`）直接对真实占据（`100`）与未知（`-1`）作精确防碰，避免在 `99` 环上叠加第二次膨胀导致 1.1–1.5 m 合法窄区 `start_collision` 死锁（与 [ADR-0066](0066-directional-perception-braking-envelope.md#top) 几何口径统一）。起点格与目标格一致，允许落在合法 `kFree`/`kCost`（`0–98`）格内。走廊判据仅是质量偏好，不是安全证明。

### (c) 搜索与运动基元（SE(2)）
- **按曲率生成基元**（解析积分，不按 `(v, ω)` 笛卡尔积），允许原地旋转（暂不倒车）；离散键必须含航向 `(x_cell, y_cell, yaw_bin)`。
- **原地旋转全链路保护**：基元采样（按转角）、回溯展开（保留 `edge_poses`）、弧长重采样、平滑、去重与末端航向归一均显式保护零位移旋转段，时间参数化将旋转两端平动速度钉零并按整段聚合。
- **解析连接**：采用 Dubins CSC（向量切点法 + 几何复核），仅在接近目标且剩余墙钟预算充足时尝试，候选 `stable_sort` 确定性排序。
- **兜底与部分路径**：仅 `OPEN` 真空时启用「前沿 + 直连 goal」兜底，直连须通过完整复核。目标格已观测时，中途仍可被未知阴影阻断。若接近候选在制动视界复核时遇到未知，保留更靠近目标且通过完整复核的前缀，按 `kBestApproach` 交付并在末端停车。后续地图更新后再规划。[提交复核](0057-ground-replan-budget-and-lifetime.md#top)

### (d) 重规划触发、快照与连续拼接
- **双判据重规划**（顺序见 [ADR-0013](0013-ground-planning-path-contract.md#top)）：「地图变」= **单向新增阻挡**（`|本帧阻挡 ∩ 上帧已知自由| > 阈值`，避免感知边缘抖动引起高频假重规划）**或**已知自由格变化超阈值（用于感知探索推进，并在地图快速铺开时同步压缩搜索预算，见 [ADR-0057](0057-ground-replan-budget-and-lifetime.md#top)）。
- **多线程与拍内不可变快照**：`MultiThreadedExecutor` 下输入回调与规划定时器分属独立回调组，每轮规划持有一份不可变地图与证据快照（零拷贝引用计数），墙钟超时即显式返回 `SEARCH_TIMEOUT`。
- **锚点夹紧与提交期弧长截断**：新路径以旧路径前瞻锚点为起点（余量不足时夹紧而非整次弃锚）；提交复核按车体投影弧长截断 `[0, s_now)`（只切不重采样，保持曲率不变），横向/航向超差时如实拒绝。
- **不可通行目标粘滞改选**：目标中心在图内且车体覆盖范围只受未知格阻挡时，保留原目标供前沿规划。遇到已知阻挡时，在半径内改选离自车超到位容差的最近可通行点并粘滞沿用（仅失效时重扫）。唯一候选在容差内直接判到位，无候选如实报告失败。

### (e) 平滑、优化与固定顺序复核
- **守卫平滑**：重采样与移动平均均带 footprint 碰撞守卫，平滑后再次重采样以保证时间参数化均匀；默认平滑不过复核时依次尝试半宽减半与搜索原始折线。
- **离障代价与弹性带优化**：搜索与优化共用距离场，种子包括占据格及与之共边的未知格，使路径给观测不完整的障碍边缘留出净空。独立未知前沿仍由 footprint 与制动视界守卫判定。弹性带取双线性梯度，每步受碰撞守卫与信任域步长约束；仅代价真实下降才标 `kOptimizedPath`，退出原因显式入诊断。
- **固定复核顺序**：`footprint → 走廊 → 曲率（只吸收采样残差，不放宽吸收真实折角）→ 时间参数化（纯诊断，不进 Path ABI）`。任一失败先回退本次已验搜索路径，仍失败则**不发布路径**（不发空路径/不刷新旧路径戳，由消费侧过期门处理）。
- **配置与诊断**：参数全部落在 `ground.yaml` 节点本地段并由单测核对一一映射；诊断走非命令话题 `/agc/ground/planner_status`（JSON，`transient_local`）。

## 不做什么

- **不**修改安全层判据、消息 ABI、任务终态或唯一执行口语义。
- **不**承诺全局最优性或完备性；不把未知格当自由，不在失败时静默复用旧路径或发布穿未知路径。
- **不**引入 `pluginlib`、`NLopt`、倒车或动态障碍预测（需独立决策）。
- <a id="multichannel-admission"></a>**多通道引导与固定路径参考项暂缓接入生产链**：保留在离线回放与夹具中，生产准入需独立布局收益与安全证据（见 [等预算验收证据](../../experiments/ground-dual-channel-search/README.md#adaptation-completion) 与 [固定路径引导复验](../../experiments/ground-path-guidance/README.md#top)）。

## Consequences

- **正面**：算法核零 ROS 依赖，支持离线回放与全量 gtest；四阶段复核使失败单一可归因；双判据与锚点截断解决了探索推进与重规划抖动问题。
- **限制**：`dense_map` 在当前车体尺寸与内切档语义下几何不可通行，该图超时/失败属真实几何限制而非规划器缺陷；规划失败期间车体最多沿旧路径走至 `max_age_s` 过期停车。

## 代码位置

- 节点与纯算法核：`src/agc_ground/src/hybrid_astar_se2_planner.cpp`、`src/agc_ground/include/agc_ground/`（`planner_interface.hpp`、`planner_engine.hpp`、`kinodynamic_search.hpp`、`spline_optimizer_2d.hpp`、`goal_projection.hpp`）
- 算法登记与参数：`src/agc_task/config/ground_algorithms.yaml`、`src/agc_ground/config/ground.yaml`
- 单测与离线回放：`src/agc_ground/test/`、`planner_replay`、`scripts/tools/planner_replay_grid.py`、`scripts/checks/self/test_planner_param_mapping.py`

## 参考

- 路径契约：[ADR-0013](0013-ground-planning-path-contract.md#top)｜重规划预算：[ADR-0057](0057-ground-replan-budget-and-lifetime.md#top)
- 地图语义：[ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)｜安全层：[ADR-0045](0045-ground-safety-layer-self-owned.md#top)
