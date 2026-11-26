<a id="top"></a>
# 地面路径跟踪：消费端现算速度剖面 + Samson 前馈-反馈律（不引 LQR / 不引 Nav2 控制器）

> **结论**：地面命令源在路径可用时改用「时间参数化前馈 + Samson 指数收敛反馈」的跟踪律：速度剖面由 `pursuit.speed_profile()` 在**消费端**按路径几何与当前车速现算（曲率/角速度限速 + 前向-后向加速度传播），控制律 `v = clamp(v_ref·cos e_θ + k_x·e_x, 0, v_max)`、`ω = ω_ref + k_θ·e_θ + k_y·v_ref·sinc(e_θ)·e_y + k_lateral·lateral_bias`。航向与横向增益**复用**既有 `control.k_heading` / `control.k_lateral`。不新增话题、不改消息 ABI、速度剖面**不**进 `/agc/ground/path`（[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top) (n) 继续有效），不引入 LQR（既有 LQR 仅在离线基线 `command_source=baseline` 内），不引入 Nav2 控制器插件（[ADR-0013](0013-ground-planning-path-contract.md#top) 的「不把 Nav2 controller 拉回在线主控」继续有效）。

## Status

accepted（2026-11-19）

## 背景

路径消费端原先把路径压成「一个前视点」再算航向误差，控制律是

```
v = reference_speed · cos(heading_err)
ω = k_heading · heading_err + k_lateral · lateral
```

这有两个结构性缺口，与参数调优无关：

1. **路径没有"该多快"的概念**。`nav_msgs/Path` 只有位姿序列；规划器的时间参数化结果按 [ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top) (n) 只落在 `PathResult::speed_profile`（诊断），不进消息。于是消费端只能拿一个与曲率无关的常数速度，弯道不减速、直道不加速。
2. **航向对上 ≠ 在线上**。`ω` 只有航向项时，`heading_err = 0` 处横向偏差不受任何修正；车只能靠惯性横切出去再超调回来。差速车无法产生车体横向速度，这一项必须显式进控制律。

同时，既有 `agc_control/LqrController` 是**世界系三自由度加速度**律（与空中共用），到差速车要截成 `clamp(bx,0,v_max)` + `atan2(by,bx)`，源码自述是运动学近似而非差速闭环；它只在离线基线里用。Nav2 的 MPPI / Regulated Pure Pursuit 虽是工程级方案，但要拉回 `nav2_core::Controller`，与 [ADR-0013](0013-ground-planning-path-contract.md#top) 的边界冲突，且会引入 costmap 进程。

## 决策

### (a) 速度剖面在消费端现算

`pursuit.speed_profile(points, params)` 按与规划器**同一口径**的顺序传播：

| 步 | 约束 | 式子 |
|---|---|---|
| ① | 曲率与角速度 | `v ≤ min(v_max, √(a_lat/κ), w_max/κ)` |
| ①' | **原地旋转段** | `ds<1e-3 且 \|Δyaw\|≥1e-3` 的段，**两端 `v=0`** |
| ② | 角加速度变化率 | `ω = κ·v ⇒ dω/ds = (dκ/ds)·v ⇒ v ≤ √(w_acc / \|dκ/ds\|)` |
| ③ | 加速能力（前向） | `v[i+1] ≤ √(v[i]² + 2·a_acc·ds[i])` |
| ④ | 制动能力（后向） | `v[i-1] ≤ √(v[i]² + 2·a_brake·ds[i-1])` |

- **起点速度取当前车速**（`start_speed = odom_v`）。这是加速上限真正生效的前提：若首点按该点上限起步，`a_acc` 在整条路径上永不生效。
- 曲率用折线估计 `κ ≈ Δθ/Δs`（与规划器同法），端点单侧差分。
- **曲率估计先做三点中值去尖峰，不用单点差分，也**不**用单侧窗口累加**（2026-11-24 两次修订）：`κ[i] = Δθ/Δs` 的一阶差分把「一个点距内的航向台阶」读成超限曲率。台阶有两类来源：锚点接缝（规划器允许 0.18–0.22 rad 摊在 0.1 m 桥段步长上，`seam_heading_tol_rad = 0.25` 就是这么定的，按 0.25 m 点距读得 `κ = 0.7–2.2 /m`）与平滑残差（实测 22.9 m 处航向在 −0.13/+0.09 之间来回 0.22 rad）。两者都让限速从 1.5 掉到 0.67–1.19，而车正以 1.4 m/s 行驶 —— 每次换路顿一下（run `20261124-custom-0-185653-9178`：42.08 s 掉速与 42.26 s 提交同拍）。
  **用三点中值**（`κ[i] ← median(κ[i−1], κ[i], κ[i+1])`）：对**单点**尖峰精确剔除（尖峰两侧都是真值，中值即真值），对**连续两点以上**的真弯完全不动 —— 实测 R=1.06 的弯在弯中仍给 `κ=0.95`、限速 1.03 m/s，与单点差分逐值相同。
  **被否方案一：对 κ 做移动平均** —— 把单点尖峰摊成相邻两点的中等尖峰，限速仍掉到 1.13。
  **被否方案二：单侧（向后）窗口累加**（"这一米里总共转了多少"）—— 它**滞后**：车到弯前仍按 1.50 m/s 跑（应 1.03），侧向加速度 `v²κ = 2.11 m/s²` 是上限 1.0 的 2.1 倍，入弯必然外抛，再由 `k_θ` 硬掰回来 —— 实测 run `20261124-custom-0-192604-9105` 的"第二条路径一发布车就漂"（`max_abs_delta_w = 2.44 rad/s`，0.5 s 内横移 0.47 m）。`tracking.curvature_window_m` 因此默认 `0.0`（只做中值）；非零只在需要滤掉"两个点宽的抖动"时才开，且不得当入弯判据用。
- **原地旋转段必须钉零**（2026-11-24）：旋转段 `ds = 0`，折线既没有切线、`κ` 也为 0，于是它被算成"无曲率的自由段"并拿到 `v_max` 级限速——那是把"原地转"读成"平移过去"，差速车做不到。判据与阈值与规划器 `path_time_parameterizer.isRotationSegment` **同值**（`ds<1e-3 且 |Δyaw|≥1e-3`），钉零位置也相同（旋转段两端）。因此 `speed_profile(points, params, yaws)` 需要逐点航向；不给航向时退化为纯折线口径（旋转段认不出来），这条回退只服务无航向的合成输入。
- **旋转未完成时 `v_ref` 由相位强制置 0，不只是"限速为 0"**：限速 0 只说明"此处不许快"，而"要不要走"要显式给。判据是**车头与旋转后切线的夹角**超过 `tracking.rotation_deadband_rad`（默认 `0.05`），窗口为旋转点弧长 ±`rotation_window_m`（默认 `0.3 m`，车的位置噪声让精确相等判不到）。此时 `tracking_command` 只回角速度，**不给任何纵向分量（含 `k_x·e_x`）**：旋转点的位置误差不是"该往前开多少"。
- **旋转点的切线取旋转之后那条平移段**，不是旋转之前那条。旋转点自身没有切线；取旋转前段会把"已转到位"读成"还差 90°"，于是在旋转点上永远待转。
- **到旋转点之前必须能停住**：剖面在**前视点**取值，前视点一旦越过旋转点，读到的是"转完之后能多快"——实测 0.7–0.86 m/s，而制动距离 0.37 m 已不足以停在旋转点上，车直接冲过去。故对"车还没走过"的最近旋转点额外叠一条 `v_ref ≤ √(2·a_brake·(s_rot − s_proj))`。待转判定的弧长窗口只取旋转点前 `rotation_window_m` 到压过 `0.05 m` 这一侧；两侧都判会让车走远之后仍在窗口里逐拍误判（实测 8 次状态翻转）。
- **不做**：不发布、不缓存到消息、不替代规划器的动力学复核。规划器仍按真实车速在发布前复核；消费端剖面只回答"本拍该多快"。

### (b) 控制律

误差取**车体系**下的 `(e_x, e_y, e_θ)`：`e_x + i·e_y = (p_ref − p)·e^{−iθ}`，`e_θ = θ_path − θ`。

```
v = clamp(v_ref·cos(e_θ) + k_x·e_x, 0, v_max)
ω = ω_ref + k_θ·e_θ + k_y·v_ref·sinc(e_θ)·e_y + k_lateral·lateral_bias
```

- **参考点与误差取法**（2026-11-19 修订）：最近点用**线段投影**（不是最近离散点），搜索窗口以**上次弧长进度** `progress_s` 为中心 `[s−back, s+search]`；参考点 = 投影点沿路径推进 `lookahead_m`，速度剖面在**参考点**按弧长插值取值。`e_x` 取「投影点 − 车」的**沿路径切向**分量（车在线上时恒为 0），不再用「最近离散点 − 车」——后者在车走出 2 m 窗口后把参考点留在车后，`k_x` 会把车刹停。末端 `v_ref` 由 `√(2·a_brake·remaining)` 显式压到 0。
- **`sinc(e_θ) = sin(e_θ)/e_θ`，`e_θ→0` 取 1**。它使跨轨增益在航向对齐处**不退化**——这正是旧律缺的那一项；也让增益随速度线性增长（快车修正更狠）。
- **不重复计入航向项**：节点只从 `action_to_twist` 取 `lateral_bias` 部分（`heading_err = 0` 时的 `ω / k_lateral`），航向修正完全交给律自己的 `e_θ` 项。两者都加会把同一误差算两遍。
- **符号约定（改错会朝反方向跑）**：`e_y > 0` = 参考点在车**左侧** ⇒ `ω > 0`（左转），与 REP-103 一致。切向取最近点所在段，不用更远的前视切向（否则会把「车头到前视点」的偏差误算成路径偏差）。
- **不倒车**：`v` 钳到 `[0, v_max]`，与第一版运动基元一致。
- 静止重接有效路径时，里程计线速度绝对值不超过 `recovery.decay_speed_mps` 且航向误差超过 `tracking.reacquire_heading_rad`（`0.35 rad`），前进请求先改为零线速度，角速度仅取有上限的切向航向反馈。误差进入该范围后继续常规跟踪。路径质量、任务授权、恢复锁存及安全层扫掠均继续逐拍生效。

### (c) 参数归属

| 参数 | 位置 | 理由 |
|---|---|---|
| `v_max` / `w_max` / `a_acc` / `a_brake` / `a_lat` / `w_acc` | `rl.yaml` 的 `tracking.*` | 与 `ground.yaml` 的 `v_cap / w_cap / a_acc_max / a_brake_max / a_lat_max / w_acc_max` **同源同值**：控制器与规划器的能力口径必须是同一个数 |
| `k_x` / `k_y` | `rl.yaml` 的 `tracking.*` | 跟踪律专有 |
| `k_θ` / `k_lateral` | **复用** `control.k_heading` / `control.k_lateral` | 同一物理量（航向 P 增益、横向偏置增益），不设第二真源 |
| `rotation_deadband_rad` / `rotation_window_m` | `rl.yaml` 的 `tracking.*` | 原地旋转相位的对准死区与判定窗口；**不**进规划器，它与规划器的旋转判据（`ds`/`Δyaw` 阈值）不同量纲 |
| `curvature_window_m` | `rl.yaml` 的 `tracking.*` | 曲率估计的**可选**窗口平滑（m），默认 `0.0` = 只做三点中值。它**不**承担"入弯判据"职责：窗口累加是滞后的，会把弯前限速判高（见 (a) 的被否方案二） |

`path.lookahead_m` / `path.search_dist_m` 继续作为**最近点搜索窗口**使用；`path_consumer.tracking_reference` 仍负责 `finished` 与末端判据，职责不重叠。

### (d) 与既有决策的边界

- [ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top) (n)「速度剖面只做诊断、不进消息 ABI」**不变**：剖面在消费端现算，规划器侧的 `speed_profile` 仍只是诊断。
- [ADR-0013](0013-ground-planning-path-contract.md#top) 的「不把 Nav2 planner / controller 拉回在线主控」**不变**：本律是自研纯逻辑，不是 `nav2_core::Controller` 插件。
- [ADR-0004](0004-ground-control-stack-and-shared-control-lib.md#top) 的「跨域跟踪能力只实现一次」需**重新表述**：`agc_control` 的 LQR 与 `agc_rl/pursuit` 是两套律，分属离线基线与在线命令源两条互斥臂。二者不共享实现，共享的是**误差定义与符号约定**（本篇 (b)）。

### (e) 可插拔跟踪器接口与宿主守卫（2026-11-26 用户裁定）

- 在 `src/agc_rl/agc_rl/trackers/` 建立纯逻辑接口 `ITrajectoryTracker`（`configure` / `reset` / `on_path_changed` / `compute`）、算法无关数据结构（`TrackerInput` / `TrackerOutput` / `VehicleLimits`）与按名注册表 `create_tracker(name, params)`；现行 Samson 律封装为默认实现 `SamsonTracker`（注册名 `samson`，登记表键 `onboard`），数值逐拍不变。
- 宿主节点 `ground_policy_rl` 通过 ROS 参数 `tracker_algorithm` 加载实现，并在 `/agc/ground/recovery_status` 中上报 `tracker_algorithm`。输入新鲜度、任务授权门、路径质量门与领航绑定（[ADR-0013](0013-ground-planning-path-contract.md#top)）、寿命限速、非有限数与幅值裁剪守卫（`guard_tracker_output`）以及卡死恢复 FSM（[ADR-0054](0054-ground-stuck-recovery-and-bounded-stop.md#top)）固定留在宿主层，不随跟踪器切换而弱化。
- 算法目录统一由 `src/agc_task/config/ground_algorithms.yaml` 维护，同步支持 `host_plugin`（宿主按名加载）与 `standalone_node`（跨语言/异构独立节点互斥替换，保证 `/agc/ground/cmd_vel_raw` 单发布者）。未知算法名在 launch 与节点启动期显式拒绝。

验证方式：

- `src/agc_rl/test/test_pursuit.py`（25 条；含进度窗口、`e_x` 符号、前视点取剖面、末端压零）：剖面的限速/传播方向、误差符号、前馈在误差为零时的纯净性、`sinc(0)=1`、不倒车、上限夹取。
- `scripts/checks/check_pursuit_closed_loop.py`：直线（含 0.6 m 偏差 + 0.3 rad 航向）、圆弧（半径 3 m）、**大横向偏差 2.0 m** 三种工况的闭环收敛；最后一档是旧律修不回来的工况。
- `src/agc_rl/test/` 全 86 条通过；`action_to_twist` 与 `interface` 冻结契约未改。

## Consequences

- **正面**：弯道自动降速、直道自动提速（剖面来自曲率与加速度，不是常数）；航向对齐后仍能消除横向偏差；大初始偏差收敛（实测 2.0 m → 0.000 m / 58 拍，旧律残留 0.236 m）；不新增话题、不改 ABI、不引外部控制器。
- **代价 / 限制**：
  - 剖面在**每拍**重算（20 Hz × 路径点数），O(n) 次三角运算；路径点数在 100–200 量级时开销可忽略，但长路径（>1000 点）需改为按弧长抽样或缓存。
  - 律是**运动学**的：不含轮速/扭矩动力学，`a_acc` 等是配额不是保证；实际可达性仍由安全层与仿真接触真值兜底。
  - 剖面口径与规划器复核口径**必须同步**——两处各写一份时，改一侧的限速式而另一侧不动会造成「规划通过但跟踪不减速」或反之。
- **增益标定（`k_x = k_y = 1.0` 保留）**：整链实测的横向误差包络为 `p50 = 0.072`、`p95 = 0.429`、`max = 1.084 m`（[ADR-0057](0057-ground-replan-budget-and-lifetime.md#top) 的 `ground_motion_metrics.lateral_error_m`，`n = 3431`）。以该包络的三档作为初始偏差重跑闭环：
  - `k_y` 从 0.8 到 5.0：直线 `p95` 工况 settle 从 43 拍降到 36–43 拍后**不再改善**；圆弧稳态误差从 0.011 降到 0.004 m 但峰值始终**不超过初始偏差**（无过冲）；`k_y ≥ 5` 起 settle 反而回升（43→50 拍）。`k_y = 1.0` 与 `2.0` 的差距在 settle 4 拍、稳态 0.005 m 量级，**在单次整链的 run-to-run 波动之内**。
  - `k_x` 只在 `e_x > 0`（车落后于投影点）时抬高 `v`，且该区间很快撞上 `v_max` 饱和；`e_x < 0` 时 `v` 已被 `v_ref = 0` 钳到 0，增益不起作用。**离线分辨不出 0.5 与 4.0 的差别**。
  - **结论**：`1.0 / 1.0` 保留，标注从「收敛性起点」改为「**整链包络下无区分性改进**」。提高 `k_y` 的收益（settle 少 4 拍、稳态少 5 mm）小于整链噪声；`k_x` 在当前 `e_x` 语义下**没有可标定的自由度**。若要继续优化，须先给 `k_x` 一个能产生非饱和 `e_x` 的工况，否则调参是无效劳动。
- **未决**：长路径的剖面缓存；是否需要把剖面峰值写进 `planner_status` 供对账。

## 代码位置

- 律与接口：`src/agc_rl/agc_rl/pursuit.py`、`src/agc_rl/agc_rl/trackers/`（`base.py` / `samson.py` / `__init__.py`）
- 接线与登记：`src/agc_rl/agc_rl/inference_node.py`、`src/agc_rl/launch/rl_inference.launch.py`、`src/agc_task/config/ground_algorithms.yaml`
- 参数：`src/agc_rl/config/rl.yaml`（`tracker_algorithm` 与 `tracking.*`，复用 `control.k_heading` / `control.k_lateral`）
- 测试：`src/agc_rl/test/test_pursuit.py`、`src/agc_rl/test/test_trackers.py`、`scripts/checks/check_pursuit_closed_loop.py`
