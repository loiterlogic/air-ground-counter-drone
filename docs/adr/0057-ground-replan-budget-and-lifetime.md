<a id="top"></a>
# 地面重规划：端到端预算、路径寿命、锚点拼接与提交门（含拍内快照所有权）

> **结论**：实时重规划共用**一个**单调墙钟硬预算；同步锁步改用扩展数与迭代数，保留仿真时间提交复核。超预算或复核失败**不发布**、不刷新旧路径戳；`/agc/ground/path` 的 `header.stamp` 与内部 `last_commit_s_` 取**同一个提交时刻**。`replan_period_s = 4.0`、`max_path_age_s = 9.0`（仿真钟、从真正提交起算），消费端按 `v·τ + v²/(2a) + margin ≤ A − age` 逐拍反解速度上界。锚点提前量按 `L = v·(τ + plan_budget) + v²/(2a) + margin` 算（不固定 2 m）。提交门的走廊判据分两档：纵向间隙只挡 `kLethal`（质量偏好，`2.0 m`），**制动视界内不得有未知**（`commit_unknown_scan_m ≈ 1.7 m`，与安全层 `swept_unknown` 同向）。**等输入不算计算**：起步证据等待用独立窗 `start_evidence_wait_s = 0.6 s` 与独立失败码 `start_evidence_missing`，重试用快节拍 `replan_retry_period_s = 0.4 s`；地图仍在快速铺开时搜索分配压到 `map_growth_search_budget_s = 1.0 s`。多线程执行器下**每拍只读同一张地图/遮挡消息快照**（引用计数保活，不深拷贝），提交门位姿容差按 `footprint_margin + v·(elapsed + 一个节拍)` 折算；旧路径前缀的**连续锚点**按「桥段 + 新后缀」拼成一条完整路径后统一复核。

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

### (a) 预算管计算：实时截止时间与锁步工作量

实时模式下，`plan_budget_s` 是唯一墙钟端到端上限，覆盖快照、地图预处理、搜索、优化、锚点回退与提交复核。锁步使用搜索扩展数与优化迭代数，不以 CPU 调度耗时截断；地图铺开期间使用更小的扩展数。`plan_budget_s` 仍用于名义锚点提前量，提交需通过仿真时间和最新输入复核。起步证据等候按仿真时间计，不占计算预算。

以下是实时墙钟预算的分配：

| 量 | 首轮值 | 口径 |
|---|---:|---|
| `plan_budget_s` | 3.6 s | 端到端硬预算；超时整次失败 |
| `plan_budget_search_s` | 3.0 s | 搜索分配（同时夹到 `search_time_budget_s`） |
| `plan_budget_optimization_s` | 0.35 s | 优化分配 |
| `plan_budget_commit_s` | 0.25 s | 调度与交接余量；锚点回退不得吃掉它 |

- 锚点回退只拿 `remaining() − plan_budget_commit_s`，**不**另起一个完整搜索。
- 任一阶段超时 → 结果置 `kSearchTimeout`，**不发布**、不刷新旧路径戳、不发布半成品。
- 快于实时的仿真按实测 `Δsim/Δwall` 换算预算；暂停或复位后的结果必须重新校验。

**例外一：起步证据等待有独立窗口，且有自己的失败码。** 等待配套自车遮挡快照（[ADR-0063](0063-ground-start-self-occlusion.md#top) 决策 6）不是计算，是等输入：它受 `start_evidence_wait_s = 0.6 s` 约束，**不**吃整段 `plan_budget_s`；窗满仍不可用 → `kStartEvidenceMissing`（`start_evidence_missing`），**不**记 `kSearchTimeout`。两者混用会让「等证据多久」与「搜索跑多久」在指标上不可区分，且把可恢复的输入缺口记成搜索失败。该失败**不**计入 `consecutive_failures_`（其语义是「反复失败到需要恢复」，[ADR-0054](0054-ground-stuck-recovery-and-bounded-stop.md#top)），但仍计入 `failed_attempts`。

**例外二：地图快速铺开时压缩搜索分配。** 搜索耗时 1–2 s 而地图 2 Hz 换代，搜索期间地图会换 2–4 代；搜索时通过的路径到提交复核已被新帧判 `footprint collision`，那次搜索整段作废（实测 `sparse_map` 首跑：`expanded=27785 / 1768 ms` 后 `validation_failed`）。当已知自由格单帧增量 ≥ `map_growth_free_delta_cells = 200`（与 (h) 双判据同阈值）时，搜索分配压到 `map_growth_search_budget_s = 1.0 s`：先用短预算产出一条**能立刻提交**的路径，下一拍再刷新。地图稳定后自动恢复 `plan_budget_search_s`。

### (b) 寿命管执行：提交时刻打戳 + 逐拍限速

- `Path.header.stamp` = **提交时刻**，与 `last_commit_s_` 同一个 `rclcpp::Time`。发布时刻、tick 开始时刻都不允许用来打戳。
- `replan_period_s = 4.0`（从成功提交到下一次常规启动）；`max_path_age_s = 9.0`，与消费端 `path.max_age_s` **同值**（两边不同会造出「规划器认为还有效、消费端已过期」的窗口）。
- **失败重试分两类节拍**：等待类失败用 `replan_retry_period_s = 0.4 s`，真失败用 `replan_period_s = 4.0 s`。等待类的判据是「失败码 + 当前栅格档」而不是失败码本身：`start_evidence_missing` 恒为等待类；`start_not_free` / `start_collision` / `goal_not_free` 仅在**原图**该处仍为未知时算等待类（感知正在铺开，几十毫秒后就可能自愈），一旦该处是内切 / lethal 就是真阻挡，重试再快也是白算。判据**不**看「连续失败几次」：连续失败是观测，不是判据。把 4.0 s 用在等待类失败上会把「等 0.6 s 证据」放大成「4 s 空转一次」——实测 `sparse_map` 首跑因此把首条路径推到任务启动后 18 s（同日 `yard` 三跑为 0.5–4.7 s）；改为快节拍后同一命令两次实测为 5.3 s 与 11.3 s，余下差别来自感知地图本身的铺开速度（`occupied` 从 233 涨到 460 用了 11 s）。
- 消费端每拍反解 `v·τ + v²/(2a) + margin ≤ A − age`：

  `v_max_life = −aτ + √((aτ)² + 2a(A − age − margin))`

  `τ = 0.2341 s`（实测 p95 `0.1841` + `0.05`），`a = 1.0 m/s²`（实测 `3.2754` 的保守下界），`margin = 0.20 m`。剩余不足裕量 → `0`（零速），不是负数、不是继续跑。
- **启动规划与开始降速必须分开**：常规换路最晚在旧路年龄 `4.0 + 3.6 + 0.25 = 7.85 s` 提交，此时 `A=9 s` 只剩 `1.15 s`，按上式车速至多约 `0.92 m/s`。若验收要求换路时保持 `1.5 m/s`，要么把常规启动提前到 `3.4 s` 或更早，要么把寿命上限提到至少 `9.6 s`；**但逐拍校验不得放松**。

### (c) 锚点：保留已提交前缀，「桥段 + 新后缀」拼成一条完整路径

为什么需要：每次重规划都把实时位姿当 `start`，目标位移 / 地图刷新 / 周期到期都会让路径首段在车头前跳向另一条线（速度骤降、方向突变），而旧路径其实仍有一段几何可用。路径契约要求整条替换、失效即零速，不能平移起点后直接发布裸后缀。

- **锚点 = 旧已提交路径的投影点 + 提前量**。缓存最近一次成功发布的完整路径与累计弧长表（`path_revision` 记世代）；投影到**线段**而非最近离散点，有上一进度时只在 `[s_prev − replan_track_back_m, s_prev + replan_track_fwd_m]`（1.0 / 6.0 m）内搜索，横向误差与切线航向共同排除折返与平行支路（上限 **0.60 m** / 1.2 rad）。横向阈值是「车还算不算在这条线上」的判据，不是跟踪精度指标：1.3–1.5 m/s 下跟踪律的稳态横向误差本身就有 0.1–0.3 m，取 0.35 m 会把正常跟线判成投影不可信，于是每次重规划都退回当前位姿重算——那正是轨迹跳变的来源。
- **原地旋转是屏障**：`Δs = 0 且 |Δyaw| ≥ 1e-3` 的点串，锚点不得跨过尚未执行的旋转段（`rotation_barrier`）。
- **提前量按预算选**：`L = clamp(v·(τ + plan_budget_s) + v²/(2a) + margin, 1.0, 8.0)`，`v` 取**规划期间执行的速度上界**（本拍车速），不是起算瞬间的车速；用 (b) 的保守执行能力 `1.5 m/s` 要约 `7.45 m`，固定 `2 m` 会让车在等待期间越过尚未提交的锚点，故 `replan_anchor_max_m = 8.0`。只验证得到 `3 m` 前缀时，等待期间先限到 `0.60 m/s`（约需 `2.83 m`）。`replan_anchor_adaptive: true` 为默认，置 `false` 才用固定 `replan_anchor_ahead_m`。
- **拒绝条件**：投影不可信、锚点后旧路径剩余 < `replan_anchor_min_remaining_m`(3.0 m)、旋转屏障、桥段命中阻挡或未知、路径超 `max_path_age_s`、跨 episode、上一次拼接失败后未重新提交。
- **输出是一条完整路径**：桥段 = 旧路径 `[s_proj, s_anchor]` 按 `replan_anchor_bridge_step_m`(0.1 m) 重采样并保留原地旋转点；后缀 = 以锚点位姿（航向 = 旧路径切线）为 `start` 的完整规划。拼接处去重并统一「每点航向 = 到下一段方向」，接缝切线夹角 > `seam_heading_tol_rad`(0.15 rad) 即拒绝；锚点与后缀首点不一致 → 拒绝，不用直线补洞。任何拼接失败都**不发布半成品**，退回当前位姿重算且共用同一预算；拼接后路径走与规划器相同的发布前复核（footprint → 走廊 → 曲率 → 时间参数化，起速取真实车速）。
- **生命周期**：锚点只在「已提交路径存在、未 suspend、`age ≤ max_path_age_s`」时尝试；尝试失败即对本世代 `anchor_suspend`，进入 `GROUND_APPROACH` 的新 episode 清空前缀。`replan_anchor_enabled` 默认 `true`，置 `false` 退回逐次当前位姿重算；全部数值在节点本地段，与 `ground.yaml` 键一一对应。
- **实测登记**（`sparse_map` / full / headless / seed 0）：横向阈值 0.35 → 0.60 m 后，锚点接受 5/87 → 5/101（`lateral` 拒绝 29 → 0），累计路程 13.1 → 42.8 m，有效运动窗口 21 → 49 s。

### (d) 提交门：两档走廊，阻挡集与安全层同向

提交门（`validatePath` 的 ②）分两档，**不合并成一个数**：

| 档 | 阻挡集 | 视界 | 语义 |
|---|---|---|---|
| 纵向间隙 | `kLethal`（`>=100`） | `corridor_max_scan_m = 6.0 m` | **质量偏好**：与搜索内同一口径，阈值 `corridor_clearance_m = 2.0 m` |
| 可停性 | `kLethal` + `kUnknown` | `commit_unknown_scan_m ≈ 1.7 m` | 制动视界内不得有未知；未知 = 没证明能停住 |

- `1.7 m ≈ v_cap·τ + v_cap²/(2a) + margin = 1.5·0.2341 + 1.125 + 0.20`。
- **两档的横向带宽不同**：lethal 档用 `half_width + margin = 0.639 m`，未知档只用 `half_width = 0.285 m`。`margin` 是给「已知障碍的定位 / 跟踪误差」留的余量，拿它去扫未知会把车**侧后方**的自车遮挡残格卷进前向带（航向偏 55° 时尤其明显），于是每拍都报 `unknown within braking horizon` 而路径永远发不出去（实测 `sparse_map`：连拒 4 次 × 4.6 s）。未知本来就是「没证明能停住」，不需要再叠加障碍余量。
- **不**把未知档抬到 `6 m`：探索前沿永远有未知，抬上去会让前沿推进无法规划。
- 搜索内的乐观近似仍只挡 `kLethal`（`corridorClearance(..., block_unknown=false)`）；**发布与近场执行**用 `true`。两者是同一个几何定义 + 同一份栅格分类，差别只在未知格是否参与阻挡、以及横向带宽。
- 原地旋转段不套平移的纵向门槛，由旋转扫掠裁决（与安全层一致）。
- `99` 的处置不变：走廊里不算阻挡（膨胀环会让 `dense_map` 无解），footprint 里挡（车心进入即擦碰）。

### (e) 净空的横向口径：车体边缘，不是 2 m

- 车体半宽 `0.28545 m`；`0.50 m` 规划栅格的格心模型量化余量 `q = 0.50/√2 = 0.354 m`。规划 `footprint_margin = 0.3536 m` **数值上已基本用完这笔量化预算**，不能再把它算作跟踪余量。
- 格心模型下，直行带半宽 = `0.28545 + 0.354 + 定位/跟踪/航向角点误差预算`；若误差预算取 `0.20 m`，两侧以阻挡格心计约需 `1.68 m`。直接对占用格方形做几何检测则不再加 `q`，同一误差预算下真实边界间宽度约 `0.97 m`。**这是两种表示，不是两层叠加。**
- `clearance_target_m = 1.2 m` 保留为**软偏好**；`0.20 m` 的误差预算必须用实测误差包络替换后才能写进硬判据。

### (f) 制动力：区分实测与可保证执行能力

安全层配置 `τ = 0.1841 s`、`a = 3.2754 m/s²`（`1.5 m/s` 名义停车距离约 `0.62 m`）是**实测名义值**，其中 `τ` 是 p95 不是最坏上界。执行预算用 `a = 1.0 m/s²`、`τ = 0.2341 s`，得 `1.48 m`，加 `0.20 m` 纵向裕量得 `1.68 m`。

**历史整链测量**（`sparse_survey`、`backend:=full`、headless、seed 0；旧标定工具因直接写车体位姿已退役，不计作现行合规验收）：`a_brake` 有效样本 6 个（`v_settle ≥ 1.2 m/s`）= 3.273 / 3.274 / 3.596 / 3.952 / 3.997 / 4.040 m/s²，中位 **3.774**、最小 **3.273**——与配置的 `3.2754` 一致，取最小值的方向（安全）成立。`t_react` 有效样本 3 个 = 0.143 / 0.159 / 0.159 s，最大 **0.159 s**，低于配置的 `0.1841`（p95）。

**结论**：`a = 1.0`、`τ = 0.2341` 这组执行预算**仍在实测值的保守一侧**（比实测最小 `a` 低 3.27 倍、比实测最大 `τ` 高 0.075 s），因此作为**执行预算**保留，不因实测而收紧；它仍不是实测安全证明。

这个算式**不替代**原有 `2.0 m` 硬门，也不是实测安全证明；整链最坏延迟、降速期间的实际速度与制动下界仍需实测。

### (g) 每拍只读一张不可变的图，提交门容差按车速折算

规划节点跑 `MultiThreadedExecutor`（4 线程），输入订阅与规划定时器分属两个 `MutuallyExclusive` 回调组 —— 1 s 的搜索期间地图回调**会**执行（拓扑见 [ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)(m)）。两件事因此必须显式，不能靠「回调串行」：

- **快照所有权**：`GridView.cells` 是裸指针。若直连 `map_->data()`，2 Hz 迭代会释放旧消息（其缓冲可能被新帧复用），搜索与发布前复核看到的是两张图，表现为「搜索通过 → 复核 `footprint collision`」。节拍入口在 `std::mutex` 内复制 `map_` / `ground_snapshot_` / 时戳 / 自由格增量到拍内快照，该拍全部栅格与证据访问只读它。语义一句话：**一次 `plan()` 看到的必须是一张不可变的图**。把搜索压到 `map_growth_search_budget_s` 只缩小窗口，不消除别名。
- **提交门容差**：暂存提交只在自车遮挡证据不新鲜时触发，等待窗受「地图 2 Hz + 证据 `0.5 s` 时效」约束。用固定 `footprint_margin`(0.3536 m) 判「车动过没有」，1.45 m/s 下 0.24 s 就越界，等于任何延后提交都必然作废（实测 2–4 次/跑）。改为 `allowed = footprint_margin + v·(elapsed + 一个节拍)`，`v` 取本拍车速、`elapsed` 自本次请求起算；暂存复核已把首个位姿换成当前位姿并整条重核，容差只需覆盖「车按本拍车速正常前进」的位移；目标位移判据（`replan_displacement_m`）不变。
- **实测**（`custom` / `sparse_map` / 静止 / full / seed 0，同配置前后各一跑）：规划失败 16 → 9；`search path failed validation: footprint collision` 2 → 0；`pose or goal moved` 4 → 0；进程时长 106.2 → 81.9 s，终态 TRACKING_SUCCESS。未消除项 `goal_not_free`、`start_evidence_missing`、曲率离散伪影各自独立裁定。

## 不做什么 / 被否方案

- **把规划器全向离障抬到 2 m** —— 否因：会造出全向 2 m 禁行区（[ADR-0045](0045-ground-safety-layer-self-owned.md#directional) 的教训），且与「净空是方向化的」直接冲突。
- **下调 `d_collision` / `corridor_clearance_m` 换取通行** —— 否因：那是拿安全判据补规划的账。
- **超时后重发旧路径并改戳** —— 否因：把「没算出来」伪装成「刚算出来」，寿命门随之失效。
- **未知档扫到 `corridor_max_scan_m`** —— 否因：探索前沿永远有未知，会让前沿推进永远失败。
- **裸后缀**（把起点平移到车头后只发新后缀）—— 否因：消费者从首点起算会看到路径离开车体，安全层也无法证明连接段。
- **超龄路径仍做锚点** —— 否因：旧路径已过契约寿命，前缀几何不能作为安全依据。
- **拼接失败时发布锚点起算的后缀** —— 否因：那是半成品，等价于跳线。
- **规划器内起异步候选线程** —— 暂不做：同步 tick + 硬预算已能给出「旧前缀有界执行」的可证语义；异步候选与伴随有效性消息作为独立提案，须同时改 [ADR-0013](0013-ground-planning-path-contract.md#top) 本篇 (c) 的提交语义。

## Consequences

- **正面**：寿命门的时钟与语义一致（提交时刻起算）；一次超时不会伪装成新路径；换路不再靠急停收场；锚点提前量随速度自适应；发布的可行驶段不会一进安全层就被挡停。
- **代价 / 限制**：`max_path_age_s = 9 s` 意味着临近截止必须预减速，**不承诺**一次整轮超时后还能不停；`commit_unknown_scan_m` 只覆盖制动视界，`6 m` 外的未知仍可能让车在下一拍被安全层拦停（那是安全层的职责，不是提交门的）。
- **实测替换（`0.20 m` → `0.43 m`）**：整链跟踪横向误差 `|e_y|`（`sparse_survey`、`full`、headless、seed 0、`n = 3431` 拍、口径 `ground_lateral_ey_v1`）实测 `p50 = 0.072`、`p95 = 0.429`、`max = 1.084 m`。纵向裕量取 **p95 = 0.43 m**（覆盖尾部主体，不用 max：max 含换路瞬间的一次性跳变）。原 `0.20 m` 低估一倍以上，`1.48 + 0.20 = 1.68 m` 相应变为 `1.48 + 0.43 = 1.91 m`，仍小于既有 `2.0 m` 硬门——**硬门不变**。
- **未决**：异步候选工作者未实现；`p95` 只来自 `sparse_survey` 一个场景，`yard` / `dense_map` 的包络未测。
- **已实测确认**：`a = 1.0 m/s²` 与 `τ = 0.2341 s` 经整链标定，落在实测值的保守侧（实测 `a` 最小 3.273、`τ` 最大 0.159 s），作为执行预算维持不变。
- **产物字段**：`summary.json` 的 `ground_motion_metrics.lateral_error_m`（`n` / `mean` / `max` / `p50` / `p95`，口径 `ground_lateral_ey_v1`）由 `run_logger` 从 `/agc/ground/path` + `/agc/ground/odom` 现算，投影口径与 `pursuit.reference` 同式（线段投影 + 车体系横向分量）。只统计车在路径 5 m 内的拍；样本为空时输出 `null`，不用 0 冒充。

## 代码位置

- `src/agc_ground/src/hybrid_astar_se2_planner.cpp`：`plan_budget_*` 声明与 tick 内的 `remaining()` / 端到端超时判定；`publishPath(result, stamp)` / `publishDegeneratePath(stamp)` 的提交时刻打戳；`anchorAheadFor`（锚点提前量）、`prepareAnchor` / `commitPath` / `clearCommittedPath` / `needReplan`（尝试与提交分离）；节拍入口的快照（`map_tick_` / `ground_snapshot_tick_` + `input_mutex_`）与 `commitPoseTolerance`；`resumeDeferredCommit` 的新快照复核。
- `src/agc_ground/include/agc_ground/path_continuity.hpp`：`buildArcLengthTable` / `projectOntoPath` / `selectAnchor` / `extractByArcLength` / `assemblePath` / `classifySweep`。
- `src/agc_ground/include/agc_ground/ground_map_snapshot.hpp`：`cells()` 的两条返回路径（原图裸指针 / 私有栅格）与 `freshPair`。
- `src/agc_ground/include/agc_ground/planner_engine.hpp`：`validatePath` ② 的两档走廊。
- `src/agc_ground/include/agc_ground/footprint_checker.hpp`：`corridorClearance(..., block_unknown)`。
- `src/agc_ground/include/agc_ground/planner_types.hpp`：`commit_unknown_scan_m`。
- `src/agc_rl/agc_rl/path_consumer.py`：`path_life_speed_limit`、`pilot_binding_ok`。
- `src/agc_rl/agc_rl/inference_node.py`：逐拍寿命限速接线、领航点版本绑定、`_path_progress_s`。
- `src/agc_ground/config/ground.yaml`：`plan_budget_*` / `replan_*` / `max_path_age_s` / `commit_unknown_scan_m` / `replan_anchor_*`。
- `src/agc_rl/config/rl.yaml`：`path.max_age_s` / `path.life_*`。
- 测试：`src/agc_ground/test/test_planner_algorithms.cpp`（`PlannerCorridor.UnknownBlocksOnlyWhenCommitGateAsks`、`PlannerCommitGate.*`）；`src/agc_ground/test/test_path_continuity.cpp`（投影 / 限界 / 旋转屏障 / 拼接 / 桥段分类）；`src/agc_rl/test/test_path_consumer.py`（寿命限速与绑定）。
