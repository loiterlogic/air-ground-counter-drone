<a id="top"></a>
# episode 窗口统计与有效样本掩码

> **结论**：统计窗口按 episode 事件分段；陈旧或缺数据不得冒充有效，无数据时输出「不适用」而非 0；捕获事件与驻留判据共用同一 episode 身份。

## Status

accepted（2026-11-02）

## 背景

同一件事的三个断面：**一个 episode 的边界在哪**（窗口从哪开到哪关）、**窗口里每个样本算不算数**（陈旧 / 缺数据不能冒充有效）、**跨 episode 的污染怎么挡**（旧回合的命中、旧目标的近距观测、旧车位置不得拼进本回合）。

病根一致：进程全过程被当统计窗口、终态被后到的任意状态覆写、陈旧扫描按新里程计重复计数、**缺数据反而使指标更好**；捕获裁决无任务门、输入无寿命、一次性标志不复位、消费侧不隔离。任何一条都会让「成功」与「零失败率」失去意义。

## 决策

### (a) episode 事件窗口分段（窗口口径 ≠ 进程口径）

以 task 进入 / 离开 **active**（`AIR_SEARCH` / `TARGET_ACQUIRED` / `GROUND_APPROACH`）为事件边界：

- 进入 active 且无开窗 → **开窗**；
- 有开窗且收到**终态**（`TRACKING_SUCCESS` / `INTERCEPT_CONFIRMED` / `MISSION_FAILED` / `ABORTED` /
  `INFRA_FAILURE`）或 `IDLE` → **关窗**，记 `leave_s` / `closed` / `exit_state` / `exit_reason`；
- 开窗期间**每一拍 `odom`** 计入当前窗口计数（`ticks_total` … `scan_samples`）；
- `finalize` 时若仍有开窗 → `closed=false`（显式标注未闭合），`leave_s = have_sim_ ? sim_end_s_ : 最后已知时刻`。

窗口分段使**预热 / 关闭时长不改变**窗口统计。

### (b) 有效样本掩码

每拍（里程计回调）以该拍时刻计算两个布尔量，计数关系 `有效 + 扫描无效 + 动作无效 == 总数` **不变**：

- **扫描新鲜** = **收到过扫描帧**且年龄 ≤ 门限。**不再**要求前向锥有有限回波——「前向锥无回波」是**有效读数**（范围内无遮挡），不是缺数据。旧口径把无障碍场景整窗判为无效。
- **动作新鲜** = 「**状态已知**」（窗口内曾收到过安全层状态）**且安全层存活**（唯一执行口在新鲜窗口内）。因此该门限约束的是**安全层存活证据的年龄**，**不再**约束状态话题逐拍新鲜度。旧口径要求逐拍新鲜已作废：该状态话题是**边沿发布**、非心跳，动作长期不变时一条都不发，逐拍门会把「状态一直是 X」误判为缺数据。
- **本拍有效 = 扫描新鲜 ∧ 动作新鲜**；计数规则：先判扫描、再判动作，否则计有效（其中触发拍与不可行拍分别计数）。「动作无效」计数**保留**（语义 = 该拍安全层不存活 / 状态未知）。
- **净空**：有限回波取最小值；**无回波拍**单独计数（范围内无遮挡）。「不可用」判定改为「是否有新鲜扫描帧」——全窗无回波时最小净空仍为 `null`，但净空本身**不再**标不可用（已知 = ∞）。
- **可标定参数**：两个年龄门限（默认 0.5 s），由 launch **单一注入**，节点不得覆写。
- **代理口径的计算逻辑保持不变**，历史字段在有回波场景**逐值不变**。
- **口径版本**：产物 `definition_version` 记三项（扫描掩码 / 窗口可行性率 / 终态锁存）与命令归因版本；`metrics_comparability` 显式标注：无障碍场景的扫描无效计数与动作长期不变场景的动作无效计数由 100% 降为近零，**与旧口径不可逐值对照**。

### (c) 终态锁存（首个终态）

新增 `terminal_latched_` 与首个终态 `terminal_state_`：仅当收到**终态**且**尚未锁存**时写入一次，
**之后任何 `state` 消息都不得覆写**。`summary` 的 `"terminal_state"`：有锁存终态则用之，否则回落
`last_state_name_`（再空则 `"IDLE"`）；新增键 `"terminal_state_latched"`
（`"first_terminal_latched" | "last_state_no_terminal" | "none"`）。既有 `"reason_code"`（最后一次 `state` 的）
**保留**，另加 `"terminal_reason_code"` 记锁存终态的 reason。

### (d) 无任务 / 无 scan → 拒绝生成可用评价（不以 0 冒充）

聚合窗口量 `agg_ticks_*` / `agg_scan_samples`；`na_reasons`（有序数组）：无窗口 → `"no_episode_window"`；
否则 `agg_ticks_total == 0` → `"no_odom_ticks_in_window"`、`agg_scan_samples == 0` → `"no_scan_in_window"`。
`evaluation_applicable = (na_reasons 为空)`。新增 `"episode_window_metrics"`（`window_count` / 分子分母 /
`ticks_missing_ratio_scan` / `ticks_missing_ratio_action`（`ticks_total == 0` 时 `null`）/
`shield_infeasible_rate_window`）与 `"episode_windows"`（逐窗口）；窗口 `shield_infeasible_rate` 在
`evaluation_applicable == false` 或 `triggered == 0` 时输出 **`null`**；`"not_applicable"` 扩展
`episode_window` / `window_scan` / `window_action` 三键。

### (e) 进程口径与窗口口径互不冒充

`duration_s` / `odom_valid_ratio` / `cmd_vel_rate_hz` / `ticks_*` / `shield_infeasible_rate`（`proxy_v1`）
**保留**为**进程全时长**口径，以 `"process_metrics_note"` 显式标注，与 `episode_window_metrics`
（`window_valid_v2`）互不冒充。三口径（`proxy_v1` / `window_valid_v2` / `gz_contact_v1`）均**不**与旧 RL 安全集
指标直接对照，写于 `metrics_comparability` 与 `definition_version`。

### (f) 捕获事件的 episode 身份：单一来源 `/agc/task/episode`

- **任务窗口门控**：裁决器订阅任务状态，**仅当**处于接近态（有效任务窗口）**且**输入新鲜**且**身份匹配时才允许产出捕获命中。
- **输入寿命与身份**：车 / 目标年龄门限、最低置信度、可选的目标身份校验。源停 / 超龄 / 低置信 → 判失效**不产出**（含不发布作用包络）；身份校验开启时不匹配即**不产出**。
- **episode 一次性复位**：一次性标志与标注消费态随 episode 变化复位，使连续回合可**独立命中**。
- **配套事件（不改冻结 9 消息 ABI）**：`/agc/task/capture_event`（`std_msgs/String`，`transient_local`，**非**命令者），
  值 `CAPTURE_NET ep=<epoch> t=<ros_sec> target=<id>`（可解析）；`/agc/task/capture_hit` **仍恰为** `CAPTURE_NET`；
  `capture_evidence` 保留。参数 `capture_event_topic`（默认 `/agc/task/capture_event`）。
- **身份单一来源**：episode 标识取任务层发布的 episode 话题（transient_local），同时作为射击 id 的 epoch 前缀与新 episode 的火控复位触发；参数单一注入；**在获得 episode 之前不允许开火**（杜绝无身份事件）。
- 旧口径（用**物理复位 epoch** 作身份）**已作废**：启动期「初始门控复位」与任务层自身复位存在双复位竞态，会让物理 epoch 再多 +1，消费侧按不匹配静默拒收命中——实测整批里有多个回合的命中事件被丢弃，其中「initial 在最后」的回合**全部超时、零成功**；改用任务层身份后这些回合全部转为拦截成功。
- **拒收不再静默**：对身份不匹配的配套事件加**限频告警**。
- **消费侧隔离**：`task_manager` 订阅 `capture_event`（`transient_local`）结算 capture（**不再消费裸 `capture_hit`**），
  解析 `ep`，**仅当 `ep == episode_epoch_`** 才接受，不匹配 → 拒收。jam 仍订 `/agc/task/jam_confirm`
  （**保持** `JAM_*` 值，**不**追加 factor）；因不含 `ep`，以「已存在本 episode（`start` 后到达）**且**非 start 前」
  为门槛：`episode_epoch_ < 0` 的 jam 一律忽略；`start` 成功**清空** `capture_reason_` / `jam_reason_` 并记录本 episode
  `episode_epoch_`。
- **先命中者胜按事件时刻**：分别记录最近一次**有效**捕获 / 干扰事件的到达时刻，两者并存时取**更早**者结算，**不再固定捕获优先**（干扰亦可先胜）。

### (g) 连续跟踪 dwell：逐拍判据、分类中断、分段有效时长

在接近态分支内（捕获 / 干扰结算之后）改为**逐拍显式判据**：

- **本拍合法性**：车里程计年龄在门限内；目标存在且车有效且水平距 ≤ 跟踪距离。
- **已有活跃驻留逐拍连续性检查**：任一条不满足即**中断清零**——epoch 变化、目标缺失（**含空数组**）、目标失效（过期 / 低置信）、车里程计失效超龄、换目标身份、包络外、任务暂停（中止时先中断活跃驻留）。
- **无活跃驻留且本拍合法** → 起新驻留（换身份 / epoch 变化后**从 0 重算**，杜绝跨段累计）。
- **分段有效时长记录**：当前有效段起点（与驻留起点同步）、刚被中断那段的时长、本 episode 累计有效时长；中断时结算该段时长、并入累计后发布中断事件再清零。
- **成功语义不降级**：成功仍为「**连续**驻留时长 ≥ 阈值」（起点未被中断）→ 置里程碑标志 + 进成功终态。**不**改为累计接近时长，**不**降低阈值。
- **参数与事件**：车里程计寿命门限与驻留事件话题经配置单一注入；事件话题为字符串、**非**命令者，事件串含起始与中断两类（中断带原因、该段时长与累计时长）。
- **验证**：空数组跨段、换目标身份、停发里程计、epoch 变化、有效段后置空五类用例均按预期中断并给出正确分段时长；重获目标后**不会**过早成功。

### (h) ABI / 命令者边界

新增话题均为标准消息型的**状态 / 事件**（**非**命令者）；**未改**契约冻结 9 消息 / 服务的字段与顺序；命中话题取值仍恰为单一标签；**未新增第二 ROS 命令者**，**未改**唯一执行口语义；**不引入**行为树（任务层仍是自研确定性 C++ 状态机）。物理复位 epoch 仍用于驻留连续性与感知 / 复位簿记，**不**被 episode 身份改动替代。

## 不做什么（边界）

- **不**用进程全时长当统计窗口，**不**以「最后任意 `state`」当终态。
- **不**让陈旧 `scan` 按新 `odom` 重复计数；**不**要求 `collision_monitor_state` 逐拍新鲜（边沿发布语义下不可得）。
- **不**在无任务 / 无 scan 时输出 0 —— 一律 `null` + `evaluation_applicable=false` + `evaluation_na_reasons`。
- **不**把 dwell 改成「累计接近时长」，**不**降低 `t_dwell_s`；**不**让 dwell 跨段 / 跨目标 / 跨 episode 累计。
- **不**直接扩冻结 9 消息（加 `episode` 字段）；**不**把 `episode` 挤进 `reason` 字符串或给 `capture_hit` 追加标签
  （`capture_hit` 必须**恰为** `CAPTURE_NET`）。
- **不**为 jam 统一新增带 `ep` 的配套事件（会改变 `JAM_*` 口径、破坏已验收的 jam 侧）；jam 侧只能以「start 后到达」
  为门槛（**如实限制**），若后续 jammer 能带 `ep` 可升级为强匹配（另项）。
- **不**取消 episode 身份校验（会破坏 episode 隔离，旧事件可结算新 episode）。

**被否方案**：

- **继续用进程全时长口径** —— 被否：预热 / 关闭使统计漂移、缺数据使指标虚高。
- **不设掩码、陈旧 scan 按新 odom 重复计数** —— 被否：重复计数虚增不可行率。
- **无任务 / 无 scan 时输出 0** —— 被否：以 0 冒充有效统计。
- **以「最后任意 state」当终态** —— 被否：会被后续状态覆写（正是病灶）。
- **维持旧式（无任务门 / 无寿命 / 不复位 / 固定 capture 优先）** —— 被否：即跨回合污染缺口。
- **serialize `scenario_reset` 的 initial 与 service reset / 等 epoch 稳定后再锁存 / 解析 reset 应答的 epoch** —— 均被否：依赖时序窗口或非构造性保证，后到的 initial reset 仍会再 +1。
- **只在 `have_target_ && have_car_` 内清零 / 空数组跳过 / 车 odom 无寿命** —— 被否：失联段与不同目标可拼成「持续」。
- **(a)–(h) 组合（窗口分段 + 掩码 + 终态锁存 + 拒绝冒充 + 身份单一来源 + 逐拍 dwell）** —— **采纳**。

## Consequences

- **正面**：`summary` 按 episode 事件窗口分段，预热 / 关闭**不改变**窗口统计；陈旧 `scan` 不再重复计数；
  无障碍 / 动作长期不变场景由「整窗无效」转为**有效**（`shield_infeasible_rate_window` 分母首次可用）；
  终态锁存为**首个**终态；无任务 / 无 scan **拒绝**生成可用评价；捕获事件的产生方与消费方共享同一身份来源，
  启动复位顺序不再影响结算且身份错位有显式告警；dwell **不**跨段 / 跨目标 / 跨 episode 累计。
- **代价 / 限制**：窗口计数依赖**里程计拍驱动**（无里程计则无拍）；合成台架的时钟步进与物理步长存在差异；事件的 episode 语义由「物理复位 epoch」变为「任务 episode」，历史 run 的 ep 与新语义**不可逐值对照**；干扰事件不带 episode 标识，只能以「start 后到达」为门槛（如实限制）。
- **未决 / 后续**：剩余超时（观测饥饿 / hold 正反馈、火控解算偏差、包络不满足）另行诊断；
  判据分支的确定性由契约证据保证（风险置信度：高），真实火控 / 弹道整链对拍留待后续。

## 代码位置

- 窗口与掩码：`src/agc_task/src/run_logger.cpp`
- 捕获身份与消费隔离：`src/agc_task/src/task_manager.cpp`、`src/agc_task/src/capture_adjudicator.cpp`
- 驻留判据：`src/agc_task/src/task_manager.cpp`（`interruptDwell`）
- 参数与事件话题：`src/agc_task/config/base.yaml`、`/agc/task/dwell_event`、`/agc/task/capture_event`、`/agc/task/episode`
- 核查：`scripts/checks/check_episode_window_samples.py`

## 参考

- 评审快照退役：[ADR-0033](0033-review-snapshot-retirement.md#top)
- 契约：[#hard-constraints](0020-package-boundaries-and-runtime-topology.md#hard-constraints)、[#terminal-semantics](0014-task-fsm-and-scenario-transaction.md#terminal-semantics)、
  [#params](0020-package-boundaries-and-runtime-topology.md#params)、[#execution-port](0020-package-boundaries-and-runtime-topology.md#execution-port)、
  [#messages](0020-package-boundaries-and-runtime-topology.md#messages)
- 相关决策：[ADR-0014](0014-task-fsm-and-scenario-transaction.md#top)（任务 FSM 与终态锁存）、
  [ADR-0011](0011-interception-and-fire-control.md#top)（拦截与火控窗口）、
  [ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top)（产物与证据纪律）、
  [ADR-0010](0010-safety-thresholds-and-failsafe.md#top)（`proxy_v1` / `gz_contact_v1` 口径）、
  [ADR-0018](0018-acceptance-and-coverage-matrix.md#top)（验收判定）

