<a id="top"></a>
# 时间预算口径与时钟/源时刻

> **结论**：三类时间预算分别成文、互不冒充；任务预算跟随仿真时钟，外部看门狗超时判 infra 且不计成功；参考与目标年龄按源时间计。

## Status

accepted（2026-11-02）

## 背景

系统里同时存在三种互不对应的计时：任务超时用**仿真时钟**、跑批器用**单调墙钟**、进程时长用**稳态时钟**。后果是**不同实时因子下的成功率 / 耗时不可比**：暂停仿真不触发任务超时，慢仿真却可能先耗尽跑批器预算；「任务超时失败」与「基础设施看门狗」被混为一谈。

空中与地面各有一次「把接收时刻当测量时刻」的缺陷：参考 / 目标年龄用接收时刻重置，旧包重放会被「变新鲜」；地面里程计用发布时刻当消息时间戳、把负年龄钳为 0、速度历史不与复位关联，于是 teleport 位移被差分成非物理速度尖峰。

契约真源见 [#hard-constraints](0020-package-boundaries-and-runtime-topology.md#hard-constraints)、[#terminal-semantics](0014-task-fsm-and-scenario-transaction.md#terminal-semantics)、[#namespace](0020-package-boundaries-and-runtime-topology.md#namespace)、[#params](0020-package-boundaries-and-runtime-topology.md#params)。

## 决策

### (a) 三类时间预算口径成文并命名（互不冒充）

| 口径 | 时钟 | 归属 | 参数入口 | 语义 |
|---|---|---|---|---|
| `mission_sim_budget` | 仿真时钟（当前 − 起始） | 任务层 | `t_max_s`（单一注入） | **任务预算**：episode 任务超时判据（超时算失败） |
| `episode_wall_watchdog` | 单调墙钟 | 跑批器 | `--wall-watchdog-s`（缺省回落 `--timeout`） | **外部看门狗**：墙钟等待上限；超时判 **infra**、**不算成功** |
| `process_wall_duration` | 稳态时钟 | 运行日志 | `duration_s`（run 产物字段） | **进程时长**（含预热 / 关闭）；仅记录，**不**参与 episode 判定 |

三者以 `TIME_BUDGETS` 显式标注时钟 / 归属 / 参数入口。

### (b) 任务预算选 `mission_sim_budget`（ROS 仿真时钟）

任务成功 / 失败是**任务语义时间**上的判据，故任务预算**必须**跟随仿真时钟：仿真暂停（时钟停发 / 实时因子为零）时任务时间**不推进**，**不得**因此误判任务超时。**不**把所有定时器一律改墙钟；墙钟看门狗仅作**外部兜底**（防跑批器无限等待），进程时长仅作运行观测。

### (c) 墙钟看门狗超时的显式分类（且不算成功）

episode 结束判定**收敛到唯一函数** `classify_episode_outcome(...)`：

- 达任务终态（成功类）→ `mission_terminal` / 任务预算口径；
- 达任务终态（失败 / 中止类）→ `mission_terminal` / 任务预算口径；
- 终态为基础设施失败 → `infra_failure` / infra；
- **未达终态（被墙钟看门狗停止）** → `wall_watchdog_timeout` / **infra** / 看门狗口径 / **不计成功**。

即外部看门狗超时写**显式 infra 分类**且不计成功，与任务层判定的失败严格区分。

### (d) RTF 与起止事件记录（同一 run 可比）

- **跑批器**：每 episode 记墙钟起止与耗时、仿真起止与耗时、以及**实时因子**（仿真增量 / 墙钟增量）；报告汇总实时因子均值。记录自 episode 开始（监视器在启动子进程前建立、订阅时钟），故不同实时因子下的成功率 / 耗时可按「仿真时间」与「墙钟时间」分别区分。
- **运行日志**：摘要新增时长口径标识、墙钟起止事件、仿真起止与实时因子；`duration_s` 语义不变（进程墙钟）。

### (e) train / eval 同一预算语义（不产生第三套口径）

`classify_episode_outcome` 是 **episode 结束判定的唯一来源**：评估适配器直接调用；训练适配器落地时**必须复用**同一函数，**不得**自造独立的步数预算或结束语义。参数单一注入：任务预算经配置，看门狗预算经跑批器命令行。

### (f) 参考 / 目标年龄以源 `header.stamp` 计（不以接收 `now` 覆盖）

取**消息自身时刻**作源时刻；未设源时间（全 0）才退回接收时刻（兼容未置时间戳的发布者）。旧包重放（时间戳在过去）→ 按源时间判年龄 → **过期即拒**，**不**因接收而「变新鲜」。

### (g) 目标门 = 源时间窗 且 `confidence ≥ confidence_min`

目标新鲜 = 年龄落在窗口内**且**置信度 ≥ 最低置信度（默认 0.5 s / 0.5，对齐契约）。**低置信度的持续消息** → 目标视为过期 / 冻结（**不**仅凭「消息新鲜」继续跟踪）。

### (h) 已获模式 + 显式 hold，不静默回落基础轨迹（r-032）

跟踪节点记录**是否已获目标**（首次成功采用参考时置位，并记最后有效参考）。参考来源三分：

- `tracking`：参考与目标**均新鲜** → 采用跟踪参考（覆盖基础轨迹）；
- `hold`：**已获目标后**失参考 / 失目标 → 显式 hold（保持最后有效参考位置，**速度 / 加速度前馈清零**），**不**回落基础轨迹；
- `base`：**从未获目标** → 正常基础轨迹。

新 episode（激活 / 接管 / 相位复位）重置获标标志、冻结标志与最后有效参考。

### (i) `rl_offset` 寿命 / 生效窗口 + 能力限幅

策略偏移以**源时间**判寿命（超时归零）；应用时**幅值限幅**；**仅正常跟踪模式生效**——hold / base 模式**不**叠加偏移，从而区分「安全层必要修正」与「追逐旧目标」。

诊断：跟踪状态话题每拍发 JSON（含获标 / 冻结 / 来源 / 新鲜度 / 偏移是否应用与限幅 / 安全层是否介入），非 ABI、非命令者。

### (j) 地面 odom：源采样时刻 = 发布时刻（仅新样本发布，不静默外推，r-039）

- 记录**源样本时刻**；仅当**有新样本**时才发布里程计 / TF，消息时间戳 = 源样本时刻。
- **不用当前时刻冒充测量时刻**；**不引入**任何静默外推。TF 连续性由「源率 = 里程计率」承载；无新样本时**停发**里程计 / TF 并以有效性标志显式表达（与「缺变换即显式错误」的惯例一致）。
- **负年龄 / 时钟回拨 → 显式无效**：年龄用**有符号**值（当前 − 源采样时刻）；负年龄判时钟异常并置无效；超龄判陈旧并置无效。**删除**把负年龄钳为 0 的写法。
- **复位 epoch 清空速度历史**：订阅复位 epoch（transient_local）；**epoch 变化即清空历史**，重建足够样本前**速度输出 0**。另有**位置跳变守卫**（相邻样本位移超阈值即清历史），与 epoch 订阅**双保险**（覆盖 teleport 样本先于 epoch 消息到达的时序）。
- 诊断话题为 latched 字符串，内容含状态 / 年龄 / epoch；参数经 launch 单一设置，节点不覆写。
- 边界不变：里程计与有效性话题的帧与语义不变；twist 仍按 ROS 约定表达在车体系。

### (k) 取证与验收

- **时间预算**：暂停仿真时任务预算**不触发**而墙钟看门狗判超时（infra）；恢复时钟后按仿真时钟触发任务失败；实时因子由墙钟 / 仿真两组量算出；`classify_episode_outcome` 全仓**恰一处**。
- **空中**：四场景（已获后失参考 → hold 不回落；旧参考重放 → 按源时间拒；低置信度持续 → 冻结不跟随；偏移超幅 → 限幅、源停即归零）由台架核查覆盖；该台架隔离安全层，非整链 / 非 GUI。
- **地面**：真实二进制 + 合成真值 / epoch 的四场景（断源 / 旧样本 / teleport / 时间跳变），同一时间轴记录真值速度与里程计速度；验证点：时间戳逐条等于源样本、时间戳在未来判时钟异常、teleport 后重建前速度为零且无尖峰。

## 不做什么（边界）

- **不**把所有 timer 一律改墙钟（仿真暂停会误判任务超时）。
- **不**以固定 `sleep` 代就绪、**不**以 0 冒充空指标。
- **不**在无新样本时用速度外推模型把缓存位置包装成「当前测量」（会让 `age` 又趋 0，重造口径混淆）；极低源率场景是否需要**显式**外推（须诊断标注 `extrapolated`）本批不做，按需另议。
- **不**保留负年龄钳 0，**不**只加告警而不改发布 `stamp`。
- **不**用 `/agc/scenario/reset` 服务调用当复位时序信号（服务不携带「已完成 teleport」的可靠时序）。
- **不**改冻结 9 消息 / 服务 ABI、**不**变唯一执行口语义、**不**新增第二 ROS 命令者；新增字段仅落 run 产物与诊断话题。
- **不**把「正常丢包的冻结」与「全链故障保证」混为一项验收。

**被否方案**：

- **维持三套口径互不对应、runner 超时写 `ACTIVE` 无分类** —— 被否：跨 RTF 不可比，infra 看门狗与失败混淆。
- **训练侧另立 step budget** —— 被否：违反「train / eval 同一预算语义」，会产生第三套结果。
- **新增带时间字段的冻结 9 消息承载 RTF** —— 被否：违 ABI 与唯一执行口语义；RTF / 起止仅落 run 产物即可。
- **继续用接收 `now` 判参考年龄** —— 被否：旧包重放会"变新鲜"，源时间语义丢失。
- **目标门继续 1 s 且不检 confidence** —— 被否：与契约（0.5 s + confidence）不一致。
- **获后失参考仍回落基础八字** —— 被否：正是「获后故障退回八字」的病灶。
- **offset 永久叠加** —— 被否：会掩盖真实安全约束、追逐旧目标。
- **地面 odom 用显式速度外推到当前时刻** —— 被否：把缓存位置重新包装成当前测量，`age` 又趋 0。
- **只订阅 `/agc/scenario/reset` 服务调用清历史** —— 被否：缺可靠时序。

## Consequences

- **正面**：三类时间口径分别标注、互不冒充；外部看门狗超时写显式 infra 分类且不计成功；暂停仿真不触发任务预算、恢复后按仿真时钟触发；run 证据含 RTF 与起止事件；参考 / 目标年龄以**源时间**计，旧包过期即拒；获后失参考进入显式 hold；`rl_offset` 有寿命 + 限幅且仅正常跟踪生效；地面 odom 的 `header.stamp` 如实表达源采样时刻，teleport 不再产生速度尖峰。
- **代价 / 限制**：新增若干年龄 / 置信度 / 偏移寿命与幅值参数（承载者登记在配置真源）；地面里程计发布率**随源率**，无新样本时**停发**里程计 / TF——下游须改以有效性标志 / 诊断话题判失效（任务层门禁与基线控制器已适配）；墙钟看门狗与任务预算的边界须靠预算标识字段区分。
- **未决 / 后续**：整链（含 PX4 / GUI）的空中冻结行为属后续；冲突恢复后是否需重置参考相位另裁；极低源率的外推模型未引入。

## 代码位置

- 任务预算与判定：`src/agc_task/src/task_manager.cpp`、`src/agc_task/config/base.yaml`（`t_max_s`）
- episode 结束判定唯一来源：`scripts/tools/episode_runner.py`（`classify_episode_outcome`）
- 运行日志起止与实时因子：`src/agc_task/src/run_logger.cpp`
- 空中参考 / 目标门与 hold：`src/agc_air/src/trajectory_tracker.cpp`、`src/agc_air/config/air.yaml`
- 地面里程计：`src/agc_perception/src/ground_odom_adapter.cpp`、`src/agc_perception/config/perception.yaml`
- 核查：`scripts/checks/check_time_bases_and_rtf.py`、`check_ground_odom_timebase.py`

## 参考

- 契约：[#hard-constraints](0020-package-boundaries-and-runtime-topology.md#hard-constraints) / [#terminal-semantics](0014-task-fsm-and-scenario-transaction.md#terminal-semantics) / [#namespace](0020-package-boundaries-and-runtime-topology.md#namespace) / [#params](0020-package-boundaries-and-runtime-topology.md#params) / [#messages](0020-package-boundaries-and-runtime-topology.md#messages)
- 相关决策：[ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top)（产物与证据纪律）、[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)（验收判定与覆盖矩阵）、[ADR-0014](0014-task-fsm-and-scenario-transaction.md#top)（任务 FSM 与终态锁存）、[ADR-0012](0012-spawn-clearance-and-reset-transaction.md#top)（复位事务）、[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)（真值派生感知）、[ADR-0003](0003-open-source-reference-absorption.md#top)（开源参照项目吸收）

