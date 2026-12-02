<a id="top"></a>
# 任务 FSM、起始事务与终态锁存

> **结论**：起始事务不阻塞节点、门禁绑定复位后的新鲜数据；复位是原子事务、失败即回滚；命令幂等且终态锁存到 episode。

## Status

accepted（2026-11-02）

## 背景

三个相互咬合的缺口把「一回合」变成不可判定的东西：

- **起始门禁竞态**：起始服务在单线程回调内阻塞等待复位，等待期间自身的订阅**停止更新**，于是「reset 后再校验」实际读的是阻塞前缓存；且数据无年龄、时钟仅判 `now > 0`。
- **复位非事务**：复位只有两次非原子写位姿，目标写失败会留下「车已移动、目标未复位」的中间态；可复位态集合漏掉成功终态；启动定时器绕过门控。
- **命令非幂等**：start 无允许态检查（active 期间重入会先复位再无条件置失败）、abort 无条件覆写终态、终态不记归属 episode、调用结果把「超时」与「失败」混为一谈。

此外目标机按**首帧里程计**起算运动（起点依赖启动快慢、多回合累积偏差）。本篇一并收敛。

## 决策

### (a) 起始事务不阻塞节点（单线程事件驱动 + 原生 Action）
`task_manager` 运行在**单线程事件驱动执行器（`SingleThreadedExecutor`）**上，所有订阅、定时器、服务回调与异步服务应答在单线程串行执行，从根源消除跨回调组共享成员的数据竞争，并移除独立辅助客户端节点与回调内阻塞等待（`sleep_for` / `spin_until_future_complete`）。启动编排抽离为零 ROS 依赖的纯状态机核 `StartTransaction`，全部外部服务调用（场景复位、相位复位、空中控制权释放）统一采用 `async_send_request` 异步回调，超时或取消时立即通过 `remove_pending_request` 清理待决请求；悬停等待阶段以仿真时钟计时。对外同时提供：
- 原生 ROS 2 Action `/agc/task/run_mission`（`agc_msgs/action/RunMission`），支持分阶段 `Feedback`（`WAIT_SCENARIO_READY` → `RESETTING` → `WAITING_EPOCH` → `RESETTING_PHASE` → `WAITING_GATES` → `WAITING_AIR_HOVER` → `RELEASING_CONTROL` → `ACTIVE`）、任意阶段即时 `Cancel` 与终态结果回传（支持 `start_only` 仅编排启动模式）；
- 既有兼容服务 `/agc/task/start`（通过延迟应答异步回传，不阻塞执行器）与 `/agc/task/abort`（支持即时取消进行中的启动事务而不覆写既有状态/终态锁存，或在活跃态中止任务）。

`scenario_reset` 仍为其复位服务与启动定时器配置独立互斥回调组，使事务回调内有界等待期间真值/里程计缓存持续刷新。

### (b) 门禁绑定「复位后新鲜数据」
复位完成时刻取复位源在读回成功时记录的**仿真提交时间**。门禁数据须**到达时刻 ≥ 该时刻且年龄 ≤ 上限**（里程计类与命令回环各有上限）；复位完成瞬间适配器尚未发下一帧，故先做**有界等待**（上限取里程计年龄门限）；超时仍无新样本即判失效并给出原因。

### (c) 时钟门 = 进展校验，世界名 = 配置校验
起始事务在复位和相位复位完成后记录本事务的时钟起点。沿用复位后新鲜数据的单调墙钟预算，同时等待正的仿真时间严格超过事务时钟起点和复位完成时刻。无时钟、冻结或最终仍未越过起点的回退各自保留可观测的拒绝证据。状态发布定时器无需参与起始判定。世界名比较保留为**配置校验**。应答与日志记录复位时刻、事务时钟起点、最终时钟、各门数据到达时刻和世界名。

### (d) 复位 = 受控事务：门控窗口
可复位态 = 全部**非 active** 态（含全部终态）；active 三态一律拒（`not_resettable`）。门控通过即撤销运动许可——非 active 期间无授权命令者，「停止执行」在策略层面已成立。

**门控窗口裁定**：[#task-gating](#task-gating) 的「运行期」明确为**任务已获运动许可（active）期间**，即「复位允许窗口 = 非 active + 受控事务；禁止窗口 = active」。这是**措辞澄清**、非语义变更：门控意图是防「active 期间复位覆盖出生位」，同时又要求 start 前复位（此刻尚未 active）——只有把「运行期」锚定 active 才不自相矛盾。

### (e) 停止执行 = 门控 + 静止证据（不新增命令者）
复位节点 **SHALL NOT** 发布任何速度命令（唯一命令车体运动的通道仍是执行中继；唯一允许的例外是场景复位的位姿写入）。复位前订阅里程计取线速度模长，做有界等待，低于静止阈值即视为静止并记录证据。该等待**非致命**：残余是滑行且随后被 teleport 中和；非静止只记证据（速度 / 等待时长），不阻断复位。

### (f) 读回前置 + 原子事务 + 回滚
订阅真值旁路缓存最新位姿，作为「写入前状态」与回滚目标；写入前该缓存须新鲜，否则判 `gt_stale`。事务顺序：写车 → **读回校验**（对有界容差）→ 写目标 → 读回校验。任一步失败 → **回滚**已写入实体到写入前位姿；回滚再失败 → 置**持久**标记并追加 `env_rebuild_needed` 后缀。**绝不留中间态**。

**关键事实**：对**不存在**的实体名，写位姿服务仍返回成功 ⇒ **任何「写入成功」判据都不得只看服务返回值**，必须以真值读回为准。理由码覆盖：不可复位 / 无候选 / 真值过期 / 车写入失败 / 目标写入失败 / 车读回不符 / 目标读回不符 / 回滚失败。

### (g) epoch 与 car_start 仅成功发布
完整成功后 epoch 自增，复位节点发布 epoch（transient_local）与带提交时间的出生位。内部 `/agc/scenario/reset_transaction` 用 `agc_msgs/srv/ResetScene` 返回请求 ID、提交 epoch 和仿真提交时间。应答超时可能已经提交，同一请求 ID 在同一复位进程内返回原结果且不再次写位姿。明确失败后的下一次尝试使用新 ID。兼容 Trigger `/agc/scenario/reset` 与启动期初始复位共用受控复位门。

### (h) FSM 允许态矩阵
| 命令 | 接受态 | 拒绝态（回显当前态；不 reset / 不 fail / 不覆写） |
|---|---|---|
| `/agc/task/start` | `IDLE` + 任一终态 | active（`AIR_SEARCH` / `TARGET_ACQUIRED` / `GROUND_APPROACH`） |
| `/agc/task/abort` | active | `IDLE` + 任一终态 |

`onStart` 在**任何** reset 之前判 `isActive`；`onAbort` 判 `!isActive`。两者均不再触发侧效应。

### (i) 调用结果三分
调用结果**三分**：`Ok` = 收到应答且成功；`Failed` = 收到应答但失败（**确定性**门禁失败，允许置 `INFRA_FAILURE`）；`Indeterminate` = 服务未就绪或调用超时 / 取消（**非确定性**，**仅**返回失败，**不改**状态）。超时须清理待决请求；超时值由参数注入（复位与相位复位共用）；best-effort 语义不变。

### (j) 终态锁存 + episode 关联
锁存终态 + 所属 episode 通过**唯一入口** `enterTerminal(s, reason)` 写入：先记「锁存终态 + 所属 episode」再切状态。所有进终态路径统一走它；非终态转换仍走普通切换。迟到命令据此拒绝并回显，不覆写锁存结果。

### (k) 新 episode 由显式 start 创建
start 成功路径清锁存。启动事务以匹配请求 ID 的成功回执确定本次 epoch，有界等待同值广播后才发布 episode（transient_local，**非命令者**）。缺少对应广播或启动过程中 epoch 被替换时拒绝启动。启动回放 trace v2 记录回执输入，v1 启动回放使用录制版本。

### (l) 目标机 episode 起点协议
- **预热独立于 episode 计时**：启动即记预热起点，达到预热时长才请求 ARM，armed 且不在 offboard 时请求切 offboard（带重试）。预热时间**不进入**轨迹参数——它属链路就绪，不是任务推进。
- `full` 场景首次提交前，目标驱动等待复位 epoch，场景事务可写入目标出生位。提交后，驱动以首帧有效 PX4 里程计建立起飞原点，再向 PX4 发送预热指令。后续复位使用新鲜真值，以目标驱动的起点容差确认水平悬停范围，并按目标的实际位置校验出生净空。提交时只复位车与轨迹相位，目标机保持 PX4 控制和首次起飞原点。超出悬停范围应答 `target_not_at_spawn`，完整重置由新 launch 承担。
- **epoch 订阅**：严格递增的复位 epoch（transient local）清轨迹起始时刻与起步、链路中断、终止门控，使新 episode 从 `t=0` 开始。
- **起点协议**：起始位姿 = 轨迹在 t=0 的参考。新相位等待任务进入 `GROUND_APPROACH`，等待超时只允许当前活跃任务继续起点判定。未进入 episode 时 setpoint 保持恒定。位置与速度同时满足阈值并持续一段时长才置起始时刻，切换时连续。
- **轨迹**：`static` 保持原点；`linear` 沿 +y 匀速；`maneuver` 走圆周，**t=0 落在圆周定义点**（与场景登记一致）；高度 = 原点高度 − 相对高度。
- **运行区边界**：setpoint 水平距原点超过半径时**夹持到边界点**并置终止标志，此后时间继续但 setpoint 停在边界（**不外推**）；起始位姿同样受夹持。
- **CLEAR 重基准**：从 link_lost 恢复到 false 且起始时刻已定时，把暂停时长加回起始时刻，参考从**链路中断发生时刻**连续续上（不跳变）。link_lost 期间停发 Offboard 流触发失效保护的语义不变。链路中断命令的来源见 [ADR-0015](0015-link-loss-authorization-and-confirmation.md#top)。
- **参数**（单一注入，节点不得覆写）：命名空间 / 目标系统号 / 运动模式 / 高度 / 速度 / 半径 / 频率 / ARM 重试 / 起点容差与速度阈值 / 起始驻留时长 / 运行区半径；场景层只覆盖运动模式 / 速度 / 半径。

### (m) 里程碑是否等价终态由单一参数决定

新增**单一注入**参数 `tracking_milestone_is_terminal`：缺省 `true`（既有行为完全不变）；置 `false` 时里程碑仍置标志位并随状态话题正常发布（**指标口径不变**）但**不**进终态，FSM 留在接近态，结局交由链路中断确认或时限超时（超时一律失败）。不改驻留时长 / 跟踪距离 / 时限，也不改场景期望终态（**不**用「改期望」迁就实现）。

### (n) 任务门控与场景复位

<a id="task-gating"></a>

- 任务门控 `/agc/task/start`；状态 `/agc/task/state`（`AgcTaskState`）。
- 场景复位 `/agc/scenario/reset`；`scenario_reset` 受**运行期门控**（非运行期不得写位姿）。

### (o) 终态语义

<a id="terminal-semantics"></a>

- 地面任务**跟踪**终态统一为 `TRACKING_SUCCESS`（"抵近并持续跟踪"）。
- **链路中断确认**终态为 **`CAPTURE_CONFIRMED`**（见
  [ADR-0015](0015-link-loss-authorization-and-confirmation.md#top)），`reason_code` 取
  `LINK_LOSS_RTL|LINK_LOSS_LAND|LINK_LOSS_HOLD|LINK_LOSS_LOST`；**不新增消息枚举**
  （消息字段 / 顺序不得变更，见 [ADR-0020](0020-package-boundaries-and-runtime-topology.md#messages)）。
  该枚举名为历史遗留，语义仅为链路中断确认，不含任何物理载荷判定。
- 失败 / 中止终态：`MISSION_FAILED`（超时 / 未达成）、`ABORTED`（外部中止）、
  `INFRA_FAILURE`（门禁失败）。

## 不做什么（边界）
- **不**引入 `bt_navigator` / 行为树；`task_manager` 仍是自研确定性 C++ 状态机。
- **不**新增第二 ROS 命令者；`scenario_reset` 不发布 `cmd_vel`；`/agc/task/episode` 与
  `/agc/scenario/reset_epoch` 都是状态话题，不是命令口。
- **不**改冻结 9 消息 ABI；既有 `/agc/task/start` 与 `/agc/task/abort` 沿用 `std_srvs/Trigger`，新增原生 Action `/agc/task/run_mission`（`agc_msgs/action/RunMission`）作非阻塞编排接口。
- **不**让复位 bypass 门控；**不**在非确定性失败时改状态；**不**在 active 期间接受 start。

**被否方案**：

- **保持两次非原子 `set_pose`** —— 被否：目标写失败即留中间态。
- **复位前由 `scenario_reset` 发零速 `cmd_vel`** —— 被否：新增第二命令者，违反唯一执行口。
- **只用 `set_pose.success` 判写入成功** —— 被否：实测对不存在实体仍为 true。
- **超时 / 取消也一律置 `INFRA_FAILURE`** —— 被否：把非确定性当确定性失败，慢应答会污染状态。
- **用 `/agc/task/state` 相位变化当 episode 信号** —— 被否：相位不是「复位完成」的权威时刻。
- **`maneuver` 从原点起跳渐进到圆周 / 越界后继续外推** —— 被否：前者使 t=0 与场景登记不符，
  后者越出实验口径边界。
- **无条件取消里程碑终态（不加参数）** —— 被否：会改变所有跟踪类场景的既有行为，破坏历史证据可比性。

## Consequences
- **正面**：事务期间订阅不再冻结；门禁判定可复现（epoch + 年龄 + 时钟进展）；复位不留中间态；
  start / abort 幂等、终态可归属 episode；目标机起点不依赖启动快慢（同进程多回合两次启动的路径长度差 `< 0.05 m`，
  CLEAR 后 `|x_after - x_before| < 0.3 m`）；场景复位语义恢复登记。
- **代价 / 限制**：关闭里程碑终态的场景 episode 时长会延长或走到 `t_max` ⇒ 固定观测窗口内的行为
  随之改变，**本改动前后的 P1 数值不可混用**；语义改变前产生的旧判定保留原样，只标注其口径已被取代。
- **验证**：起始门禁（epoch + 年龄 + 时钟进展）有专项核查；幂等 / 锁存 / 慢应答由台架用例覆盖；场景复位语义有整链证据。
- **回归防线**：配置断言 `tracking_milestone_terminal_is_boolean` + 全场景静态扫描（当前不应有任何场景关闭里程碑终态，已接入 `coltest`）。
- **风险标注**：目标机闭环跃迁以**已观测 setpoint 流**验证（台架飞控无真实机体动力学）；真实飞控 Offboard 下从起点稳定到接管的行为需整链对拍。

## 代码位置

- 任务状态机与编排：`src/agc_task/src/task_manager.cpp`（单线程 Actor / Action 与延迟应答适配）、`src/agc_task/include/agc_task/{task_fsm,start_transaction,goal_pilot}.hpp`（纯 C++ 核）、`src/agc_msgs/action/RunMission.action`
- 复位事务：`src/agc_task/src/scenario_reset.cpp`（[ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)）
- 目标机起点协议：`src/agc_task/src/target_driver.cpp`
- 参数：`src/agc_task/config/base.yaml`（单一注入）、`src/agc_task/config/scenarios.yaml`（场景层覆盖）
- 状态与门控话题：`/agc/task/state`、`/agc/task/episode`、`/agc/scenario/reset_epoch`、`/agc/scenario/car_start`

## 参考
- [ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)（出生净空与场景复位事务）
- [ADR-0015](0015-link-loss-authorization-and-confirmation.md#top)（链路中断授权、作用包络与真实确认）
- [ADR-0015](0015-link-loss-authorization-and-confirmation.md#top)（链路中断授权与真实确认）
- [ADR-0016](0016-episode-window-and-sample-validity.md#top)（episode 窗口与有效样本掩码）
- [ADR-0016](0016-episode-window-and-sample-validity.md#time-budgets)（时间预算口径与时钟源）
- [ADR-0038](0038-startup-readiness-gates.md#lifecycle-rebuild)（生命周期可重建与启动健壮性）
- [ADR-0022](0022-research-propositions-and-decision-rule.md#top)（裁定记录与出口闭合）
