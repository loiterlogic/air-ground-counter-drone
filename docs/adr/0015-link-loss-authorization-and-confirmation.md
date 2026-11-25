<a id="top"></a>
# 链路中断：单一授权、真实确认与因子分离

> **结论**：链路中断授权只由一处裁决（命令合法 ∧ 包络新鲜），注入执行者只消费已校验事件；授权、发送、回执单独都不算成功，只有真实状态持续达标才确认。

## Status

accepted（2026-11-02）

## 背景

链路中断是最容易造假的一环，但它最容易造假：只要「发了命令」就算成功，链路中断成功率与论文结论立刻失真。三个典型坑：**双授权路径**（执行者直订原始命令话题、绕过包络裁决）、**发送即确认**（发完命令立即上报成功）、**因果混淆**（把「停发 Offboard」写成数据链失联等价，且让「停流」同时镜像强制返航，使三种机制无法区分）。

本篇把链路中断拆成「意图 → 授权 → 发送 → ACK → 真实状态 → 持续行为」的证据链，并锁定运行时参数使因果可复核。

## 决策

### (a) `link_loss_monitor` 是唯一授权 / 确认裁决者

- **授权**：仅当「命令合法」**且**「作用包络**新鲜**」才产出**已校验授权事件**（发布到 `/agc/task/link_loss_state`）并发送强制模式命令；未知命令 / 包络外 / 包络过期（未就绪）一律**不产出事件**。
- **作用包络**：`/agc/task/envelope_link_loss`（`std_msgs/Bool`，20 Hz）由 `link_loss_gate` 发布，模型为 `behavioral_range_gate`：高度带 `[link_loss_envelope_min_alt_m, link_loss_envelope_max_alt_m]` ∧ 水平距离 `≤ link_loss_envelope_max_range_m`，高度取 `h = target.z − car.z`。输入失效即停发（停发即失效）。
- **包络新鲜度**：参数 `envelope_max_age_s`（默认 **0.5**）。判据 `envelope_in_ and last_env_rx_ is not None and (now − last_env_rx_) <= envelope_max_age_s`——**包络过期视同包络外**（与「包络以 20 Hz 发布、停发即失效」的语义一致）；日志区分「包络外」与「包络过期 / 未就绪」两种措辞。
- **单一消费**：注入执行者**删除**原始命令订阅，改订已校验事件；未授权键（空 / `LINK_LOSS_NONE`）不触发停流；其余键触发**停发 Offboard 流**（语义见 (e)）。
- **不新增命令者 / 命令话题**：复用既有 `/agc/task/link_loss_state` 作已校验事件（`task_manager` 已在消费）。`LINK_LOSS_NONE` = **释放**（非注入）：`''` / `NONE` / `CLEAR` 输入 → **始终**发出 `LINK_LOSS_NONE`，从不受包络 / 新鲜度门控。

### (b) 真实行为确认：授权 / 发送 / ACK 单独都不算成功

- 授权裁决者订阅目标机飞控的 `VehicleStatus`（BEST_EFFORT）。发送后开**确认窗口** `link_loss_confirm_window_s`（默认 **3.0 s**）；**仅当**实际 `nav_state`（在新鲜度阈值内）**等于所命令模式**且**持续 ≥ `link_loss_sustain_s`**（默认 **1.0 s**）才发布确认。
- `ACK` = 窗口内首次收到状态流，**仅作证据、不作确认**（对齐「goal accepted ≠ result succeeded」）。模式中途退出会**重置**持续计时起点。
- **两条新增状态通道**（`std_msgs/String`，非冻结 9 消息、非命令话题）：`/agc/task/link_loss_confirm`（仅在满足真实条件时发布一次）与 `/agc/task/link_loss_evidence`（全量证据 / 负例，可审计）。
- **任务层只认已确认事件**：回调**仅**对正向集合置链路中断原因；`reason_code` 与 FSM 分支不变。**授权事件不再被任务层订阅**，故单独不足以确认。

### (c) 负例分类（不确认，逐条落证据）

窗口到期未确认时按**实际观测**分类：目标状态从未出现（飞控缺席 / sysid 不符）、曾见但窗口内无状态（链路断续）、有状态但未达目标模式（命令被拒 / 目标系统不匹配）、曾达模式但未持续够久（短暂进入后退出）。四类各落一条负例事件。

释放路径：空 / `NONE` / `CLEAR` → 取消待确认，授权话题照旧发释放事件、证据话题记一条释放记录。

### (d) 三类独立实验因子（`factor` 标签）

1. **强制模式**：返航 / 降落 / 悬停经 uXRCE 发强制 `SET_NAV_STATE`，对应固定状态码。
2. **仅断 Offboard**：`LOST` **只**停发 Offboard 流、**不发**模式命令；随后行为由运行时锁定的 offboard-loss 参数解释，确认期望状态 = 该参数的映射值（默认位置控制）。
3. **数据链失联**：**未实现**（见边界）。

因子标签随证据串落证据话题；确认话题取值**恰为**链路中断结果标识（**不**追加因子），以保持任务层的精确匹配。

### (e) 「停流 ≠ `NAV_DLL_ACT`」事实更正

停发 Offboard 流触发的是 **offboard-loss**（超时 + 一个恢复动作参数），**不是** data-link-loss（后者由另一个独立参数控制、默认关闭）。两者语义与参数都不同，**不得**互相代称。原「停流等价于飞控自身失效保护」「模拟链路被切断」「以返航近似停流」等叙述**作废**。

### (f) 运行时参数锁定与记录

- **单一真源** `src/agc_task/config/px4_failsafe_lock.yaml`（非 ROS 节点参数，顶层平铺）：offboard-loss 超时与恢复动作、数据链失联动作、以及仿真时间源开关（见 [ADR-0027](0027-uxrce-startup-reproducibility.md)）。
- **注入**：`scripts/tools/lock_px4_failsafe_params.sh` 读该真源，生成 SITL 启动参数文件；写前备份一次原始文件；SITL 目录不存在则告警并不阻断 launch。**只写 build 产物，不改 PX4 源码**。
- **接线**：launch 的 `actions` **开头**插入该脚本，确保在 PX4 定时器之前执行。
- **记录**：run 证据记运行时参数及其来源，值取自**实际注入**的文件，**不以源码默认代填**。

## 不做什么（边界）

- **不**保留双授权路径（注入执行者不得自行解析原始命令 / 自行做包络裁决）。
- **不**新增专用命令话题、**不**新增第二 ROS 命令者、**不**改冻结 9 消息 / 服务 ABI（新通道均为 `std_msgs/String`）。
- **不**用「收到任一 `VehicleStatus`」当确认（ACK ≠ 效果）；**不**以「达到模式」为唯一判据而不要求持续。
- **不**让 `task_manager` 自行订 `VehicleStatus` 判定（重开双裁决）。
- **不**运行期读 PX4 参数代替启动锁定；**不**以源码默认值代填运行值。
- **数据链失联因子未实现**：本项目未切断真正的数据链，对应动作保持默认关闭；如实标注、**不声称已隔离**。
- **不**在本条范围内实现真实 Offboard 动力学与真实电磁场（确认闭环以模拟飞控回读状态流验证，真实 SITL 整链对拍留待后续）。

**被否方案**：

- **保持双路径（driver 直订原始命令）** —— 被否：授权语义不单一、无新鲜度。
- **新增专用「已校验事件」话题** —— 被否：违反「不新增命令话题」；复用既有话题更简且消费方已在用。
- **包络无新鲜度（仅布尔）** —— 被否：包络过期仍授权注入（目标已飞离仍被链路中断）。
- **让注入执行者自行做包络 / 新鲜度裁决** —— 被否：重开双裁决，违背单一授权。
- **保持「发送即 `LINK_LOSS_*` 即确认」** —— 被否：无 status / ack 回读即成功，是能直接产生与实际飞控效果无关的成功判定的缺陷。
- **仅凭 ACK 确认** —— 被否：ACK ≠ 效果，PX4 可能拒命令或模式瞬进瞬出。
- **改冻结 9 消息或新增命令话题来承载确认** —— 被否：改用 `std_msgs/String` 状态 / 事件即可。
- **`LOST` 强制 `LAND` / `HOLD` 近似 offboard-loss** —— 被否：仍是强制模式，掩盖 offboard-loss 与 data-link-loss 的机制差异。

## Consequences

- **正面**：链路中断授权单一化—— 原始意图（未知 / 包络外 / 过期）不再能切断链路；`CAPTURE_CONFIRMED` 只由真实 `nav_state` 持续达标驱动，PX4 缺席 / 无反馈 / `target_system` 不匹配 / 命令被拒 / 模式瞬进瞬出均产出负例事件而不确认；`RTL/LAND/HOLD`（发命令）与 `LOST`（不发命令）在时序日志上可区分；offboard-loss 的因果归因 = 运行时锁定参数。
- **代价 / 限制**：`LINK_LOSS_NONE` 无条件释放，`CLEAR` 后参考从链路中断发生时刻连续续上（`|Δ| < 0.3 m`，重基准语义不变）；因子③未实现，需后续 workstream 单列；确认闭环的置信度受限于假 PX4 harness。
- **验证**：负例与正例各六类用例（无状态 / 目标系统不匹配 / 未达模式 / 短暂进入 / 持续达标 / 仅授权事件）覆盖，且「停流不发模式命令」与「强制模式有命令」在时序上可区分。

## 代码位置

- 授权与确认裁决：`src/agc_task/src/link_loss_monitor.cpp`（包络新鲜度、确认窗口、持续判据、负例分类）
- 作用包络发布：`src/agc_task/src/link_loss_gate.cpp`
- 注入执行者：`src/agc_task/src/target_driver.cpp`（只订已校验事件）
- 任务层：`src/agc_task/src/task_manager.cpp`（只认已确认事件）
- 运行时参数真源与注入：`src/agc_task/config/px4_failsafe_lock.yaml`、`scripts/tools/lock_px4_failsafe_params.sh`

## 参考

- 任务 FSM 与终态锁存：[ADR-0014](0014-task-fsm-and-scenario-transaction.md)
- 时间源与 `UXRCE_DDS_SYNCT`：[ADR-0027](0027-uxrce-startup-reproducibility.md)
- 安全阈值与失效停车：[ADR-0010](0010-safety-thresholds-and-failsafe.md)
- 契约：[硬约束](0020-package-boundaries-and-runtime-topology.md#hard-constraints)、[执行口](0020-package-boundaries-and-runtime-topology.md#execution-port)、[参数入口](0020-package-boundaries-and-runtime-topology.md#params)、[消息](0020-package-boundaries-and-runtime-topology.md#messages)、[终态语义](0014-task-fsm-and-scenario-transaction.md#terminal-semantics)

---

并入：《活动载荷判定与在飞生命周期》
