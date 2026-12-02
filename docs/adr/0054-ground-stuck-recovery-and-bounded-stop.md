<a id="top"></a>
# 地面卡死检测与有界恢复：命令源内状态机、非命令型诊断与重算请求、超限锁存 FAILED_STOP

> **结论**：卡死 = 授权与输入可信、命令要求运动，却在仿真时间 4 s 窗口内净平移 < 0.10 m 且无方向一致的转角进展；先归因（跟踪失配 / 安全拦停 / 执行无进展 / 输入失效 / 部分路末端），再零速、请求一次**当前位姿**重算，复核到实际推进才算恢复；超预算锁存 `FAILED_STOP`（只停车、不写任务状态）。恢复动作只在现有命令源（`agc_rl` 首版）内，安全层仍只裁剪，首版不倒车，基线只共享判据。

## Status

accepted（2026-11-18）

## 背景

路径质量门、授权门与安全层都能让车零速，但它们只表达"这一拍不该走"，不表达"已经该走却一直没走"。缺少进展判据时，链路会静默停在原地，直到任务超时；反过来，若把安全层停车或策略主动停驶当成卡死，又会让正常场景被误判并反复触发动作。

`agc_rl` 的路径消费者每拍重新取前视参考，但没有任何"车体实际推进了多少"的概念；`ground_safety_filter` 有速度、扫掠和档位诊断，却不具备也不应具备"恢复"语义（[ADR-0045](0045-ground-safety-layer-self-owned.md#top) 规定它只裁剪）。基线 `ground_baseline` 走 Navfn + LQR，另一条实验臂需要**同一套判据**才能让两臂的卡死统计可比。

同时，现行规划器的重规划触发只有目标位移、地图签名、路径年龄与周期；"同一阻塞点上反复失败但路径仍在周期刷新"这类情形无法被主动重算。

## 决策

### (a) 卡死的定义与分类

- **时间基准**：进展窗口、等待、预算与冷却全部用**仿真时间**（`use_sim_time` 下的 ROS 时钟）。暂停时该时间不前进，动作阶段不会在暂停期间推进。收流寿命仍用单调钟（既有 `input_timeout.*`，[ADR-0004](0004-ground-control-stack-and-shared-control-lib.md#top) 同口径）。
- **进展窗口**：`window_s = 4.0`。进展判据二选一：
  1. 窗口内**净平移** ≥ `progress_translation_m = 0.10`（⇒ 可测最低推进约 0.025 m/s，静止 odom 噪声 ±1 cm 攒不成进展）；
  2. 窗口内**累计转角** ≥ `progress_rotation_rad = 0.15`，且 `|净转角| ≥ 0.5·累计转角` 与 `≥ 0.5·门槛`（方向一致才算推进；原地来回摆动不算）。
- **命令门限**：`|v| ≥ cmd_v_eps = 0.05` 或 `|ω| ≥ cmd_w_eps = 0.10` 才算"命令要求运动"；低于门限视为策略/基线自己要求零速，**不计卡死**。
- **分类**（诊断字段，稳定字符串）：

| 分类 | 判据 | 动作 |
|---|---|---|
| `input_invalid` | 未授权 / 复位或终态 / odom、goal、scan、地图、时钟任一不可信（由节点判定） | 零速，清恢复动作（锁存只在授权丢失或 episode 切换时清除） |
| `at_goal` | 距真实目标 ≤ `goal_reach_m`（0.3 m，与 `path.goal_tol_m` 同量级，避免比原行为更早停车） | 正常停车，不计卡死 |
| `path_end` | 已到路径末端但未到真实目标 | 等待新路/目标变化；每隔 `path_end_replan_s` 请求一次重算（每版本 ≤ `max_attempts`），**不锁存、不算任务完成** |
| `safety_stop` | 安全层本拍非驱动档（`PASS/SLOW` 之外）且命令要求运动 | 零速；只允许**非运动**重算请求，不做对准 |
| `tracking_mismatch` | 窗口内换向 ≥ 4 次、跨度 ≥ 半个窗口、净平移不足 | 先修参考/重算，不套用执行链故障策略 |
| `no_progress` | 命令要求运动、窗口期满、以上都不成立 | 进入恢复动作 |

- **跨路径版本不重置窗口**：进展按里程计累积，与路径版本无关；不断换路径不会清掉真实位移窗口。路径版本只在"请求重算后是否来了新路"的判定里使用。
- **量测采样**：只用新鲜里程计样本；`odom_valid=false`、负年龄或超时按输入不可信处理。

### (b) 状态机、动作与预算

状态：`NORMAL → SUSPECTED → RECOVER_REPLAN → VERIFY → COOLDOWN`；任意不可恢复点 → `FAILED_STOP`。`RECOVER_ALIGN` 只在显式开启且满足前置时出现。

1. **优先级**（每拍依次判定，恢复逻辑不得掩盖更高优先级事实）：输入失效 → 授权/复位/终态 → 已到真实目标 → 安全层 STOP / 预算耗尽 → 恢复锁定 → 才进入 SUSPECTED/RECOVERY。
2. **第一动作**：零速 + 一次**从当前真实位姿**重算请求（不锚定，避免复用失效前缀）。请求去抖：每事件每 `max_attempts = 2` 次、每次等待 `replan_wait_s = 2.0`；等待期内出现**新路径版本**才进入复核，不是"收到路径就算恢复"。
3. **复核（VERIFY）**：在新路径/对准结束后 `verify_s = 2.0` 内必须看到**净平移**（不是转角、不是规划成功）才算恢复；成功进入 `COOLDOWN = 1.0 s` 后回 `NORMAL`。
4. **受限原地对准（`align_enabled`，首版默认关闭）**：仅在安全层当拍为驱动档、航向误差 ≥ `align_deadband_rad` 时考虑；先等体速衰减到 `decay_speed_mps` 以下，再以 `align_yaw_rate_max` 转向，总角受 `align_max_rad`、时间受 `align_timeout_s` 界住；安全层拒绝（任一非驱动档）立即结束本次尝试并锁存。无地图真源的命令源**不得**以扫描空白替代已知自由来放行对准。
5. **预算与锁存**：每事件总预算 `total_budget_s = 20.0`（仿真秒），超限或尝试耗尽即锁存 `FAILED_STOP`：持续零速、上报根因，**不写任务状态、不改任务超时、不重试**。锁存由授权丢失、episode 切换（进入 `GROUND_APPROACH`）或真实到点清除。
6. **动作归属**：动作与正常跟踪互斥，全部仍经 `cmd_vel_raw → 安全层 → 唯一执行口`；本状态机不发布任何速度话题，也不改变 obs/action 维度。首版**不启用倒车**。

### (c) 接口边界与诊断

- **唯一发布者**：两实验臂由 `ground_bringup` 的 `command_source` 单一选择，同一时刻只有一路发布 `cmd_vel_raw`；恢复状态机是**该命令源的内部状态**，不是第二个命令者。
- **非命令型诊断** `/agc/ground/recovery_status`：`std_msgs/String` JSON，transient_local + depth 1，发布者 = 当前命令源。字段：`enabled`、`arm`（`rl` / `baseline`）、`recovery_capable`、`state`、`classification`、`attempts`、`max_attempts`、`replan_requests`、`stalled_s`、`progress_m`、`progress_rad`、`event_elapsed_s`、`budget_left_s`、`latched`、`safety_state`、`events_total/recovered/failed`、`sim_s`。它**不承载**任何命令语义，RViz/录制只读它。
- **非命令型请求** `/agc/ground/replan_request`：`std_msgs/String` JSON，volatile + depth 1，发布者 = 当前命令源，内容仅作诊断（`reason/state/classification/attempts/state_s`）。规划器消费一次 = 一次重规划触发（`replan_reason = "recovery_requested"`），**不锚定**；它不携带速度/方向，也不改变路径契约（[ADR-0013](0013-ground-planning-path-contract.md#top)）。请求在规划器 0.2 s 限流之后、普通判据之前生效，不抢占安全判定；跨 episode 作废。
- **执行模式**：如果 `ground_safety_filter` 的判定阻挡恢复动作，按 STOP 处理且本次尝试结束。命令源使用新鲜的 `safety_status` 归因。在 [观察模式](0045-ground-safety-layer-self-owned.md#observe-mode)，命令源由同一个启动开关得知判定仅供记录，恢复依据自己的进展信号、输入有效性与预算运行。
- **规划器可观测性**：`planner_status` 增加 `failed_attempts`（累计失败尝试，按 episode 清零）与 `replan_requests` / `last_replan_request`，保留既有 `consecutive_failures` / `failure` / `detail`。等待类失败（`start_evidence_missing`，见 [ADR-0057](0057-ground-replan-budget-and-lifetime.md#top) (a)）**不**计入 `consecutive_failures`：它是输入缺口而非规划失败，不该抬高恢复判据；`failed_attempts` 照计。状态另带 `retryable_failure` 与 `map_growth_free_delta`，使「为什么这么久没出路径」在回放里可归因。

### (d) 参数、灰度与两臂同源

- 数值全部在 `agc_rl` 节点本地段（`rl.yaml` 的 `recovery.*`）与 `baseline.yaml` 的 `recovery.*`；节点声明与 YAML 键一一对应。
- 灰度：`recovery.enabled: true`（只检测与一次非运动重算）+ `recovery.align_enabled: false`（对准待仿真对照后再开）。关闭时保留 `state: DISABLED` 诊断，行为与改造前一致。
- **基线只共享判据**：`baseline.yaml` 的 `recovery.*` 与 `rl.yaml` **逐项同值**，由 `scripts/checks/self/test_recovery_criteria_parity.py` 强制；基线发布同名字段诊断（`recovery_capable: false`），**不生成任何恢复动作**（不请求重算、不对准、不倒车）。两臂统计口径因此一致，动作收益只在 RL 臂出现。

## 不做什么 / 被否方案

- **倒车 / 后退弧线** —— 否因：后方知识、差速可达性与安全层裁剪未独立证明；首版边界为"不倒车"。
- **安全层内生成恢复动作** —— 否因：违反 [ADR-0045](0045-ground-safety-layer-self-owned.md#top) 只裁剪的边界；恢复是命令源决策。
- **新增第二速度发布者 / 第二条 raw** —— 否因：违反唯一命令者；恢复必须是命令源内部状态。
- **恢复写任务状态或改超时** —— 否因：任务终态只能由任务层按 [ADR-0014](0014-task-fsm-and-scenario-transaction.md#top) 结算；地面节点只上报事实。
- **以诊断字段承载重算命令** —— 否因：诊断会被录制/回放消费，隐藏命令语义会让"读诊断"变成"改行为"。
- **以扫描空白当作已知自由放行对准** —— 否因：扫描不是地图真源，无法证明 footprint 扫掠。
- **基线首版开放动作** —— 否因：两臂统计先对齐判据，再决定是否扩展动作能力。
- **靠随机换向 / 重置地图 / 写位姿解卡** —— 否因：不可归因、不可复现，且破坏安全层的地图前提。

## Consequences

- **正面**：卡死可检测、可归因、有界停车；重算请求让"同一阻塞点"能被主动打破而不依赖周期；诊断字段与规划器失败计数可直接进回放/录屏证据。
- **代价 / 限制**：恢复最多改变一次规划起点（当前位姿），因此不解决"目标本身不可达"；对准默认关闭时，第二次动作只能靠重算与等待；`FAILED_STOP` 会让车在本 episode 余下时间保持零速，直到任务层终态。
- **验证**：`src/agc_rl/test/test_recovery.py`（21 项：窗口/噪声/低速/暂停/换向/安全归因/预算/锁存/确定性）、`src/agc_ground/test/test_progress_monitor.cpp`（11 项同口径 C++）、`scripts/checks/self/test_recovery_criteria_parity.py`（两臂同源）；运行图证据读 `/agc/ground/recovery_status` 与 `planner_status` 的 `replan_requests`。误报率须在"正常慢速、短暂停顿、地图/odom 暂时失效"三类场景上单独报告。

## 代码位置

- `src/agc_rl/agc_rl/recovery.py`：卡死判据与恢复状态机（纯逻辑，时间由调用方注入）。
- `src/agc_rl/agc_rl/inference_node.py`：`_fsm_step` / `_apply_recovery` / `_request_replan` / `_publish_recovery_status` 与 `_tick` 的优先级接线。
- `src/agc_rl/config/rl.yaml`：`recovery.*`、`safety_status_topic`、`replan_request_topic`、`recovery_status_topic`、`input_timeout.safety_s`。
- `src/agc_ground/include/agc_ground/progress_monitor.hpp`、`src/agc_ground/src/ground_baseline.cpp`、`src/agc_ground/config/baseline.yaml`：两臂同源判据 + 基线只诊断。
- `src/agc_ground/src/hybrid_astar_se2_planner.cpp`：`replan_request` 订阅、`needReplan` 的恢复分支、status 计数；`src/agc_ground/config/ground.yaml`：`replan_request_topic`。

## 参考

- 路径契约与失效停车：[ADR-0013](0013-ground-planning-path-contract.md#top)；安全层自持裁剪：[ADR-0045](0045-ground-safety-layer-self-owned.md#top)；任务终态与预算：[ADR-0014](0014-task-fsm-and-scenario-transaction.md#top)、[ADR-0016](0016-episode-window-and-sample-validity.md#time-budgets)；规划器触发与失败分类：[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)；受控短距倒车扩展：[ADR-0065](0065-ground-local-controller-and-safety-decoupling.md#top)。
