<a id="top"></a>
# 地面控制栈：策略执行、自研安全层与共享控制库

> **结论**：地面唯一执行口前由自研安全层兜底；策略层只写 `cmd_vel_raw`；跨域跟踪能力只在 `agc_control` 实现一次；动作左右符号与净空量纲由本篇定死。

## Status

accepted（2026-11-18）

## 背景

地面域同时要满足两件事：策略（研究期 RL 臂或规则门控）要有端到端控制信号，工程上又必须有唯一执行口与可信的安全收敛层。空中与地面都需要轨迹跟踪能力——空中跟踪目标、地面需要基线控制器；各域各自实现会重复造轮子并引入行为不一致。另有两处口径必须先定死：动作映射的转向符号与净空量纲（无量纲净空与米制参数混算会让改变量程无理由改变动作强度）。

## 决策

### (a) 链路与所有权

- 链路顺序固定为 **策略 → `cmd_vel_raw` → 自研安全层（[ADR-0045](0045-ground-safety-layer-self-owned.md#top)，20 Hz 判定节点）→ 唯一执行口 `/agc/ground/cmd_vel`**。
- **策略层不是既成的 RL 主控**：`agc_rl` 是研究臂载体（当前 `DeterministicPolicy` 规则门控、零训练权重）；主链与研究期多臂的分层见 [ADR-0022](0022-research-propositions-and-decision-rule.md#top)，地面规划主链见 [ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)。
- **Nav2 不参与运行**：planner / controller 只在离线对照基线中使用，不作在线主控（[ADR-0003](0003-open-source-reference-absorption.md#top)）。
- 路径进入 ROS（`/agc/ground/path`）**不等于**路径进入策略观测；路径输入缝的判据见 [ADR-0013](0013-ground-planning-path-contract.md#top)。

### (b) 共享控制库 `agc_control`：一份实现、pluginlib 两类插件

- **归属**：`agc_control`（`ament_cmake`），不塞入现有包；同步更新包边界约定。
- **两类插件**：① 轨迹生成器（`linear` / `circular` / `helical` / `hover` / `step`）；② 控制器（**LQR**）。
- **接口与执行器解耦**：入参 = 当前 `state(pos, vel)` + 参考 `ref(pos, vel, acc)`，出参 = **加速度指令** `acc_cmd`（世界系 ENU/FLU）。消费者自行转执行量——air 转 PX4 位置 / 速度 setpoint，ground 转 `cmd_vel`；控制频率由消费者 pump。
- LQR 在地面**仅作基线**；唯一执行口语义不变（地面须经安全层后由唯一执行口下发）。

### (c) 动作方向约定：`left` = 正 `angular.z`

对齐 ROS 2 / REP-103（车体系 + 左 = 逆时针 = 正 `angular.z`）：`left` / `left_fast` → **正 `angular.z`**，`right` / `right_fast` → **负 `angular.z`**。航向项与横向项**同号**：

```
w = k_heading*heading_err + k_lateral*lateral # 正 lateral = 左 = 正 angular.z
```

### (d) 净空量纲一致：米，且与量程解耦

净空改为**米**并引入参考值 `clearance_ref_m`（config，米）：

```
ratio = clamp((clearance_ref_m - forward_clearance_m) / clearance_ref_m, 0, 1)
magnitude = min_offset + ratio*(max_offset - min_offset)
```

`action_to_twist` 签名为 `(action, heading_err, forward_clearance_m, params)`，**不再**接触任何量程参数；参数经 config 单一注入。

### (e) 逃逸标定：`max_offset` 由实测能力反解

口径：反应窗口 `T = 2.0 s`；理论界（常 yaw 率圆弧）`lateral(T) ≈ (v/ω)*(1 - cos(ω*T))`，**不得**用理想弧推定实车能力。

- **实测（GUI）**：4 轮滑移差速车（`v_max = 1.5`、`ω_max = 2.0`），车前净空置 0 使偏置满偏。现行 `max_offset = 0.65 m`（[ADR-0045](0045-ground-safety-layer-self-owned.md#top)(j)）；`min_offset = 0.3 m`；`clearance_ref_m = 1.0`（米）。
- **物理解释**：实测横向约为理想圆弧界的 0.49–0.72×——4 轮滑移底盘转弯时侧滑削刮，实际横向小于理想滚动圆弧，故**不得**用理想弧模型推定。
- **方向闭环**：所有采样中 `left` / `left_fast` → 世界 yaw 增且横向 y 为正，`right` / `right_fast` 反向。

## 不做什么（边界）

- **不**让 Nav2 planner / controller 回到在线主控位置；**不**在空中域引入 Nav2 运行时进程。
- **不**把 costmap 放进策略的 obs；路径进 ROS 不宣称任何训练能力。
- **不**提高 `k_lateral` 去「榨取」更大横向（侧滑削刮下增益有限、易致失稳）。
- **不**由下游纠正动作符号（学习接口一旦冻结会学会补偿错误标签，必须在接口层修）。
- **不**为「未来第三方调用」预建框架；**不**做厚 `HardwareHooks` 抽象层。
- **不**改契约硬约束与冻结消息 / 服务 ABI；策略节点仍不写 `/agc/ground/cmd_vel`。

**被否方案**：

- **策略只出高层目标、Nav2 planner/controller 主控** —— 被否：控制信号降级，且 Nav2 已全部剔除。
- **独立节点 + service/action 调用控制层** —— 被否：引入通信时延，不适合高频控制内环。
- **各域各自实现跟踪 / LQR** —— 被否：重复实现、行为漂移，违背「只实现一次」。
- **保留 `max_offset = 1.2`（或按理想弧 / 名称推定）** —— 被否：实测多数不可达。
- **把净空参考继续取无量纲值 / 动作符号交由下游纠正** —— 被否：前者量纲混用、强度随量程漂移；后者污染学习接口。

## Consequences

- **正面**：地面控制只有一个执行口且安全层位置固定；跟踪能力只实现一次、两域共用；动作左右方向与逃逸量都有实测依据。
- **代价 / 限制**：需维护 `策略 → cmd_vel_raw → 安全层 → 唯一执行口` 链路与 `agc_control` 包；`max_offset = 0.65` 是**该底盘在该摩擦面**下的标定值，换底盘 / 摩擦须重标；实测横向约为理想圆弧的 0.49–0.72×，按理想模型的规划会偏乐观。
- **表述纪律**：动作左右方向与净空参考一律引用本篇；`max_offset` 一律引用**现行标定值**（[ADR-0045](0045-ground-safety-layer-self-owned.md#top)(j)），不得以名称 / 理想横移推定。

## 代码位置

- 策略与动作映射：`src/agc_rl/agc_rl/policy.py`（`Policy` 按名注册表与加载器）、`src/agc_rl/agc_rl/interface.py`（`action_to_twist`）、`src/agc_rl/agc_rl/inference_node.py`、`src/agc_rl/agc_rl/path_consumer.py`
- 配置：`src/agc_rl/config/rl.yaml`（`policy_algorithm` / `policy_file` / `max_offset` / `min_offset` / `clearance_ref_m`）、`src/agc_task/config/air_algorithms.yaml`（`air_controller` 启动参数登记）
- 共享控制库：`src/agc_control/`（LQR + 轨迹生成器插件）
- 安全层与唯一执行口：`src/agc_ground/config/ground.yaml`、`/agc/ground/cmd_vel` 中继
- 单测：`src/agc_rl/test/test_interface.py`、`src/agc_rl/test/test_policy.py`。方向符号由接口单测守护；旧活体探针依赖已退役的 Nav2 碰撞监视器，且绕过受门控复位，不再提供运行入口。

## 参考

- 开源参照项目吸收：[ADR-0003](0003-open-source-reference-absorption.md#top)
- 地面规划：[ADR-0013](0013-ground-planning-path-contract.md#top)、[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)
- 安全层：[ADR-0045](0045-ground-safety-layer-self-owned.md#top)、[ADR-0010](0010-safety-thresholds-and-failsafe.md#top)
- 包边界（`agc_control` 归属）：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#top)