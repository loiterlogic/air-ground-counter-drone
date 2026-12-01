<a id="top"></a>
# 启动就绪门：以可观测判据替代固定秒数

> **结论**：启动依赖只允许由可观测事实承载，固定秒数只作上界或可选下限；实体创建是事务、PX4 由事件链启动、复位失败有界重试。生命周期可重建、bond 失联双向可判；空中控制权按复位 epoch 收回，只在当轮悬停后释放。

## Status

accepted（2026-11-10）

## 背景

症状是「地图加载一会儿后车和目标才出现，之后又过一段时间我方无人机才出现」。根因不是「某个秒数不合理」，而是**启动编排整体用固定秒数代替就绪判据**：

| 位置 | 旧行为 | 后果 |
|---|---|---|
| `world_bringup.launch.py` | `TimerAction(15.0)` 创建车/目标 | 世界 2 s 就绪则白等 13 s；20 s 才就绪则 spawn **失败且无人重试** |
| `main.launch.py` | 己方 PX4 固定 25 s | 与"世界/实体/Agent 是否就绪"无关 |
| `main.launch.py` | 目标机 PX4 固定 35 s | 与"目标模型是否存在、能否 attach"无关 |
| `air_bringup.launch.py` | 另一套 12 s | 同一 PX4、同一世界，**两个入口两套语义** |
| `scenario_reset.cpp` | 第 4 s 一次性初始复位 | 实体 15 s 才创建 → 复位必然失败 → 定时器已 cancel → **永不重试**，任务层对着"从未复位过"的场景启动 |

`launch` 的动作**注册顺序不等于就绪顺序**：`LaunchDescription` 里 `IncludeLaunchDescription(world)`
写在 `ExecuteProcess(agent)` 之前，表达的只是"先注册这两个动作"，不是"世界就绪后才起 agent"。
就绪若靠三串秒数、预热脚本退出与各节点自行等待，就无法回答「凭什么算就绪」。

更根本的是：**这些秒数在语义上互相污染**。`own_px4_delay_s=25` 同时承担了三件事——等 gz 世界起来、等 uXRCE 发现图稳定、与目标机错峰；改小任一项都会破坏另外两项，于是没人敢动，而机器一换（更慢 / 更快 / 更多 DDS 段）行为就变。

## 决策

<a id="principle"></a>
### (a) 原则：启动依赖只允许由**可观测事实**承载

每个启动阶段必须能回答"它凭什么算就绪"，且答案是**可以查询的事实**，不是"过了 N 秒"。
允许的事实只有五类：

1. **gz 服务被发现**（`create` / `set_pose` 等已在网络上注册）；
2. **gz 实体存在**（`/world/<w>/scene/info` 里出现该模型名）；
3. **世界时钟推进**（`/world/<w>/clock` 连续帧 sim 时间严格增大——排除"暂停的世界"）；
4. **ROS 话题新鲜**（该话题在墙钟窗口内收到过消息）；
5. **ROS 发现图稳定**（节点集合 ≥ N 且连续若干秒不再变化）；
6. **lifecycle / 复位事务的结论**（`get_state` 可发现、复位读回成功）。

固定秒数此后**只允许**作为两种角色，且都不得承载正确性：

* **上界（timeout）**——"愿意等多久"，超时即**显式失败**；
* **可选下限（floor）**——人工加保险，默认 0。

<a id="spawn"></a>
### (b) 实体创建改为**事务式**（`scene_spawn_gate`）

```
create 服务被发现
  → 世界时钟推进（≥2 帧且严格增大）
  → scene/info 返回初始场景
  → 创建 agc_car        → 确认 Gazebo 中存在
  → 创建 target_uav   → 确认 Gazebo 中存在
  → 发布 /agc/sim/entities_ready = true（latched）
  → 退出码 0
```

初始场景与 create 服务发现、时钟共用世界就绪预算。创建前拒绝初始场景中已存在的同名模型及本门的重复创建请求；若 create 未应答，先在限时内用 `scene/info` 或本次请求后 Gazebo 发布的同名实体新鲜动态位姿确认，已创建则不重发。后续 PX4 的实体就绪门也接受同一世界内的这两种存在证据。明确拒绝、重试耗尽或最终存在性校验失败均发布 `false` 并非零退出。GUI 与 headless 共用此判据。
两种模式均由 `world_bringup.launch.py` 将派生 SDF 直接交给 `gz sim -s`。GUI 模式在创建门成功退出后另起 `gz sim -g` 接入同一世界，保留 SDF 中的 GUI 配置。Gazebo 联合启动需要 GUI 经 `/gazebo/starting_world` 交接世界路径，在交接丢失时服务端会一直等待。直接加载取消了这个启动依赖。[Gazebo Harmonic 服务端源码](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/gz.cc)

创建门失败会记录退出原因并关闭运行栈。Gazebo 服务端或 GUI 进程退出也结束 launch。评估 runner 在等待就绪时监测 launch 退出，记录为起始基础设施失败，跳过任务启动服务调用及 episode 等待。独立启动时间线记录两段观测，不替代这些判据。世界加载与本地 PX4 参数注入可并行，PX4 仍在参数注入成功后才启动；`px4_graph_stable_hold_s` 和 `air_odom_window_s` 可做显式对照，不以未验证的较短窗口替换生产默认。

`allow_renaming=False` 是**语义要求**而非偏好：允许改名时"创建成功"与"我们看到的那个实体"
会分叉，事务就不再可判定。

直接走 gz-transport，以便区分明确拒绝和未应答，并独立确认实体存在；`ros_gz_sim create` 的进程退出码不能代替存在证据。

<a id="px4"></a>
### (c) PX4 启动由事件链承载，两个 uXRCE 参与者**永不并发**

```
/agc/sim/entities_ready（实体已确认存在）
  → 启动己方 PX4
  → 等 /agc/air/odom 新鲜（= 己方参与者已建立、EKF 在发数据）
  → 启动目标机 PX4（attach 已存在的 target_uav）
```

[ADR-0027](0027-uxrce-startup-reproducibility.md#top) 用错峰规避的**真实约束**不变（两个参与者并发创建会让 agent 侧创建落入长尾，PX4 侧 1 s 硬预算超时），只是表达方式从「错开 10 秒」变成「等前者真的开始发数据」。这条因果链保证的是**先后**，而不是「大概错开了」。

<a id="graph-stable"></a>
#### (c-1) 第二类必要判据：发现图必须已平息

**实体就绪 ≠ 可以起 PX4。** 整链启动时十几个节点 + 两个 uXRCE Agent 同时上线，DDS 发现图在头几十秒持续变动；此时创建 participant 会撞上发现风暴，agent 侧 `establish_session` 落入长尾，PX4 侧 1 s 硬预算超时 → `create entities failed: participant: 255`。旧代码的 25 s 恰好躲开了这个窗口——**它保护的不是「gz 是否起来」，而是「发现图是否已平息」**。

因此第 5 类判据是 `graph-stable:<hold_s>:<min_nodes>`：节点数 ≥ `min_nodes` 且连续 `hold_s` 秒**不再变化**才算就绪。它取代的是「25 秒」这个**数字**，不是它所保护的**事实**——事实现在可观测了。

<a id="deadlock"></a>
#### (c-2) 就绪门不得等它自己所门控的链

门控链若形成循环，代价是每次启动白等一整个上界然后必然失败。典型错法是：

```
air_lifecycle_gate  等 /agc/air/odom 新鲜
  ↳ 但 /agc/air/odom 由 px4_adapter 在 on_activate 之后才发布
    ↳ 而 activate 由 lifecycle_manager 执行
      ↳ 而 manager 排在该门之后启动   ⇒ 循环
```

**规则**：门的判据必须来自**该门上游**，不能是本门所门控的那条链的产出。空中链路门统一改用 `/fmu/out/vehicle_odometry`——那是 PX4 经 uXRCE **直发**的话题，不经过任何 lifecycle 节点，是「own 参与者已建立且 EKF 在发数据」的**最短可达**证据。门不等待 lifecycle 激活后的输出；`get_state` 发现仍由 manager 负责，PX4 路径另外要求控制组件装载应答成功才启动 manager。

<a id="qos"></a>
#### (c-3) 探针 QoS 必须取最弱

话题存在、`Publisher count: 1`，探针仍可能**静默收不到**：

| 发布者 | 订阅者（默认） | 结果 |
|---|---|---|
| BEST_EFFORT + TRANSIENT_LOCAL（PX4 uXRCE） | RELIABLE + VOLATILE | **静默收不到** |

ROS 2 的兼容规则是「订阅者不得比发布者**更强**」。`create_subscription` 照样成功、不报错、不告警。探针只需回答「有没有消息」，故取**最弱**组合 BEST_EFFORT + VOLATILE，同时兼容 PX4 与普通节点两类发布者。

`own_px4_delay_s` / `target_px4_delay_s` 保留为**可选下限**（默认 **0**），仅供极端负载下人工加保险。

<a id="reset"></a>
### (d) 初始复位绑定实体就绪，失败**有界重试**并显式上报

`scenario_reset` 的启动定时器从"4 s 一次性"改为**周期重试直到成功或超限**：

* 每拍仍走**同一门控**（`doReset` 内的 gt 新鲜 / set_pose / 读回校验，不 bypass）；
* 成功 → 发布 `/agc/scenario/ready=true`（latched），取消定时器；
* 超过 `startup_reset_max_attempts` 或 `startup_reset_timeout_s` → 发布 `false` + `RCLCPP_ERROR`
  （"场景未就绪，任务层不得假装正常启动"）；
* 重试窗口内的失败是**正常**状态（实体 / GT 尚未就绪），按 3 s 节流打印，不刷屏。

启动门使用上述独立上限，[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hc-7) 的重试上限约束 episode 复位。`scenario_reset` 在 `/agc/scenario/startup_reset_attempts` 发布累计尝试次数，`run_logger` 将其与就绪门结果写入 `startup_reset`。其中 `retries` 为首次之后的尝试次数，`failed` 在门完成后才有值。摘要顶层 `reset_retries`、`reset_failed`、`reset_failure_rate` 记录 episode 复位，未收到对应证据时为 `null`。

`task_manager` 的 `/agc/task/start` 事务**先等** `/agc/scenario/ready`：
未就绪（无状态 / false）一律如实拒绝，理由 `scenario_not_ready`。
空话题名 = 不等待，仅用于把 `task_manager` 单独起起来的台架与单测。

<a id="lifecycle"></a>
### (e) prewarm 降级为**可选性能优化**

`air_lifecycle_prewarm` 只证明"lifecycle 服务能被调用到"，**不证明** PX4 就绪 / 模型存在 /
odom 新鲜 / 能进 ACTIVE。旧链路把它当成 `lifecycle_manager` 的**唯一启动条件**（单事件依赖），
于是"prewarm 退出"被误当作"空中链路就绪"。

PX4 路径的 manager 只在四个空中组件均装载成功、且己方原始 `/fmu/out/vehicle_odometry` 通过新鲜度门后启动。组件装载顺序发送；每次服务发现和应答均有墙钟上限，缺回包时执行状态未知，记录节点与服务名并结束 launch，不重发 `load_node`。这不是重试 PX4 启动，也不改变 lifecycle 交接。
prewarm 仍先跑（暖连接），但**不再**是正确性前提——它失败、超时、甚至不跑，都不影响启动判定。

<a id="entry"></a>
### (f) 两个入口共用同一套就绪语义

`air_bringup.launch.py` 的 12 s `TimerAction` 删除，改用与 `main.launch.py` **同一个**
`startup_gate` 与同一条 `entities_ready` 判据。就绪门脚本装在 **`agc_sim`**（两个入口都已依赖它），
**不**装在 `agc_task`：`agc_air` 依赖 `agc_task` 会形成 `agc_task → agc_air → agc_task` 的环，
违反 [ADR-0020](0020-package-boundaries-and-runtime-topology.md#top) 的包边界。

<a id="time"></a>
### (g) 时间语义：启动用墙钟，任务用仿真时间

* **启动阶段**（进程 / 服务 / 实体 / 话题是否就绪）：一律**墙钟**。启动期 `/clock` 可能尚未出现，
  用仿真时间会让判据在时钟起步前恒假（死等）。
* **仿真任务阶段**（状态新鲜度 / 任务预算）：一律**仿真时间**（`use_sim_time=true`）。
* 同一定时器**不得**同时承担这两类职责。`scenario_reset` 的重试节流用 `RCLCPP_INFO_THROTTLE`
  配节点时钟（仿真时间），而重试的**墙钟上界**用 `steady_clock` —— 两者分工明确。

<a id="map-valid"></a>
### (g-1) 感知知识时效也是就绪判据（`/agc/map/valid`）

地面在场时，跑批器与 `run_demo` 的就绪门在既有五项（start 服务 / 车与目标真值新鲜 /
命令回环新鲜 / `odom_valid` / 整链另加 `/agc/air/odom`）之外，**必须**再等
`/agc/map/valid == true`。

- **它等的是事实，不是秒数**：`/agc/map/valid` 由 `map_adapter` 在
  `publishValid(geometry_ok_ && knowledge_current())` 逐拍判定，首帧有效地图到达前恒为 false。
  订阅端必须同为 `TRANSIENT_LOCAL`（发布端是 latched），否则收不到首帧。
- **不等它的后果是可测的**：首帧之前启动，安全层会逐拍落 `MAP_INVALID`、规划器逐拍以
  `map_valid_false` 拒绝规划。实测一轮 10.248 s / 222 拍全部落在这段窗口内
  （`input_freshness_v1.map_valid.flips = 1`、`last_flip_s = 10.248`——只翻了**一次**），
  即它是**启动时序**而不是运行期失效，不该以任务失效的形态进入任务窗口。
- **不改变的**：`map_valid=false` 时安全层照旧零速（ADR-0045 五项必需输入任一缺失即零速），
  本门只是把"感知还没就绪"从任务拍里挪回启动阶段；仿真时间语义不受影响（仍按 (g) 用墙钟判启动）。
- **记账**：跑批器把六项就绪结果逐项落 `ready_checks`，避免"地图迟迟不有效"只能从日志反推。

<a id="visible"></a>
### (h) 启动状态可观测

新增两个 latched 状态话题，让"哪一段还没就绪"可被外部（`run_demo` / 排障）直接读到，
而不是从日志里反推：

| 话题 | 发布者 | 含义 |
|---|---|---|
| `/agc/sim/entities_ready` | `scene_spawn_gate` | 车与目标已创建**并确认存在** |
| `/agc/scenario/ready` | `scenario_reset` | 初始复位事务成功（含 GT 读回） |

两者都**成功与失败都发布**（只发 true 会让下游永远等不到结论）。

<a id="lifecycle-rebuild"></a>
### (i) 生命周期可重建：幂等、bond 失联与失败语义

- **可重建拓扑**：基类提供 `declare_param_idempotent<T>(name, default)`（`has_parameter` 先判，已声明则直接读取）；被管空中节点 `px4_adapter` / `takeoff_controller` / `trajectory_tracker` / `standoff_follower` 与 `OffboardInterface` 一律改用。`cleanup` 释放全部资源（订阅 / 发布器 / 定时器 / 服务 reset），`configure→activate→deactivate→cleanup→configure` 可重复，第二轮不抛重复参数异常。rclcpp **静态类型参数不可 `undeclare`**，幂等只由 `has_parameter` 守卫，不靠注销。
- **完整清理**：基类 `on_shutdown_impl` / `on_error_impl` 默认复用 cleanup 语义，`final` 转发 `on_shutdown` / `on_error`：停看门狗 → 运行清理 → `destroyBond`；`on_error` 返回 SUCCESS → 状态回 **UNCONFIGURED**（保留可恢复性）。`deactivate / cleanup / shutdown / error` 时停止产出控制数据，**不**残留有效 setpoint。
- **bond 拓扑（故意偏离 `nav2_util` 一处）**：`bond::Bond("bond", get_name, shared_from_this)` + `setHeartbeatPeriod(bond_heartbeat_period)` + `setHeartbeatTimeout(4.0)`；节点侧**不**置 `bond_disable_heartbeat_timeout`（保留节点侧心跳超时，使节点能检出 manager 失联），launch `bond_timeout` 由 `0.0` 改为 **5.0**；manager 5 s / 节点心跳 0.1 s 不动。manager 检出节点死亡 → 硬复位；节点检出 manager 死亡 → 失效停机回 UNCONFIGURED。
- **失效判据**：`on_activate` 建 **250 ms** 看门狗轮询 `bond_->isBroken`；**仅当 bond 曾建立**（`on_formed` 置位）后断开才触发 `on_bond_broken`（默认真实 `deactivate→cleanup`、停发 setpoint）；从未建立（无 manager 的 standalone / 既有台架）**不**误停。bond 改在 `on_activate` 建立（与 manager 的 activate 侧 bond 同拍），`on_configure` 不再建。
- **启动 prewarm**：`air_lifecycle_prewarm.py` 对四个被管节点各调一次 `/<node>/get_state`（3 次重试，容忍首次发现超时），**只预热、不改状态**；失败打印 `[prewarm] ... unavailable/timed out`。它只是可选性能优化，正确性由 (e) 的真实信号承载。
- **控制权交接**：`takeoff_controller` 保持唯一 PX4 命令写者。物理复位推进 epoch 时，跟踪许可失效；正在跟踪时收回到悬停，不重设地面高度或触发再起飞。起始事务先等复位世代推进；高度越过门限不能代替真正悬停。只有 `takeoff_controller` 已接管、收到 `/agc/air/hover_ready_epoch` 上与当轮复位 epoch 完全一致的锁存状态（`std_msgs/Int32`，`-1` 表示未就绪；周期重发，按 ROS 仿真时间的接收年龄判新），并且新鲜空中 odom 证明相对起飞前基准的爬升量达标，才请求 `release_control`。释放不按 launch 锁存；下一轮重新过门，不复用旧许可与指令。悬停门超时仍拒绝 start，归为 `INFRA_FAILURE`。这只解除空中交接的单次限制，不等于全链多回合验收。
- **PX4 状态门**：`AirVehicleStatus` v2 由后端归一化发布，接收与源时间均须新鲜。`failsafe` 优先；未知或矛盾状态、版本不匹配与断流一律撤销放行，不改订原始 PX4 话题。预检与 EKF 有效才允许请求 arm，实际 armed 后才请求 Offboard；爬升、悬停和跟踪还须实际处于 armed / Offboard。起飞预流不授予控制权，且状态失效后同样停止发送。
- **姿态字段序**：`VehicleOdometry.q` 为 `float32[4]` Hamilton `[w,x,y,z]`（`q[0]=w`）；实测按此解析 ENU 偏航 **32.7°**（PX4 `vehicle_attitude` 31.9°、被令偏航 32.7°、目标方位约 33°），按 `[x,y,z,w]` 得 **89.5°**（错约 58°）。`px4AttitudeToEnu` 按 `w=q[0]` 解析（它是 `/agc/air/odom` 姿态的唯一归一化入口，依赖该姿态 / 机体速度的结论须复核）；单测 identity 字面 `{0,0,0,1}` 改 `{1,0,0,0}`，回归用例 `AttitudeFieldOrderIsPx4HamiltonWxyz`（58.1° NED → 31.9° ENU，容差 1e-3°）拦字段序回退。修后因果链：相位复位 → 悬停 → `release_control` → tracker 接管 → `start OK`（`TRACKING_SUCCESS`、`visibility_rate=0.982`；错解析时约 1.4% → `TIMEOUT`）。
- **被否 / 未实现**：`undeclare_parameter` 做 cleanup；节点侧关心跳超时（manager 死则静默继续）；固定延时启动 manager / 自写 manager / 关 bond / 延长超时；`takeoff_controller` 自动释放；按「差角补偿」修姿态或只在 `air_perception` 内修。`bond_respawn` 未启用、实机独立急停不在范围；感知 v2（站距上限约 11.5 m 或量程 16 m 二选一）另立决策；`range_max_m=30.0` 由相机能力反算（物理上限 112.9 m：640×480 / hfov 1.74 rad → 367.8 px/rad，高亮球 1.2 m，`min_area_px=12`），`rmax` 占比偏高是真问题。
- **代码**：`src/agc_air/include/agc_air/lifecycle_node_base.hpp`、`agc_lifecycle_node.hpp`；`src/agc_air/src/px4_adapter.cpp`、`test/test_attitude_field_order.cpp`；`src/agc_air/launch/air_lifecycle_prewarm.py`；`src/agc_task/src/task_manager.cpp`、`src/agc_task/config/base.yaml`。

## 代码位置

- 就绪门脚本：`src/agc_sim/scripts/startup_gate.py`（判据 `entity:` / `gzservice:` / `graph-stable:` / ...）
- 实体事务：`src/agc_sim/scripts/scene_spawn_gate.py`
- 两个入口：`src/agc_task/launch/main.launch.py`、`src/agc_air/launch/air_bringup.launch.py`
- 复位门控：`src/agc_task/src/scenario_reset.cpp`、`src/agc_task/src/task_manager.cpp`
- 状态话题：`/agc/sim/entities_ready`、`/agc/scenario/ready`（`std_msgs/Bool`，latched）

## 不做什么

- **不**为就绪门增加固定计时替代分支。
- **不**改契约硬约束、坐标系、终态语义或冻结消息 ABI。实体与初始复位就绪布尔量不承载空中控制许可。
- **不**改 PX4 工具链、failsafe 锁定、目标模型与轨迹、安全阈值。
- **不**把节点内已有门禁（`task_manager` 五门、dwell 判据）改成 sleep —— 那些是**判据**，不是等待。
- **不**删除 `own_px4_delay_s` / `target_px4_delay_s` / `px4_warmup`：它们是 A/B 与极端负载回退口，
  只是不再是正确性前提（默认值改为 0 / false）。
- **不**在 `launch` 里自造"等话题"动作：`launch_ros` 无内置能力，且强行在 launch 内阻塞会卡住
  整个 launch 事件循环（其它动作全部停摆）。就绪判定一律在**独立子进程**里做。

## Consequences

**正面**

- 快机器上不再白等：车 / 目标在实体就绪后**立即**创建，不再固定等满 15 s；整段事务（含存在校验）在数十秒内完成。
- 己方 PX4 在图稳定后放行；显式判据降低撞上发现风暴的风险，不保证 `create entities failed: participant: 255` 不再出现。
- 慢机器上不再静默失败：spawn / 复位失败会**大声报**并给出未就绪项，而不是让任务层对着空气跑。
- 两个入口行为一致，"同一 PX4 在 `air_bringup` 里 12 s、在 `main` 里 25 s"的矛盾消失。
- 每段等待都有名字（`px4_own_gate` / `px4_target_gate` / `air_lifecycle_gate` / `scene_spawn_gate`），
  日志里能直接看出卡在哪一段。
- 启动失败与任务失败可区分：启动期是"没就绪"，任务期才是"没做到"。
- **历史观测基线**：旧单回合链路中曾观测到 start 后约 10–14 s 到达悬停。这不是固定等待值，也不能归因于现行交接。分别报告 bringup 与实际调用 start 后的事务；只测 bringup 时，start 仍记 `not_run`。[任务 action 台架](../../src/agc_task/test/test_run_mission_action.py)覆盖旧 epoch 即使已接管且高度达标也不能释放、跌落不下移起飞基准；[空中后端台架](../../src/agc_air/test/test_air_backend.py)覆盖合成 PX4 状态失效和运动学后端复位接管。两者均不是 Gazebo/PX4 整链多回合时序证据。

**代价 / 限制**

- 多了一个 gz-transport 依赖面（Python `gz.transport13` / `gz.msgs10`）。已在 `agc_sim` 的
  `package.xml` 声明；缺失时 `startup_gate` 的 `entity:` / `gzservice:` 判据恒未就绪并**打印原因**
  （不会静默通过）。
- 就绪门是**独立进程**，每次启动多 2–3 个短命进程；换来的是判定不阻塞 launch 事件循环。
- `scene_spawn_gate` 直接调 `create` 服务，不再经过 `ros_gz_sim create`；两者行为等价（同一服务），
  但**取证脚本**若依赖 `create` 子进程的输出行，需改看 `scene_spawn_gate` 的日志。
- 世界时钟推进判据假设世界以 `-r` 启动（未暂停）。以暂停态启动的世界会**显式超时失败**，
  而不是"创建成功但实体不动"——这是有意的：后者是更坏的静默失败。

**未决**

- 目标机"真正起飞"（ARM / 离地）仍由 `target_takeoff_guard` 以 150 s 上界观察，未纳入本状态机。
  它是**任务级**就绪（依赖 PX4 EKF 收敛与 driver 首帧），与启动级就绪是两件事，分开登记更清楚。
- `run_demo` 的就绪门仍以"话题新鲜"聚合（`start_service` / `gt_*_fresh` / `cmd_vel_fresh` /
  `air_odom_fresh`）。它可以进一步消费 `/agc/sim/entities_ready` 与 `/agc/scenario/ready`
  来**提前**报出"卡在哪一段"，但那是呈现层改造，不在本次范围。

- 外部对照：成熟 ROS 2 栈（Nav2 `nav2_lifecycle_manager`、`crazyswarm2`）都用 `wait_for_service` + 状态查询承载「是否就绪」，而不是固定 sleep；本仓 `lifecycle_manager_air` 沿用该范式，本篇补上的是**它之前**那一段。
- 并入：《生命周期可重建与启动健壮性》
