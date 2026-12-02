<a id="top"></a>
# 地面安全层自研：输入契约、判定模型与失效语义

> **结论**：地面安全层由本仓自研，规划地图是唯一放行来源（直连 3D 激光仅作单调否决）；判定顺序固定为「输入闸 → 可停性闸 → 方向化走廊定档」，输出恒为输入的收缩且启动即 20 Hz 发命令；支持「判定恒开、执行可关（`enforce`）」的观察模式；所有阈值语义与失效状态显式可测、可离线重放。

## Status

accepted（2026-11-13）

## 决策

### (a) 规划地图是唯一放行来源
<a id="inputs"></a>

五项必需输入任一缺失或失效即输出零速；自车遮挡快照与车载 3D 激光按各自角色接入：

| 输入 | 话题 | 角色与缺失语义 |
|---|---|---|
| 原始速度意图 | `/agc/ground/cmd_vel_raw` | 必需；缺/超时 → `NO_COMMAND` |
| 车体状态 | `/agc/ground/odom_state` | 必需。缺少当前 epoch 的有效状态时输出零速 |
| 规划层地图 | `/agc/map`（2 Hz）+ `/agc/map/valid` | 必需；缺/超龄（≥3 周期）/无效 → `MAP_MISSING` / `MAP_STALE` / `MAP_INVALID` |
| 任务许可 | `/agc/task/state` | 必需；非许可态/过期 → `NO_PERMIT` |
| 自车遮挡来源 | `/agc/map/ground_snapshot` | 可选；仅同图匹配时按 [ADR-0063](0063-ground-start-self-occlusion.md#top) 解释车体已占区 |
| 直连车载 3D 激光 | 原始点云 | 单调否决通道：只收紧不放行，降级限速与失鲜语义见 [ADR-0064](0064-dual-source-ground-obstacle-perception.md#top) |

- 不将逐格证据元数据拉入 20 Hz 实时路径；不读二维 `scan`、costmap 或障碍真值。
- 任务、全局规划与安全滤波从同一 `GroundOdomState` 读取位姿、有效性与 epoch，内嵌 `odom.header.stamp` 为源采样时刻。适配器从带时间戳的复位提交事实建立分界，采样时刻在分界及以前的晚到真值作废。消费者只接纳当前已知 epoch，避免不同 epoch 的有效标志和位姿拼接。传统 odom 与有效性话题供兼容消费者使用。复位的提交定义见 [ADR-0014](0014-task-fsm-and-scenario-transaction.md#top)。

### (b) 地图取值语义
<a id="map-semantics"></a>

`100`（占据）与 `99`（内切）均为**阻挡**；`1–98` 为可通行 + 限速；`0` 为已知自由；`-1`（未知）**不是已知自由**（进入制动扫掠即拒行）。

### (c) 固定判定顺序与只裁不造
<a id="verdict"></a>

顺序固定为 **输入闸 → 可停性闸 → 定档**，不可交换（细则见 [地面安全层判定与标定](../../src/agc_ground/README.md#13-判定顺序不可交换)）：
- **输入闸**：检新鲜度、坐标系、几何一致性、许可与参数合法性。未来时间戳超出允许范围判 `CLOCK_ANOMALY`，不钳零；容差仅用于地面里程计，见 [ADR-0016](0016-episode-window-and-sample-validity.md#time-budgets)。
- **可停性闸**：计算制动距离 `s_brake`，沿当前速度扫掠车体 footprint；新扫区域须全为已知自由（车体内按 ADR-0063 核验自车遮挡）。未知在制动距离外不判违规。
- **定档**：按 [ADR-0010](0010-safety-thresholds-and-failsafe.md#top) 顺序不变量落入 `PASS / SLOW / STOP_COLLISION / STOP_EMERGENCY`。
- **只裁不造**：输出恒为输入的收缩（按比例缩小或归零，且 `SLOW` 同时约束线/角速度），绝不改方向或绕行。

### (d) 显式失效状态与活性保证
<a id="fail-states"></a>

- 常规输出从节点启动即按 ROS 时间发布，无有效输入时发零速。实时模式另用单调墙钟监测 `/clock`、odom 与命令源戳是否推进；超时只发零速，恢复非零仍须新鲜输入通过原闸。同步锁步不启用墙钟进展门，允许正常暂停；保留安全计算超预算的零速保护。该保护仍可能随主机负载触发，不作为跨次确定性证据。
- 状态为显式枚举（`STARTUP / NO_COMMAND / NO_PERMIT / BODY_INVALID / MAP_MISSING / MAP_STALE / MAP_INVALID / CLOCK_ANOMALY / PARAM_INVALID / BUDGET_EXCEEDED / STOP_EMERGENCY / STOP_COLLISION / SLOW / PASS`）；`PARAM_INVALID` 启动即拒；`STOP* → PASS` 与 `SLOW → PASS` 恢复必须带迟滞；扫掠格数超上限按未知 fail-closed。

### (e) 唯一执行口与可测边界
<a id="port"></a>
<a id="boundary"></a>

- 执行边界见 [ADR-0020](0020-package-boundaries-and-runtime-topology.md#execution-port)；非命令诊断 `/agc/ground/safety_status` 使用 `agc_msgs/msg/GroundSafetyStatus`（`transient_local`），按[版本化扩展契约](0020-package-boundaries-and-runtime-topology.md#messages)校验。
- 判定逻辑抽为**零 ROS 依赖的纯头文件** `safety_policy.hpp`，节点只做薄适配壳，并支持录制序列离线重放（`safety_replay`）逐拍对齐。

### (f) 物理反解、实测标定与横向逃逸边界
<a id="j"></a>

- 制动加速度、反应时间、栅格量化余量须在含相机的整链环境下实测回填，三档距离保持不动；`SLOW` 降速下限由 `slowRatioFloor()` 从实测横移能力反解，启动期低于下限即拒绝启动。
- **能力主张与承诺边界**：当前底盘 `max_offset = 0.65 m`（`rl.yaml` 与 `ground.yaml` 同值）、`slow_min_ratio = 1.0`。安全层只承诺「能在进入障碍前停住」，**不**承诺横向躲避或绕障。

### (g) 执行开关：判定恒开、执行可关（观察模式）
<a id="observe-mode"></a>

- 通过单一路径透传开关 `enforce`（`run_demo.sh --safety-enforce on|off` → `main.launch.py` → 节点参数 / `air.yaml` 的 `safety.enabled`）。
- `enforce=false` 只对常规算法判定做反事实透传，不绕过实时输入断流的零速看门狗。观察模式产物标为不可部署，不得用于安全结论或介入率计算。

### (h) 方向化定档：`d_corridor_m`
<a id="directional"></a>

- 定档距离只量**沿当前运动方向、车体宽度带内**的纵向间隙 `d_corridor_m`，取消各向同性“圆形禁行区”误停；侧方与转向碰撞由制动扫掠（`swept_blocked`）兜住。
- 带内无阻挡（`d_corridor_m < 0`）即前方净空无穷，不得回退各向同性；原地旋转只限速不判停；静止按最近距离判；三档数值与未知 fail-closed 语义不变。

### (i) 物理制动包络
<a id="braking-envelope"></a>

**试验配置。** 在同一 `ground_safety_filter` 中，`braking_envelope_enabled` 选择物理包络或固定经验限速，默认保留经验臂。两臂共用地图放行、目标有效性、独立激光扫掠否决、看门狗及唯一执行口。对照实验固定其余参数并启用 `enforce`；观察模式的反事实透传不具备下列保证。

**可复核净空。** 地图以当前车心为中心，从最近未知格、阻挡格的实际边界、地图外边界及局部搜索上界中取最小距离。新鲜激光以采样时传感器位置为中心，每个水平扇区取低位真实回波可通透距离，并受最近障碍回波截断；缺测扇区的距离为零。取各扇区最小值，并扣传感器与当前估计车心的偏移。两半径取交集，再扣车体外接半径和位姿帧龄内的最大位移，结果截到零得到 $R_{\mathrm{eff}}$。这个圆盘是前向、反向及转向制动扫掠的共同保守下界，避免变向把恰好可停的证据当作仍然有效。激光断流且地图来源有效时，地图净空按参与来源中最早耗尽的新鲜度预算线性衰减；超龄或没有有效地图来源时停车。历史激光点只参与否决。

**标定。** 取 $s=|v|$，$a$ 为最不利载荷、附着、坡度和运动方向的有效制动减速度实测保守下界。$\tau$ 为零命令到开始减速的保守时延、最老参与证据或位姿的帧龄、以及包含调度抖动的控制周期上界之和。底盘时延与减速度用阶跃和真值对齐；既有底盘时延的 P95 只用于试验配置，部署前须校验上界。$m$ 覆盖位姿、测距、扇区采样和栅格等未显式扣除的误差。$u=v_{\mathrm{obs,max}}$ 是场景内障碍接近速度上界，动态场景须按场景设置并用真值验证。

**静态场站验收。** `safety_tiers`（seed 42，full）已验证固定经验臂三档与物理包络臂的真实激光放行、场景复位和正常停机。`87493af` 的持续零命令样本 `20261202-safety_tiers-42-203855-b-brake` 从实测 1.5375 m/s 到 0.0253 m/s，历时 0.472 s，弧长 0.2351 m。停车段按弧长折算的等效减速度，在加 0.03 m 距离余量并取首零相邻拍较低速度后为 4.42 m/s²，支持试验配置的 3.2754 m/s² 与本次实测停车距离对照。此值属于该次静态仿真停车段的等效下界。逐点减速度保证、其他载荷与地面条件以及动态障碍仍以本节的条件性证明与对应工况标定为准。实际速度在首零后短时升至 1.5633 m/s，应保留为命令速度上限与实测速度之间的跟踪误差记录。

**安全集合。** 有效自由证据下，停车所需净空为

$$
D(s)=\underbrace{s\tau + \frac{s^2}{2a}}_{d_{\mathrm{brake}}(s)}
+ m + u(\tau + s/a).
$$

设 $q=R_{\mathrm{eff}}-m-u\tau$，$b=a\tau+u$。$q\leq0$ 时发零速；否则解析上界为 $v_{\mathrm{env}}=2a q/(\sqrt{b^2+2a q}+b)$。放行要求当前速度上界满足 $D(s)\leq R_{\mathrm{eff}}$，将地图动作同比缩小至 $|v|\leq v_{\mathrm{env}}$。例如 $\tau=0.55$ s、$a=3.2754$ m/s²、$m=0.20$ m、$u=0.50$ m/s 时，$D(0)=0.475$ m，$D(1.5)\approx1.872$ m。两者之间每个正净空余量都给出 $0$ 到 $1.5$ m/s 之间的严格速度上界。

**状态转移与证明。** 地图状态机沿用输入闸、扫掠、定档和恢复迟滞。它只有在 `PASS` 或 `SLOW` 才能送出候选。第二层逐拍保留、同比缩小或归零候选速度；失去来源证据、直接扫掠命中或当前速度超过包络时输出 `STOP_COLLISION`。第二层可以在下一拍解除否决，但必须取得地图状态机的有效候选并重新通过全部否决条件。

放行计算使用测得车速和限幅后的命令。证明要求刹车前的平移速度受两者最大值约束，含位姿采样至本拍之间的变化及执行器跟踪误差。在这个条件下，等待剩余反应时间 $\Delta t$ 时，净空最多消耗 $(s+u)\Delta t$，而剩余所需净空至少下降相同的量。开始制动后以 $\dot s\leq -a$ 积分，剩余闭合距离不超过 $s^2/(2a)+us/a$。因此放行时净空有余量就可持续保持至刹停。新一拍只有重建安全集合后才可刷新命令；核查失败则在原证据覆盖的时限内制动。证明还要求地图的自由证据覆盖该圆盘，激光目标尺寸与地表条件满足束间、盲区和遮挡标定，突发障碍从已核验区域边界以不超过 $u$ 的速度接近。证据误报自由、障碍在圆盘内瞬移、运动超界或车停稳后障碍继续接近均超出刹停保证。

## 不做什么

- **不**做规划、绕行、建图、Nav2 兼容层、动态障碍预测或三维安全承诺。
- **不**允许从直连激光放行，不新增第二命令发布者或双安全层切换开关。
- **不**把 `enforce=false` 当路线分支或把其产物当作可部署安全结论。

## Consequences

- **正面**：消除 Nav2 启动静默、停发与私有接口耦合；判据有物理量纲且可离线逐拍重放；方向化定档消除侧方柱子误停。
- **限制**：`slow_min_ratio = 1.0` 意味着 `SLOW` 档事实不降速，风险由 `STOP_*` 距离承担；直连激光受近距盲环、束间距与量程限制；地图断流期间按设计 fail-closed 停车。

## 代码位置

- 纯判定核与节点：`src/agc_ground/include/agc_ground/safety_policy.hpp`、`src/agc_ground/src/ground_safety_filter.cpp`
- 配置：`src/agc_ground/config/ground.yaml`
- 单测与核查：`src/agc_ground/test/`（含 `safety_replay.cpp`）、`scripts/checks/check_safety_layer_live.py`、`scripts/checks/check_safety_tiers_escape.py`。离线回放核对策略行为，不重新标定真实制动能力。

## 参考

- 契约：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints)｜安全阈值：[ADR-0010](0010-safety-thresholds-and-failsafe.md#top)｜双源感知：[ADR-0064](0064-dual-source-ground-obstacle-perception.md#top)｜局部避障与 `SLOW`/动态停障解耦：[ADR-0065](0065-ground-local-controller-and-safety-decoupling.md#top)
- 操作规范：[地面安全层判定与标定](../../src/agc_ground/README.md#top)、[包边界](../conventions/包边界.md#testable)
- 并入：《地面横向逃逸能力裁定》
