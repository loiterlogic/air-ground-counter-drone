<a id="adr-index"></a>
# ADR 索引（自动生成）

> **本文件由 `scripts/tools/adr_index.py` 生成，请勿手改**；改了会被 `--check` 抓到。
> 规则：编号与标题取自文件名与一级标题，`Status` 与「结论」取自各篇正文，**不推断、不改写**。
> 用法：查决策先扫本表 → 只打开命中的 1–2 篇；**不要**靠 `grep` 全目录。
> 全量决策仍以各 ADR 正文为准；本表只是索引。状态说明见 [目录与命名规范](../conventions/目录与命名规范.md#10-产物分类与生命周期)。
> 本索引只列**现行**编号；历史编号与合并关系由 git 回答，不再维护映射表。

## ADR 的写法与改动

> 本节只做索引级提示；规则本体见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)。

- **自足**：一篇 ADR 让读者直接回答选了什么、为什么、关键数值、边界、代码落点；不写过程叙事。
- **Status 一行**：`accepted` / `deferred` / `superseded by ADR-NNNN` / `proposed`；合并史不写进 Status。
- **取代即压缩**：旧篇只留标题、`Status` 与一句「由 ADR-NNNN 取代」，正文删除；git 承担审计。
- **引用**：决策只引 `ADR-NNNN` + 稳定锚点；禁止评审、轮次、章节编号或临时文件编号作为决策依据。
- **提案权**：现行规范不得否决技术提案；否决只依据硬约束、安全、证据真实性或用户裁定。

## 怎么用

- **想知道某件事当初怎么定的**：按标题/结论里的关键词在表里找，再点进去看正文。
- **`Status` 是原文摘录**（可能带日期与限定语）；`accepted` 表示决策有效，不代表实施完成。
- **`deferred` 不等于废止**：表示已裁定暂缓，括号里通常写了阻塞原因。
- **`deferred` 项写在正文对应小节**：以 `**deferred**` 显式标注；查暂缓项请搜正文，不要只看本表。
- **暂停的路线其 ADR 仍是 `accepted`**：暂停事实由  [ADR-0025](./0025-publishing-boundary-and-retirement.md#top) 承载，不写进 ADR 状态。

## 统计

- 合计 **51** 篇：`accepted` 51 篇、`deferred` 0 篇

## 索引表

| 编号 | 标题 | Status | 结论 |
|---|---|---|---|
| [0001](./0001-project-positioning-and-execution-scope.md) | 项目定位：全新重写、纯仿真交付与研究主线 | accepted（2026-11-02） | **软著登记对象** = `src/` 下的包； **「平台搭建」交付物** = 本**仿真**平台（世界 + 车 + 无人机 + 协同栈），不是实物平台； **论文素材** = 本仓库仿真实验产物（`experiments/`），论文在本仓库内完成。 |
| [0002](./0002-docs-source-of-truth-and-reference-discipline.md) | 文档真源分层与引用纪律 | accepted（2026-11-17） | 不可变约束、坐标系、终态语义、接口语义 · [ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints) 难以逆转的决策、算法思想、数值裁定 · `docs/adr/` 当前任务的范围、出口判据与依赖 ·… |
| [0003](./0003-nav2-paradigm-absorption.md) | Nav2 范式吸收：模式全覆盖、按命令源裁剪 | accepted（2026-11-02）；部分 superseded by [ADR-0045](0045-ground-safety-layer-self-owned.md#top) | **地面域**真跑 Nav2 本体组件；**空中域不引入 Nav2 运行时进程**，但重写时全面采纳其架构范式（costmap 分层语义、lifecycle 节点、planner / controller server 抽象、行为树），并保留 / 优化 LQR 与自研避障。唯一执行口 `/agc/… |
| [0004](./0004-ground-control-rl-primary-and-nav2-safety.md) | 地面控制栈：RL 主控、Nav2 安全层与共享控制库 | accepted（2026-11-02）；部分 superseded by [ADR-0045](0045-ground-safety-layer-self-owned.md#top)、[ADR-0046](0046-lateral-escape-capability-narrowing.md#top) | **RL 主控**：RL 直接输出 `cmd_vel`，经 Nav2 `collision_monitor`（按多边形区域缩放 / 急停）收敛到唯一执行口 `/agc/ground/cmd_vel`。链路顺序固定为 `RL → cmd_vel_raw → collision_monitor → 唯… |
| [0005](./0005-px4-toolchain-and-link.md) | PX4 工具链：uXRCE-DDS 链路、本体依赖与 pin 清单 | accepted（2026-11-02） | 空中链路以 Micro-XRCE-DDS Agent + `px4_msgs`（`release/1.15`，与固件 v1.15.4 同版）直连 PX4 uORB，**弃用 MAVROS / MAVLink 中间层**。节点自行处理 uORB 语义：微秒时间戳、NED/FRD 与 ENU 的换算、… |
| [0006](./0006-experiment-artifacts-and-evidence-discipline.md) | 实验产物与证据纪律 | accepted（2026-11-02） | 所有实验产物只落一个根，按 campaign → run 两层组织： |
| [0007](./0007-scene-geometry-single-source-and-layout.md) | 场景几何单一真源、布局范式与物理驱动 | accepted（2026-11-02）；部分 superseded by [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top) | `agc_car` 重设为差速两驱动轮 + 2 caster，挂 `gz::sim::systems::DiffDrive`；`wheel_separation` / `wheel_radius` / `max_wheel_torque` / `max_wheel_accel` 落 `agc_si… |
| [0008](./0008-air-trajectory-and-tracking-calibration.md) | 空中轨迹与跟踪参数标定 | accepted（2026-11-02） | **「8 字」改为真八字（Gerono）**：`x = cx + rx·sinθ`、`y = cy + ry·sinθ·cosθ`（自交成 ∞），`rx=15`、`ry=9`、 `h=2.5 m`；**全程恒速 `v=2.0 m/s`**（弧长参数化，无加减速）；**删去「角速度 0.1」**。… |
| [0009](./0009-perception-truth-derived-and-vision-path.md) | 感知口径：真值派生与能力边界（视觉路径已退役） | accepted（2026-11-02） | 通道模型对**世界真值**加：丢包 / 突发丢失 / 几何门控（量程 + FOV）/ 遮挡 / 高斯噪声与偏置，并给出已标定 `confidence` 与观测序号。通道定义与噪声模型由单一参数注入，节点不得覆写。 **不做**真实视觉 / 雷达检测算法；感知**不**消费点云（点云属地面 cost… |
| [0010](./0010-safety-thresholds-and-failsafe.md) | 安全阈值、末端失效停车与安全屏障 | accepted（2026-11-02） | 契约硬约束 [hc-2](0020-package-boundaries-and-runtime-topology.md#hc-2) 保留的是**顺序不变量** `紧急 < 碰撞 < 安全`；三档**绝对值**由地面安全层按实测动力学标定，属契约真源的可标定量。旧值 `0.7 / 0.9 / 2.… |
| [0011](./0011-interception-and-fire-control.md) | 拦截口径与火控：发射式网、交战门与在飞生命周期 | accepted（2026-11-02） | **物理捕获**：以发射式网的物理模型判定，终态 `INTERCEPT_CONFIRMED` + `reason_code = CAPTURE_NET`。 **电子干扰**：**行为级等价**—— 对入侵者强制 `RTL` / `LAND` / `HOLD`，或用「停发 Offboard 指令」触… |
| [0012](./0012-spawn-clearance-and-reset-transaction.md) | 出生净空与场景复位事务 | accepted（2026-11-02） | 拆为两条**独立**语义： |
| [0013](./0013-ground-planning-path-contract.md) | 地面规划：基线路径、重规划策略与外部规划器契约 | accepted（2026-11-02） | 每次**成功**规划记录绑定三元组，仅在绑定仍有效时继续使用既有路径：**目标身份**（规划时刻 goal，`last_plan_goal_`； 当前 goal 位移 > `replan_displacement_m` → 目标变）、**地图签名**（`last_plan_map_sig_`，见… |
| [0014](./0014-task-fsm-and-scenario-transaction.md) | 任务 FSM、起始事务与终态锁存 | accepted（2026-11-02） | `main` 由 `rclcpp::spin` 改 `MultiThreadedExecutor`；`/agc/task/start` 与 `/agc/task/abort` 放专用 互斥回调组（`srv_cb_group_`），服务回调可在本线程阻塞等 `reset` / `reset_phas… |
| [0015](./0015-jam-authorization-and-confirmation.md) | 干扰：单一授权、真实确认与因子分离 | accepted（2026-11-02） | **授权**：仅当「命令合法」（`key in JAM_MAP`）**且**「作用包络**新鲜**」才产出**已校验授权事件** `JAM_*`（发布到 `/agc/task/jam_state`）并 `_send_nav_state`；未知命令 / 包络外 / 包络过期（未就绪）一律**不产出事… |
| [0016](./0016-episode-window-and-sample-validity.md) | episode 窗口统计与有效样本掩码 | accepted（2026-11-02） | 以 task 进入 / 离开 **active**（`AIR_SEARCH` / `TARGET_ACQUIRED` / `GROUND_APPROACH`）为事件边界： |
| [0017](./0017-time-budget-and-clock-sources.md) | 时间预算口径与时钟/源时刻 | accepted（2026-11-02） | `mission_sim_budget` · `ros_sim`（`now − start_time_`） · `task_manager` · `t_max_s`（`config/base.yaml` 单一注入） · **任务预算**：episode 任务超时判据（超时算失败） `episode… |
| [0018](./0018-acceptance-and-coverage-matrix.md) | 验收判定与整链覆盖矩阵 | accepted（2026-11-02） | `classify_acceptance_layers(result)` 输出三层布尔： |
| [0019](./0019-lifecycle-and-startup-robustness.md) | 生命周期可重建与启动健壮性 | accepted（2026-11-02） | 基类提供 `declare_param_idempotent<T>(name, default)`：`has_parameter` 先判，已声明则直接读取。被管空中节点（`px4_adapter / takeoff_controller / trajectory_tracker / standof… |
| [0020](./0020-package-boundaries-and-runtime-topology.md) | 包边界、语言选型与运行拓扑 | accepted（2026-11-02） | **C++（`ament_cmake`）**：性能 / 实时敏感域—— 空中链路（高频 uORB）、感知融合（高频点云 / 图像）、 地面安全层（硬约束的实时逃逸能力）。理由：低延迟、可控内存、无 GIL、可给实时保证。 **Python（`ament_python`）**：RL 与工具脚本——… |
| [0021](./0021-gui-headless-equivalence.md) | GUI/headless 等价、确定性探针与平台冻结 | accepted（2026-11-02；等价门 deferred，见 (j)） | 最小平台产出「语义正确、可复现、可被训练的环境 + 一致的 train / eval 协议」，验收锚 = 同 seed 可复现 / 指标齐全。**RL 算法、网络、奖励、训练步数、论文问题不在入口出口内**（属 [ADR-0022](0022-research-propositions-and-d… |
| [0022](./0022-research-propositions-and-decision-rule.md) | 科研命题、度量口径与判定规则 | accepted（2026-11-02） | **P1 协同收益（主线）** · **协同程度 α** = {空地协同策略, 非协同（地面单体 / 空中固定航迹）} · 同传感权限 / 速度约束 / 安全层 / 终态 **P2 RL 职责分层（副线）** · **职责分层 β** = {臂 A: c2（RL 直接出 `cmd_vel`）, 臂… |
| [0023](./0023-adjudication-record-and-exit.md) | 裁定记录与出口闭合 | accepted（2026-11-02） | **E1** · raw / effective **同拍**归因 · 同拍配对 + 干预标注；shield=true 时 `intervened=276/439`、干预时长 13.09 s，shield=false 时 `intervened=0` **E2** · **最小动态火控** · 完… |
| [0024](./0024-multi-worker-isolation.md) | 多 worker 隔离与扩容准入 | accepted（2026-11-02） | 约束 4 封死了"按 domain 隔离"的常规做法；独立 netns 下每 worker 拥有独立 loopback，于是所有 worker 可**统一使用 `ROS_DOMAIN_ID=0`**（规避非 0 域缺陷）、DDS 发现（`LOCALHOST`）天然不出 netns、PX4 MAVL… |
| [0025](./0025-publishing-boundary-and-retirement.md) | 发布边界：公开仓库只含源码与文档 | accepted（2026-11-02；2026-11-17 修订：`docs/archive/` 退役，改为「历史只由 git 承担」） | 入库：`src/`、`scripts/`、`docs/`、`.agents/`、`.coordination/`（台账，不含逐轮过程物）、`GLOSSARY.md`、`AGENTS.md`、`toolchain/README.md`、模型资产（如 `wheel.stl`）。 |
| [0026](./0026-leader-worker-collaboration-and-batch-authorization.md) | 协作机制：同进程双模型分工与批次授权 | accepted（2026-11-02） | Leader · 讨论、诊断、裁定、派工、**独立验收** · 创建 Worker，之后 `send_message` 复用 Worker · 实施、构建、实验、如实回报 · 回报时通知 Leader 审查 |
| [0027](./0027-uxrce-startup-reproducibility.md) | uXRCE 启动可复现性：预热、错峰与种子协议 | accepted（2026-11-02） | 本篇只覆盖**启动可复现性**：进程清场、PX4 启动错峰、可选 warmup、空中就绪门、seed 派生与注入。 它**不**改变估计 odom 契约、**不**替代正式测量门、**不**宣称整链确定性。per-instance seed 派生 只适用于full 组合；standalone `a… |
| [0028](./0028-dds-discovery-range-and-transport.md) | DDS 发现范围与传输：按 `lo` 能力探测，禁止写死 `LOCALHOST` | accepted（2026-11-04） | DDS 发现范围与传输的**唯一决定点**是 `scripts/demo/dds_transport.py`。 禁止在任何其它位置写死 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。 |
| [0029](./0029-continuous-validation-layers.md) | 持续验证：三个回归入口与「负例加严」判定 | accepted（2026-11-04） | `scripts/run/run_smoke.py` · 离线冒烟 9 组 · 每次提交 · 否 · ~45 s `scripts/run/run_full_regression.py` · `full` 整链 3 场景 · 定时 · 是 · ~240 s `scripts/run/run_reg… |
| [0030](./0030-nadir-camera-capability.md) | 机载正下视（nadir）相机能力 | accepted（2026-11-04）；部分 superseded by [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top) | 新增机型取值 `gz_agc_x500_nadir`（复用**已有** launch 参数 `px4_sim_model`，**不新增 launch 参数**）。 默认 `gz_x500` 时：不加相机、不注入任何新环境变量、rcS 走原路径 —— 与改动前完全一致。 |
| [0031](./0031-target-motion-and-speed-regime.md) | 目标无人机运动规则与三主体速度体制 | accepted（2026-11-04） | 本篇同时覆盖**目标无人机运动规则**与**速度调研与运行节奏优化**两项结论； 两者共用 `intruder_driver` 与 `scenarios.yaml` 的同一批参数（目标机速度本身就是 运动规则的一部分），故合并为一条决策。 |
| [0033](./0033-review-snapshot-retirement.md) | 评审快照目录退役（`docs/reviews/`） | accepted（2026-11-06） | **删除** `docs/reviews/`：不留转发文件、不留软链、不迁 `docs/archive/`。取回方式是 `git show d793126:docs/reviews/<路径>` 或 `git log --all -- docs/reviews/`。 **不迁归档的理由**：评审快照… |
| [0034](./0034-paper-direction-resume-and-doc-isolation.md) | 论文方向解禁与私人文档隔离 | accepted（2026-11-07） | 论文方向**正式立项**，可作为任务链的合法来源。 **迁移推进**不在本次解禁范围内：本条不重启 ROS1 → ROS2 迁移推进（旧树已删除，[ADR-0025](0025-publishing-boundary-and-retirement.md#top)）。 解禁**不等于**放行任意源码… |
| [0035](./0035-perception-map-representation-and-unknown-policy.md) | 感知地图表示、相机口径与未知空间策略 | accepted（2026-11-09；证据层分辨率由 [ADR-0040](0040-perception-multi-resolution-evidence-and-planning-layers.md#top) 修订） | 删除合并框相关的全部函数、话题 `/agc/map/obstacles` 与 RViz 侧配套渲染代码；`agc_demo.rviz` 的 `Map` 显示设为 `Enabled: true`、Alpha 0.85。 **不保留**「只发不画」的僵尸话题，也不保留任何「顺手接回来」的参数入口——留… |
| [0036](./0036-dense-obstacle-map-and-per-map-spawn.md) | 高密度障碍图与出生位按地图派生 | accepted（2026-11-10；布局与间距数值由 [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top) / [ADR-0044](0044-dense-map-second-gap-widening.md#top) 更新） | `src/agc_sim/config/maps/dense_map.yaml` 在 `world_map.MAP_GEOMETRY_FILES` 登记。定位是**能力 / 压测图**：承载高密度规划实验 + 压测 `collision_monitor` 在密排小件下的行为。**演示主地图仍是 `… |
| [0037](./0037-dense-map-random-layout-and-plain-ground.md) | 高密度图改为随机撒点、间距加宽、地面按地图纯色化 | accepted（2026-11-10） | 范式取自 `refs/Fast-Planner/uav_simulator/map_generator/src/random_forest_sensing.cpp`： `uniform_real_distribution` 均匀撒点 + 与已放置点做距离拒绝采样。**只迁移范式，不抄资产/尺度**… |
| [0038](./0038-startup-readiness-gates.md) | 启动就绪门：以可观测判据替代固定秒数 | accepted（2026-11-10） | 每个启动阶段必须能回答"它凭什么算就绪"，且答案是**可以查询的事实**，不是"过了 N 秒"。 允许的事实只有五类： |
| [0039](./0039-occupied-evidence-lifecycle-and-support-gates.md) | 占据证据的生命周期、空间支持与遮挡置信度 | accepted（2026-11-10） | `LogOddsParams::occupied_expire_frames`（`occupied_expire_s`，按实测帧率换算）： 某格进入 occupied 后，若连续超过该时长**没有被任何正向 hit**，则按 `p_decay` 逐步削弱， 降到 `occupied_exit_th… |
| [0040](./0040-perception-multi-resolution-evidence-and-planning-layers.md) | 感知地图的多分辨率表示：证据层与规划层分离 | accepted（2026-11-10） | `perception_resolution`（默认 0.25 m）是证据累积与 carving 的分辨率； `/agc/map` 的 `resolution`（0.5 m）是**规划消费格式**，由证据层派生。 |
| [0041](./0041-geometry-metadata-instances-and-risk-map.md) | 几何层元数据、障碍实例层与规划风险图 | accepted（2026-11-10） | `ObstacleFootprintArray` 增两个**并行数组**（与 `points` 等长）： |
| [0042](./0042-point-uncertainty-arbitrary-resolution-and-reachability.md) | 逐点不确定度、任意分辨率派生、逐格元数据与栅格可达率 | accepted（2026-11-11） | `ObstacleFootprintArray` 增**四条并行数组**（与 `points` 等长）：`point_cov_xx` / `point_cov_xy` / `point_cov_yy` / `point_view_cos`。 |
| [0043](./0043-instance-drift-percentile-and-stability-criteria.md) | 稳定性主判据的分位数选择：p50 而非 p90 | accepted（2026-11-11） | `instance_drift` 主判据从 **p90 ≤ 0.25 m** 改为 **p50 ≤ 0.15 m**；p90 保留为**诊断**（不进 verdict），与 `delta_p99` 同样处理。 |
| [0044](./0044-dense-map-second-gap-widening.md) | `dense_map` 间距第二轮加宽：2.3 → 2.645 m，区域不变、实体数降到 486 | accepted（2026-11-12） | 生成器：`MIN_GAP = 2.645`、`CORE_HALF = 35.0`（不变）； 判据仍是**拒绝采样的下限**（不是均值），并保留「足迹不穿插」的保守外扩 0.05 m； 固定种子**不变**：随机 ≠ 不可复现，证据仍可复核。 |
| [0045](./0045-ground-safety-layer-self-owned.md) | 地面安全层自研：输入契约、判定模型与失效语义 | accepted（2026-11-13） | 输入契约固定为**五项必需 + 一项可选**：原始速度意图、车体状态、规划层地图、地图知识时效、 任务许可缺一即零速；逐格元数据只供离线标定与 GUI 取证，**不进实时路径**。 |
| [0046](./0046-lateral-escape-capability-narrowing.md) | 地面横向逃逸能力裁定：收窄 `max_offset`、冻结反应窗口、`SLOW` 不降速 | accepted（2026-11-13） | 取值依据 = **方法修正后的重复实测下沿**（3 批 / 6 轮，见下表）， 不是"取个整数好看"，也**不是**沿用改造前那批 `0.769 m`。 |
| [0047](./0047-directional-safety-tier-semantics.md) | 地面安全层的**方向化**定档：`d_collision` 保留数值，取消"圆形禁行区"语义 | accepted（2026-11-13） | 新增 `SweepResult::d_corridor_m` / `SafetyDiagnostics::d_corridor_m`：**只量**「沿当前运动方向、 车体宽度带内（`\|横向偏移\| ≤ footprint_half_width + cell_epsilon`）」的纵向间隙。 |
| [0048](./0048-ground-hybrid-astar-se2-planner.md) | 地面全局路径规划：Hybrid A* on SE(2) 的四阶段链、双阻挡集与双判据重规划 | accepted（2026-11-14） | `hybrid_astar_se2_planner`（节点名 / 可执行名 / `ground.yaml` 参数段名三者一致）。 |
| [0049](./0049-sparse-map-and-dense-map-negative-control.md) | 地图几何的两极：`sparse_map` 作可通行正例，`dense_map` 作几何不可行负例 | accepted（2026-11-14） | 它的价值不是"证明车能过"，而是： |
| [0050](./0050-adr-self-contained-and-proposal-rights.md) | ADR 写作与提案权：自足、单状态与规范边界 | accepted（2026-11-17） | 读者只打开一篇 ADR 就应能回答：选了什么、为什么、关键数值与口径、边界（不做什么）、代码落在哪里。 |
| [0051](./0051-experiment-naming-and-retention.md) | 实验命名与收录标准 | accepted（2026-11-17） | 格式：`^[a-z][a-z0-9]*(-[a-z0-9]+)*$`，长度 2–32，全小写英文与连字符。 名字必须让没读过过程台账的人看懂「这个 campaign 在研究什么」。 **禁止**阶段/轮次/批次/里程碑编号：`n1`、`n3`、`w6`、`w7`、`p1`、`s07`、`m0`、`… |
| [0052](./0052-script-single-tree-and-base-lib.md) | 脚本单树与基础库 | accepted（2026-11-17） | 仓库级可执行脚本与核查**全部**放在 `scripts/` 下；根 `tests/`、`scripts/tests/` 取消，`scripts/research/`、`scripts/archive/` 删除（不归档）。各包自带的测试留在 `src/<pkg>/test/`，不归本 ADR 管。 |

## 相关

- 文档分层、当前态与引用纪律：[ADR-0002](./0002-docs-source-of-truth-and-reference-discipline.md#top)
- ADR 写法、取代压缩与提案权：[ADR-0050](./0050-adr-self-contained-and-proposal-rights.md#top)
- 新增 ADR 的模板：[`.agents/skills/domain-modeling/ADR-FORMAT.md`](../../.agents/skills/domain-modeling/ADR-FORMAT.md)
