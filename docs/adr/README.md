<a id="adr-index"></a>
# ADR 索引（自动生成）

> **本文件由 `scripts/tools/adr_index.py` 生成，请勿手改**；改了会被 `--check` 抓到。
> 规则：编号与标题取自文件名与一级标题，`Status` 与「结论」取自各篇正文，**不推断、不改写**。
> 用法：查决策先扫本表 → 只打开命中的 1–2 篇；**不要**靠 `grep` 全目录。
> 全量决策仍以各 ADR 正文为准；本表只是索引。状态说明见 [目录与命名规范](../conventions/目录与命名规范.md#10-产物分类与生命周期)。
> 本索引列出全部现行文件；`superseded` 只保留一行指针，历史编号与合并关系由 git 回答。

## 怎么用

- 查决策先扫本表，再打开命中的 1–2 篇；写法与提案规则见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)。
- `Status` 与「结论」是正文摘录（不推断）；`accepted` 表示决策有效，不代表实施完成；`deferred` 不等于废止。

## 统计

- 合计 **50** 篇：`accepted` 44 篇、`deferred` 0 篇、其它 6 篇

## 索引表

| 编号 | 标题 | Status | 结论 |
|---|---|---|---|
| [0001](./0001-project-positioning-and-execution-scope.md) | 项目定位：纯仿真交付与研究主线 | accepted（2026-11-02） | **软著登记对象** = `src/` 下的包； **「平台搭建」交付物** = 本**仿真**平台（世界 + 车 + 无人机 + 协同栈），不是实物平台； **论文素材** = 本仓库仿真实验产物（`experiments/`），论文在本仓库内完成。 |
| [0002](./0002-docs-source-of-truth-and-reference-discipline.md) | 文档真源与引用纪律 | accepted（2026-11-17） | 不可变约束、坐标系、终态语义、接口语义 · [ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints) 代码 / 算法 / 架构 / 实现方案的裁决 · `docs/adr/` 工程规范（目录、命名、格式… |
| [0003](./0003-open-source-reference-absorption.md) | 开源参照项目：学习矩阵与边界 | accepted（2026-11-18；取代 2026-11-02 的 Nav2 范式吸收） | **Fast-Planner** · 快速飞行规划全家桶（RA-L 2019 / ICRA 2020） · B-spline 轨迹表示、拓扑路径、滚动时域重规划、地图管理 **EGO-Planner** · ESDF-free 梯度局部规划器（RA-L 2021） · 无 ESDF 的碰撞代价、梯… |
| [0004](./0004-ground-control-rl-primary-and-nav2-safety.md) | 地面控制栈：RL 主控、安全层与共享控制库 | accepted（2026-11-02；安全层部分由 [ADR-0045](0045-ground-safety-layer-self-owned.md#top) 取代） | **RL 主控**：RL 直接输出 `cmd_vel`，经自研安全层（`agc_ground` 的 20 Hz 判定节点，[ADR-0045](0045-ground-safety-layer-self-owned.md#top)）收敛到唯一执行口 `/agc/ground/cmd_vel`。链路… |
| [0005](./0005-px4-toolchain-and-link.md) | PX4 工具链：uXRCE-DDS 链路、本体依赖与 pin 清单 | accepted（2026-11-02） | 空中链路以 Micro-XRCE-DDS Agent + `px4_msgs`（`release/1.15`，与固件 v1.15.4 同版）直连 PX4 uORB，**弃用 MAVROS / MAVLink 中间层**。节点自行处理 uORB 语义：微秒时间戳、NED/FRD 与 ENU 的换算、… |
| [0006](./0006-experiment-artifacts-and-evidence-discipline.md) | 实验产物、证据与收录标准 | accepted（2026-11-02） | 所有实验产物只落 `experiments/`，按 campaign → run 两层组织： |
| [0007](./0007-scene-geometry-single-source-and-layout.md) | 场景几何单一真源、布局范式与物理驱动 | accepted（2026-11-02）；部分 superseded by [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top) | `agc_car` 重设为差速两驱动轮 + 2 caster，挂 `gz::sim::systems::DiffDrive`；`wheel_separation` / `wheel_radius` / `max_wheel_torque` / `max_wheel_accel` 落 `agc_si… |
| [0008](./0008-air-trajectory-and-tracking-calibration.md) | 空中轨迹与跟踪参数标定 | accepted（2026-11-02） | **「8 字」改为真八字（Gerono）**：`x = cx + rx·sinθ`、`y = cy + ry·sinθ·cosθ`（自交成 ∞），`rx=15`、`ry=9`、 `h=2.5 m`；**全程恒速 `v=2.0 m/s`**（弧长参数化，无加减速）；**删去「角速度 0.1」**。… |
| [0009](./0009-perception-truth-derived-and-vision-path.md) | 感知口径：真值派生与能力边界 | accepted（2026-11-02） | 通道模型对**世界真值**加：丢包 / 突发丢失 / 几何门控（量程 + FOV）/ 遮挡 / 高斯噪声与偏置，并给出已标定 `confidence` 与观测序号。通道定义与噪声模型由单一参数注入，节点不得覆写。 **不做**真实视觉 / 雷达检测算法；感知**不**消费点云（点云属地面 cost… |
| [0010](./0010-safety-thresholds-and-failsafe.md) | 安全阈值、末端失效停车与安全屏障 | accepted（2026-11-02） | 契约硬约束 [hc-2](0020-package-boundaries-and-runtime-topology.md#hc-2) 保留的是**顺序不变量** `紧急 < 碰撞 < 安全`；三档**绝对值**由地面安全层按实测动力学标定，属契约真源的可标定量。文档 / 报告只引用**现行值**。 |
| [0011](./0011-interception-and-fire-control.md) | 拦截口径与火控：发射式网、交战门与在飞生命周期 | accepted（2026-11-02） | **物理捕获**：以发射式网的物理模型判定，终态 `INTERCEPT_CONFIRMED` + `reason_code = CAPTURE_NET`。 **电子干扰**：**行为级等价**——对入侵者强制返航 / 降落 / 悬停，或用「停发 Offboard 指令」触发飞控自身的 offboa… |
| [0012](./0012-spawn-clearance-and-reset-transaction.md) | 出生净空与场景复位事务 | accepted（2026-11-02） | 拆为两条**独立**语义： |
| [0013](./0013-ground-planning-path-contract.md) | 地面规划：基线路径、重规划策略与外部规划器契约 | accepted（2026-11-02） | 每次**成功**规划记录绑定三元组，仅在绑定仍有效时继续使用既有路径：**目标身份**（规划时刻 goal，`last_plan_goal_`； 当前 goal 位移 > `replan_displacement_m` → 目标变）、**地图签名**（`last_plan_map_sig_`，见… |
| [0014](./0014-task-fsm-and-scenario-transaction.md) | 任务 FSM、起始事务与终态锁存 | accepted（2026-11-02） | 主执行器改**多线程**；起始与中止服务放专用互斥回调组，服务回调可在本线程阻塞等复位，订阅留在默认组、由其它线程持续刷新。起始与中止同组互斥，避免并发重入；复位服务与启动定时器另置**独立互斥回调组**，使事务回调内的有界阻塞（静止观察 / 读回等待）期间真值 / 里程计缓存仍能刷新。 |
| [0015](./0015-jam-authorization-and-confirmation.md) | 干扰：单一授权、真实确认与因子分离 | accepted（2026-11-02） | **授权**：仅当「命令合法」**且**「作用包络**新鲜**」才产出**已校验授权事件**（发布到 `/agc/task/jam_state`）并发送强制模式命令；未知命令 / 包络外 / 包络过期（未就绪）一律**不产出事件**。 **包络新鲜度**：参数 `envelope_max_age_… |
| [0016](./0016-episode-window-and-sample-validity.md) | episode 窗口统计与有效样本掩码 | accepted（2026-11-02） | 以 task 进入 / 离开 **active**（`AIR_SEARCH` / `TARGET_ACQUIRED` / `GROUND_APPROACH`）为事件边界： |
| [0017](./0017-time-budget-and-clock-sources.md) | 时间预算口径与时钟/源时刻 | accepted（2026-11-02） | `mission_sim_budget` · 仿真时钟（当前 − 起始） · 任务层 · `t_max_s`（单一注入） · **任务预算**：episode 任务超时判据（超时算失败） `episode_wall_watchdog` · 单调墙钟 · 跑批器 · `--wall-watchdog… |
| [0018](./0018-acceptance-and-coverage-matrix.md) | 验收判定与整链覆盖矩阵 | accepted（2026-11-02） | `classify_acceptance_layers(result)` 输出三层布尔： |
| [0019](./0019-lifecycle-and-startup-robustness.md) | 生命周期可重建与启动健壮性 | accepted（2026-11-02） | 基类提供 `declare_param_idempotent<T>(name, default)`：`has_parameter` 先判，已声明则直接读取。被管空中节点（`px4_adapter / takeoff_controller / trajectory_tracker / standof… |
| [0020](./0020-package-boundaries-and-runtime-topology.md) | 包边界、语言选型与运行拓扑 | accepted（2026-11-02） | **C++（`ament_cmake`）**：性能 / 实时敏感域—— 空中链路（高频 uORB）、感知融合（高频点云 / 图像）、 地面安全层（硬约束的实时逃逸能力）。理由：低延迟、可控内存、无 GIL、可给实时保证。 **Python（`ament_python`）**：RL 与工具脚本——… |
| [0021](./0021-gui-headless-equivalence.md) | GUI/headless 等价、确定性探针与平台冻结 | accepted（2026-11-02；等价门 deferred，见 (j)） | 最小平台产出「语义正确、可复现、可被训练的环境 + 一致的 train / eval 协议」，验收锚 = 同 seed 可复现 / 指标齐全。**RL 算法、网络、奖励、训练步数、论文问题不在入口出口内**（属 [ADR-0022](0022-research-propositions-and-d… |
| [0022](./0022-research-propositions-and-decision-rule.md) | 科研命题、度量口径与判定规则 | accepted（2026-11-02） | **P1 协同收益（主线）** · **协同程度 α** = {空地协同策略, 非协同（地面单体 / 空中固定航迹）} · 同传感权限 / 速度约束 / 安全层 / 终态 **P2 RL 职责分层（副线）** · **职责分层 β** = {臂 A: c2（RL 直接出 `cmd_vel`）, 臂… |
| [0023](./0023-adjudication-record-and-exit.md) | 裁定记录与出口闭合 | superseded by ADR-0022（2026-11-18） | 原结论由 [ADR-0022](0022-research-propositions-and-decision-rule.md#top)(m) 取代；历史过程不再保留。 |
| [0024](./0024-multi-worker-isolation.md) | 多 worker 隔离与扩容准入 | accepted（2026-11-02） | 约束 4 封死了"按 domain 隔离"的常规做法；独立 netns 下每 worker 拥有独立 loopback，于是所有 worker 可**统一使用 `ROS_DOMAIN_ID=0`**（规避非 0 域缺陷）、DDS 发现（`LOCALHOST`）天然不出 netns、PX4 MAVL… |
| [0025](./0025-publishing-boundary-and-retirement.md) | 发布边界：公开仓库只含源码与文档 | accepted（2026-11-02） | `src/`、`scripts/`、`docs/`、`.agents/`、`.coordination/`（规则与当前交接状态）、`GLOSSARY.md`、`AGENTS.md`、`toolchain/README.md`、模型资产（如 `wheel.stl`）。 |
| [0026](./0026-leader-worker-collaboration-and-batch-authorization.md) | 协作机制：同进程双模型分工与批次授权 | accepted（2026-11-02） | Leader · 讨论、诊断、裁定、派工、**独立验收** · 创建 Worker，之后 `send_message` 复用 Worker · 实施、构建、实验、如实回报 · 回报时通知 Leader 审查 |
| [0027](./0027-uxrce-startup-reproducibility.md) | uXRCE 启动可复现性：预热、错峰与种子协议 | accepted（2026-11-02） | 本篇只覆盖**启动可复现性**：进程清场、PX4 启动错峰、可选 warmup、空中就绪门、seed 派生与注入。 它**不**改变估计 odom 契约、**不**替代正式测量门、**不**宣称整链确定性。per-instance seed 派生 只适用于full 组合；standalone `a… |
| [0028](./0028-dds-discovery-range-and-transport.md) | DDS 发现范围与传输：按 `lo` 能力探测，禁止写死 `LOCALHOST` | accepted（2026-11-04） | DDS 发现范围与传输的**唯一决定点**是 `scripts/demo/dds_transport.py`。 禁止在任何其它位置写死 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。 |
| [0029](./0029-continuous-validation-layers.md) | 持续验证：三个回归入口与「负例加严」判定 | accepted（2026-11-04） | `scripts/run/run_smoke.py` · 离线冒烟 9 组 · 每次提交 · 否 · ~45 s `scripts/run/run_full_regression.py` · `full` 整链 3 场景 · 定时 · 是 · ~240 s `scripts/run/run_reg… |
| [0030](./0030-nadir-camera-capability.md) | 机载正下视（nadir）相机能力 | superseded by ADR-0035（2026-11-18） | 原结论由 [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)(r) 取代；相机几何与分辨率以该篇为准。 |
| [0031](./0031-target-motion-and-speed-regime.md) | 目标无人机运动规则与三主体速度体制 | accepted（2026-11-04） | 真值链路 10 Hz、延迟 0.2 s、丢包 0.1、位置噪声、**无几何门控** · 目标指示不分远近 站距跟随：安全带 `8.0 / 11.2`、滞回 1.0 ⇒ 停止点 **10.2 m**；步长上限 @20 Hz ⇒ **2.0 m/s** 水平上限 · 己方机速度由安全层几何定死 网弹道… |
| [0034](./0034-paper-direction-resume-and-doc-isolation.md) | 论文方向解禁与私人文档隔离 | accepted（2026-11-07） | 论文方向**正式立项**，可作为任务链的合法来源。 解禁**不等于**放行任意源码改造：每次改造仍按 [任务计划规则](../plan/README.md#plan-index) 单独立项，并遵守[路线分支治理](../conventions/路线分支治理.md#rule)与[契约真源](0020… |
| [0035](./0035-perception-map-representation-and-unknown-policy.md) | 感知地图表示、相机口径与未知空间策略 | accepted（2026-11-09；证据层分辨率由 [ADR-0040](0040-perception-multi-resolution-evidence-and-planning-layers.md#top) 修订） | RViz 直接显示 `/agc/map` 栅格：`agc_demo.rviz` 的 `Map` 设为 `Enabled: true`、Alpha 0.85；框层函数、`/agc/map/obstacles` 话题与配套渲染代码删除。 **不保留**「只发不画」的僵尸话题，也不保留复活参数入口。 理… |
| [0036](./0036-dense-obstacle-map-and-per-map-spawn.md) | 高密度障碍图与出生位按地图派生 | superseded by ADR-0037（2026-11-18） | 原结论由 [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top) 取代；本篇不再保留正文。 |
| [0037](./0037-dense-map-random-layout-and-plain-ground.md) | `dense_map`：能力图定位、随机布局、间距与出生位派生 | accepted（2026-11-10） | `src/agc_sim/config/maps/dense_map.yaml` 在 `world_map.MAP_GEOMETRY_FILES` 登记。用途是承载高密度规划实验、压测安全层在密排小件下的行为。**演示主地图仍是 `yard`**，`s04` 的终态基线不动。 |
| [0038](./0038-startup-readiness-gates.md) | 启动就绪门：以可观测判据替代固定秒数 | accepted（2026-11-10） | 每个启动阶段必须能回答"它凭什么算就绪"，且答案是**可以查询的事实**，不是"过了 N 秒"。 允许的事实只有五类： |
| [0039](./0039-occupied-evidence-lifecycle-and-support-gates.md) | 占据证据的生命周期、空间支持与遮挡置信度 | accepted（2026-11-10） | `LogOddsParams::occupied_expire_frames`（`occupied_expire_s`，按实测帧率换算）： 某格进入 occupied 后，若连续超过该时长**没有被任何正向 hit**，则按 `p_decay` 逐步削弱， 降到 `occupied_exit_th… |
| [0040](./0040-perception-multi-resolution-evidence-and-planning-layers.md) | 感知地图的多分辨率表示：证据层与规划层分离 | accepted（2026-11-10） | `perception_resolution`（默认 0.25 m）是证据累积与 carving 的分辨率； `/agc/map` 的 `resolution`（0.5 m）是**规划消费格式**，由证据层派生。 |
| [0041](./0041-geometry-metadata-instances-and-risk-map.md) | 几何层元数据、障碍实例层与规划风险图 | accepted（2026-11-10） | `ObstacleFootprintArray` 增两个**并行数组**（与 `points` 等长）： |
| [0042](./0042-point-uncertainty-arbitrary-resolution-and-reachability.md) | 逐点不确定度、任意分辨率派生、逐格元数据与栅格可达率 | accepted（2026-11-11） | `ObstacleFootprintArray` 增**四条并行数组**（与 `points` 等长）：`point_cov_xx` / `point_cov_xy` / `point_cov_yy` / `point_view_cos`。 |
| [0043](./0043-instance-drift-percentile-and-stability-criteria.md) | 稳定性主判据的分位数选择：p50 而非 p90 | accepted（2026-11-11） | `instance_drift` 主判据从 **p90 ≤ 0.25 m** 改为 **p50 ≤ 0.15 m**；p90 保留为**诊断**（不进 verdict），与 `delta_p99` 同样处理。 |
| [0044](./0044-dense-map-second-gap-widening.md) | `dense_map` 间距第二轮加宽 | superseded by ADR-0037（2026-11-18） | 原结论由 [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top) 取代；本篇不再保留正文。 |
| [0045](./0045-ground-safety-layer-self-owned.md) | 地面安全层自研：输入契约、判定模型与失效语义 | accepted（2026-11-13） | 输入契约固定为**五项必需 + 一项可选**，缺一即零速： |
| [0046](./0046-lateral-escape-capability-narrowing.md) | 地面横向逃逸能力裁定 | superseded by ADR-0045（2026-11-18） | 原结论由 [ADR-0045](0045-ground-safety-layer-self-owned.md#top)(j) 取代；本篇不再保留正文。 |
| [0047](./0047-directional-safety-tier-semantics.md) | 地面安全层的**方向化**定档：`d_collision` 保留数值，取消"圆形禁行区"语义 | accepted（2026-11-13） | 新增 `d_corridor_m`：**只量**「沿当前运动方向、车体宽度带内（`\|横向偏移\| ≤ 半车宽 + 栅格量化余量`）」的纵向间隙。 |
| [0048](./0048-ground-hybrid-astar-se2-planner.md) | 地面全局路径规划：Hybrid A* on SE(2) 的四阶段链、双阻挡集与双判据重规划 | accepted（2026-11-14） | `hybrid_astar_se2_planner`（节点名 / 可执行名 / `ground.yaml` 参数段名三者一致）。 |
| [0049](./0049-sparse-map-and-dense-map-negative-control.md) | 地图几何的两极：`sparse_map` 作可通行正例，`dense_map` 作几何不可行负例 | accepted（2026-11-14） | 它的价值不是"证明车能过"，而是： |
| [0050](./0050-adr-self-contained-and-proposal-rights.md) | ADR 写作与提案权：自足、单状态与规范边界 | accepted（2026-11-17） | 读者只打开一篇 ADR 就应能回答：选了什么、为什么、关键数值与口径、边界（不做什么）、代码落在哪里。 |
| [0051](./0051-experiment-naming-and-retention.md) | 实验命名与收录标准 | superseded by ADR-0006（2026-11-18） | 原结论由 [ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top) 取代；本篇不再保留正文。 |
| [0052](./0052-script-single-tree-and-base-lib.md) | 脚本单树与基础库 | accepted（2026-11-17） | 仓库级可执行脚本与核查**全部**放在 `scripts/` 下；根 `tests/`、`scripts/tests/` 取消；`scripts/research/`、`scripts/archive/` 不设。各包自带测试留在 `src/<pkg>/test/`。 |

## 相关

- 文档分层、当前态与引用纪律：[ADR-0002](./0002-docs-source-of-truth-and-reference-discipline.md#top)
- ADR 写法、取代压缩与提案权：[ADR-0050](./0050-adr-self-contained-and-proposal-rights.md#top)
- 新增 ADR 的模板：[`.agents/skills/domain-modeling/ADR-FORMAT.md`](../../.agents/skills/domain-modeling/ADR-FORMAT.md)
