<a id="top"></a>
# 包边界、语言选型与运行拓扑

> **结论**：机队扩展须保留默认接口和地面唯一执行口；冻结 9 消息 ABI，版本化扩展另行校验。语言按域固定、依赖分层、导出承诺等于安装产物；`main.launch.py` 统一编排。DDS 优先使用 rootless 隔离，宿主回退由 `lo` 能力决定。

## Status

accepted（2026-11-02）

## 决策

### (a) 语言选型与包依赖分层
- **C++（`ament_cmake`）**：性能/实时敏感域（空中链路、感知融合、地面安全与规划）；**Python（`ament_python`）**：RL 与工具脚本。
- **依赖按四类分层**（禁止环形依赖与业务库互链）：① 跨域接口统一经 `agc_msgs`；② 仅 `agc_control` 为共享库；控制插件供空中与地面共享，任务、感知与仿真仅复用其接口型头文件工具，内部业务库（如 `agc_air_lib`）不对外导出；③ 编排包（如 `agc_task`）对所起进程包声明 `<exec_depend>` 而不链接其库；④ 第三方依赖按原样接入。

### (b) 单一参数化入口与就绪门
- 顶层唯一入口为 `src/agc_task/launch/main.launch.py`（`backend` ∈ `lightweight | full`），配置解析与能力表（`BACKENDS`）单一真源在 `composition.py`；manifest 与报告的入口身份恒为 `main.launch.py`。演示与评估脚本从同一份解析后的启动输入生成命令和运行记录，并共用进程作用域策略；入口仍分别负责业务判据，继承作用域的子运行不得回收整个父作用域。
- 启动依赖全部由事件/可查询就绪门驱动（[ADR-0038](0038-startup-readiness-gates.md#top)），固定秒数只作超时上界。

### (c) 命名空间、坐标系与唯一执行口
<a id="namespace"></a>
- 协同层命名空间 `/agc/`；世界基准 `agc_world`（ENU：+x 东、+y 北、+z 上）；默认机体系 `drone/base_link`、`car/base_link`，**禁止裸 `base_link`**。

<a id="fleet"></a>
- **机队身份与拓扑**：兼容配置的实体 ID 为 `own_uav`、`car`、`target`；ID 不改变默认 ROS 接口和坐标树。`fleet_spec` 声明实体身份，`spawn_layout` 单独描述出生位。显式轻量拓扑只接纳一个只读空中观测者、一个静态目标和一辆车。观测者仅提供 `/agc/air/<id>/odom`、`/agc/air/<id>/status` 与 `agc_world → <id>/base_link`，不接入主任务执行口或地图证据源。当前不接纳同一拓扑的第三个空中实体（含只读观测者）；未触发独立的规模化验证时不引入 Zenoh，也不按实体数自动切换传输。

<a id="execution-port"></a>
- **地面唯一执行口**：`/agc/ground/cmd_vel`（车体系 `TwistStamped`），仅地面安全层发布、仅地面执行中继写入仿真话题；车体位姿由物理引擎产生（唯一例外为受状态门控的场景复位，见 [ADR-0014](0014-task-fsm-and-scenario-transaction.md#top)）。
- **己方空中执行口**：`takeoff_controller` 独占 PX4 的控制模式、设定点和飞行命令发布器。跟踪器负责参考及安全修正，不直接写 PX4；仅持有当前许可且新鲜的跟踪指令才可转发，跟踪指令中断时停止发送，由 PX4 执行失效保护。复位和交接见 [ADR-0038](0038-startup-readiness-gates.md#lifecycle-rebuild)。

### (d) 参数入口与冻结消息 ABI
<a id="params"></a>
- Launch 单一注入、节点不得覆写：`/agc/target/source`（恒为 `gt_adapter`，见 [ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)）、`/agc/obstacles/source`、`/agc/air/takeoff_altitude_m`、`/agc/air/follow/*`、`/agc/scenario/dynamic_obstacles`、`/agc/world_file`、`/agc/log/seed`。

<a id="messages"></a>
- `agc_msgs` 核心 9 消息字段与顺序冻结：`AgcTaskState`、`AirObservationArray`、`ObstacleObservation`、`ObstacleTrack`、`ObstacleTrackArray`、`SensorObservation`、`TargetObservation`、`TargetTrack`、`TargetTrackArray`。
- **版本化扩展**不修改冻结核心。消息生产者填入本类型的 `VERSION`，控制与判定消费者先校验 `schema_version`，再读载荷或 epoch；未知导航或地图证据版本使既有输入失效，不沿用缓存放行。升级时保留旧版本 golden，新增对应版本快照。`./run_demo.sh test --only messages` 离线校验消息契约，`--only deps` 检查直接依赖声明与包边界。
- **跨运行版本**独立于 ROS 消息 ABI：RL checkpoint 加载时校验观测版本、动作版本与动作映射，只兼容已知的旧元数据；旧观测回放须显式选用旧版本。运行摘要由生产者写入整数 `schema_version`，现行自动化读取器拒绝缺版或未知版本；归档对比可显式读取两份同为无版本的历史摘要，不混比新旧，也不改写历史记录。地面安全回放使用生产纯核，复用每拍有效输入、紧凑激光帧、部署参数和观测到的预算耗时。
- 感知发布带观测时效及自车遮挡证据的几何快照。地面 `ground_costmap` 派生车体米制风险，并在导航快照内提供风险图、源状态、有效标志和起步豁免。规划器及安全层消费同一快照。Nav2 对照链与 RViz 使用 `/agc/map` 风险图，细分辨率证据保留给诊断及感知质量评价。

<a id="empty-array-semantics"></a>
- **空数组语义**：`TargetTrackArray` 空数组表示「本拍无新观测」而非目标消失；消费者须保持上一有效航迹，由年龄判定过期冻结。

### (e) 硬约束（不可违反，逐条复验）
<a id="hard-constraints"></a>

[世界基准与机体系命名](#namespace)、[地面唯一执行口](#execution-port)同为硬约束；增加实体、命名空间或算法版本不增加地面执行口，也不授予绕过安全层的写权限。

<a id="hc-1"></a>
1. 主任务场景己方机参考必须由任务/感知驱动（`tracking` / `hold`），不得回落预设轨迹（[飞行高度分层 #no-fixed-trajectory](../../src/agc_air/README.md#no-fixed-trajectory)）。
<a id="hc-2"></a>
2. 距离阈值顺序不变量：`紧急 < 碰撞 < 安全`；绝对值为可标定量，现行值见 `ground.yaml`（[ADR-0010](0010-safety-thresholds-and-failsafe.md#top) / [ADR-0045](0045-ground-safety-layer-self-owned.md#top)）。
<a id="hc-3"></a>
3. 定性关键验收使用 GUI 并留证；规模统计允许 headless，须经 GUI ↔ headless 等价核验并如实标注模式（[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)）。
<a id="hc-4"></a>
4. 训练与评估成功口径统一：**超时一律算失败**，仅显式完成算成功。
<a id="hc-5"></a>
5. 每个 episode 起始必须将轨迹相位复位到 `t=0`。
<a id="hc-6"></a>
6. 安全滤波器参数须基于真实逃逸能力标定。
<a id="hc-7"></a>
7. 场景生成保证出生净空 ≥ 可标定下限（[ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)）；episode 复位最多重试 3 次且不占 episode 预算，启动初始复位独立记账（[ADR-0038](0038-startup-readiness-gates.md#reset)）。
<a id="hc-8"></a>
8. 状态机终态为「抵近并持续跟踪」，`SUCCESS` 只表示跟踪达成。
<a id="hc-9"></a>
9. 评估报告须含 `shield_infeasible_rate` 与 `reset_failure_rate`。
<a id="hc-10"></a>
10. 无人机对目标跟踪常开，保持安全间距不丢失目标；要求目标新鲜（`ref_max_age_s=0.5`）且 `confidence≥0.5`，过期即冻结；同时负责自身避障。

### (f) 不可回退的门控、DDS 传输与多 worker 隔离
<a id="lessons"></a>
- **两条运行门控**：`/agc/task/start` 必须先 reset 再校验 odom；写位姿必须受 `/agc/task/state` 运行期门控。

<a id="dds-discovery"></a>
<a id="guard"></a>
- **DDS 传输与发现单一真源**：独立无头 full 运行优先使用私有网络与 `/dev/shm`，在隔离成功且无显式覆盖时选 Discovery Server。交互演示的宿主回退使用本次专用的回环 Discovery Server（仅 UDPv4）与 Gazebo partition，不接入共享发现域。其余宿主传输由 `scripts/demo/dds_transport.py` 读 `/sys/class/net/lo/flags`（有 `IFF_MULTICAST` 用 `LOCALHOST` + 默认传输；无/未知用 `SUBNET` + `FASTDDS_BUILTIN_TRANSPORTS=SHM` 与 16 MB SHM XML；支持 `AGC_DDS_TRANSPORT_POLICY=discovery-server` 启用本地 FastDDS Discovery Server + 16 MB SHM + `127.0.0.1` UDPv4 白名单 + `px4_participant` 专配，由 `main.launch.py` 直接托管 `fast-discovery-server` 并联动 PX4 `UXRCE_DDS_PTCFG=2` 与 `MicroXRCEAgent -r`）。全仓**禁止写死** `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`，由 `check_dds_contract.py` 守卫。

<a id="multi-worker"></a>
- **双步进运行模式与同步锁步**：顶层入口 `main.launch.py` 与 `world_bringup.launch.py` 统一暴露 `step_mode`（`realtime` 默认连续实时 | `lockstep_sync` 同步锁步加速）、`sim_rtf` 与 `start_paused`；`lockstep_sync` 下由 `agc_sim/sim_step_controller` 暴露 `agc_msgs/srv/SimStep`（独立于冻结 9 消息 ABI），直连 gz-transport `/world/agc_world/control` 推进精确整数物理步并等待 odom、激光与安全状态；full 地面管线还检查当前世代的有效导航地图。地图新鲜度按仿真钟核验，不要求低频地图每个短步都重发。`GroundAgcEnv`（`agc_rl/env.py` + `agc_rl/lockstep.py`）在 `reset()` 放行启动/起飞并于进入活跃控制后接管暂停步进；己方与目标双 PX4 SITL 均经 `ENABLE_LOCKSTEP_SCHEDULER` + `UXRCE_DDS_SYNCT=0` 跟随仿真时钟且不依赖 `px4-ros2-interface-lib`，支持暂停冻结与同步 `multi_step` 推进。
- **多 worker 隔离与故障域组件化（全量 A/B 与 P/B 准入压测待独立运行）**：支持三档隔离：`scripts/tools/worker_isolation.py`（`unshare -Urnm` 独立 user+net+mount ns + 私有 tmpfs `/dev/shm` 与 `/tmp` + 共享 PX4 build 只读 bind-mount）、容器化多实例（`docker/worker.Dockerfile` + `docker/compose.workers.yaml`，独立 `/dev/shm`、子网与 `:ro` PX4 挂载），以及受限宿主回退（每 worker 独立 FastDDS Discovery Server 端口 + loopback UDPv4-only + `GZ_PARTITION`）。统一 `ROS_DOMAIN_ID=0`（隔离 `/dev/shm` 时保持 16 MB FastDDS SHM 零拷贝），按 `AGC_WORKER_ID` 独立分配 `agent0/1` 端口、Discovery Server 端口、PX4 可写运行根（含 `cwd` 隔离与 `px4_writable_isolation.json` 共享目录 sha256 零污染审计）及清场归属，禁止自动删除宿主 `/dev/shm/fastrtps_*`。运行拓扑按故障域组件化：`agc_perception_container`（`component_container_mt`、`use_intra_process_comms=true`）承载 `ros_gz_bridge::RosGzBridge` 与感知组件，`agc_air_container`（单线程 `component_container`）承载 4 个空中受管节点；`ground_drive_relay`、`ground_safety_filter`、`task_manager`、`run_logger`、`set_pose_bridge` 严格保持独立进程以保证故障隔离。准入由 `scripts/tools/multi_worker_admission.py` 对齐 `src/agc_rl/config/multi_worker_admission.yaml` 预声明判据裁决。

- **采样与批处理的隔离边界**：宿主进程先建立拥有独立标识的用户 cgroup scope，再进入 worker 网络与挂载命名空间。`taskset` 只绑定 CPU，不提供内存护栏，不能替代准入。Gymnasium 用 `spawn` 和同一 ROS/Gazebo 运行图；`rl_external` 独占地面原始命令源，仍经过强制执行的安全滤波器，不是验收配置。批量任务逐回合冷启动，续跑只回收能确认退出的任务；不共享 PX4 启动状态，不用重试掩盖失败。`--reuse-launch > 1` 在启动前拒绝：现有场景复位不重置完整的物理、飞行估计与地面控制状态，不具备可证明的跨回合隔离。

- **桥接故障隔离**：默认共享桥保持不变。`full` 可用 `split_control_bridge:=true` 做非验收对照：`agc_control_bridge_container` 承载时钟、原始 odom、执行意图、接触遥测，以及控制 odom 适配器及其真值源 `gt_bypass`；深度、点云和扫描桥仍留在感知容器，避免把高带宽数据移到进程间。这样可以分别观察感知中断和仿真时钟停滞；不改变地图失效时的安全判定和地面执行口。旧选项 `isolate_gz_bridge:=true` 仍可把完整话题桥移出感知容器，两档互斥。单对 [full headless 故障对照](../../experiments/bridge-fault-domains/README.md#top) 中，拆分后感知容器退出仍有推进的 ROS 时钟和有效 odom，安全层先归零、后报告地图超龄；不能把第一次归零归因于 `MAP_STALE`。实验档不承诺性能等价、容量或进程自动恢复。
- 容器中的 `/clock` 由同一容器内的专用桥组件经 DDS 发布。Gazebo 暂停时仍会发送时钟，原生接收线程在 ROS 关闭时可触发进程内发布的 GuardCondition 退出竞态。深度、点云和扫描保留进程内传递。

## 不做什么

- **不**允许包间业务库互链、不将 `agc_air_lib` 升格公共库、不引入 `bt_navigator` 或第二地面命令者。
- **不**在 `launch` 内写阻塞等待（就绪判定放独立子进程）。
- **不**改冻结 9 消息 ABI、唯一执行口语义或上述 10 条硬约束。

## Consequences

- **正面**：包依赖、运行拓扑、接口契约与硬护栏收敛为单一可审计真源；DDS 静默零送达由静态门禁防复发。
- **证据范围**：[机队配置测试](../../src/agc_task/test/test_fleet_config.py)核对身份、资源分配、出生位透传和观测者启动组合；不替代 Gazebo/DDS/GUI 整链验收。多 worker 并行扩容须同时通过 A/B、P/B、共享 PX4 零写入与宿主 SHM 清洁门；目前未准入，默认单 worker。冻结协议的场景与采集契约不能由当前实现满足，须重新预声明等价口径与安全基线，不得用新字段冒充旧证据。

## 代码位置

- 包清单与依赖：`src/*/package.xml`、`src/*/CMakeLists.txt`、`scripts/tools/dep_audit.py`
- 统一入口与能力表：[`main.launch.py`](../../src/agc_task/launch/main.launch.py)、[`composition.py`](../../src/agc_task/agc_task/composition.py)；机队身份与准入：[`scene_loader.py`](../../src/agc_task/agc_task/scene_loader.py)。
- 接口与配置：`src/agc_msgs/`、`src/agc_task/config/base.yaml`、`src/agc_rl/config/multi_worker_admission.yaml`
- DDS 传输、隔离与守卫：`scripts/demo/dds_transport.py`、`scripts/tools/worker_isolation.py`、`scripts/tools/multi_worker_admission.py`、`docker/worker.Dockerfile`、`docker/compose.workers.yaml`、`scripts/checks/check_dds_contract.py`、`scripts/checks/self/test_dds_transport.py`、`scripts/checks/self/test_worker_isolation.py`、`scripts/checks/self/test_step_mode_and_admission.py`、`scripts/checks/self/test_component_containers_and_discovery.py`
- 同步步进仿真：`src/agc_msgs/srv/SimStep.srv`、`src/agc_sim/include/agc_sim/step_controller_core.hpp`、`src/agc_sim/src/sim_step_controller.cpp`、`src/agc_sim/agc_sim/step_mode.py`、`src/agc_rl/agc_rl/lockstep.py`、`src/agc_rl/agc_rl/env.py`

## 参考

- [ADR-0004](0004-ground-control-stack-and-shared-control-lib.md#top)｜[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)｜[ADR-0021](0021-gui-headless-equivalence.md#top)｜[ADR-0038](0038-startup-readiness-gates.md#top)
- 规范：[包边界](../conventions/包边界.md)、[实验产物规范](../conventions/实验产物规范.md#top)、[整链排障速查](../conventions/整链排障速查.md#top)
- 并入：《DDS 发现范围与传输：按 `lo` 能力探测，禁止写死 `LOCALHOST`》
- 并入：《多 worker 隔离与扩容准入》
