<a id="top"></a>
# 包边界、语言选型与运行拓扑

> **结论**：语言按域固定、依赖按类别分层；导出承诺必须等于安装产物；入口统一为单一参数化入口 + 能力表；硬约束与两条门控不可回退。DDS 发现范围与传输由 `lo` 能力单点探测决定，禁止写死 `LOCALHOST`。 worker 隔离以 netns 而非 ROS 域承载，扩容准入按 active 窗口指标预声明判定。

## Status

accepted（2026-11-02）

## 背景

边界曾经说不清，是因为三件事被当成同一条规则：

1. **语言划分没有论证依据**——「节点包用 C++、RL / 工具用 Python」若只按惯例，就无法回答某域能不能换语言。
2. **依赖类别混成一条规则**——「`agc_msgs` 是唯一公共依赖、其余包不得互相依赖对方的库」照字面会**禁止必要的运行依赖**（如 `agc_task` 在 launch 里起各域包），或促使真实运行依赖被隐藏、未在 manifest 声明。
3. **多入口重复组装**——多个 launch 各自内联同一份场景配置解析，参数路径分叉、`backend` 未贯穿报告，启动依赖由绝对时间 `TimerAction` 承载 ⇒ 拓扑不是可审查实体。

三条的后果都是「边界守不住」：说不清，就拦不住。

## 决策

### (a) 语言按域固定
- **C++（`ament_cmake`）**：性能 / 实时敏感域—— 空中链路（高频 uORB）、感知融合（高频点云 / 图像）、
  地面安全层（硬约束的实时逃逸能力）。理由：低延迟、可控内存、无 GIL、可给实时保证。
- **Python（`ament_python`）**：RL 与工具脚本—— 依赖 PyTorch / Stable-Baselines 生态。
- **语言不构成接口耦合**：跨域通信只经 `agc_msgs`（topic / service / action），与实现语言无关。
- 若某域后续需换语言，须先复核本篇与其性能假设。

### (b) 依赖按类别分层
| 类别 | 规则 |
|---|---|
| ① 消息 / 接口 | 跨域一律经 `agc_msgs`（叶依赖） |
| ② 库链接 | 仅 `agc_control` 共享库允许被空中 / 地面两侧链接同一实现；除此禁止业务库互链 |
| ③ 运行组合 / launch | 编排者以 `exec_depend` 声明所起进程之包，**不**据此链接其实现库 |
| ④ 外部设备 / 第三方 | `px4_msgs` / uXRCE-DDS、Nav2、`ros_gz` / gz vendor |

**保留**：禁止环形依赖；禁止包间业务库互链。取证依据：同版本 Nav2 的 `nav2_bringup` 对仅被 launch
起进程的包（`navigation2` / `nav2_minimal_tb3_sim` / `ros_gz_sim` / `ros_gz_bridge`）用
`<exec_depend>` 而**不** `find_package` 链接其库，对编译期使用的库（`nav2_costmap_2d` / `nav2_util`）
用 `<depend>`—— 即 Nav2 自身已把「链接库」与「起进程」分开声明。

现状（`agc_task` 起各域 + 承载 PX4 驱动 / 链路中断注入、跨域合理使用 `nav_msgs` / `geometry_msgs`）在新
规则下**合规**，**不**迁包。

### (c) 内部库的公共性：承诺必须与安装产物一致
对照同版本 Nav2：公共库包 `nav2_util` / `nav2_costmap_2d` **同时** `ament_export_include_directories`
（`nav2_util` 另导出库目标 `nav2_util_core`）**与** `install(DIRECTORY include/ ...)`，导出 == 产物；
而纯 launch / config 包 `nav2_bringup` 的生成 CMake **无任何** `ament_cmake_export_*`。

本仓事实：`agc_air` 的 `agc_air_lib` 为 `STATIC`、仅本包节点 / 测试使用；`agc_air` 只
`install(TARGETS <node>)` + `install(DIRECTORY launch config)`、**不**安装 `include/`，却曾
`ament_export_include_directories(include)` + `ament_export_dependencies` + `$<INSTALL_INTERFACE:include>`
⇒ 生成的 extras 指向**不存在**的 `install/include`（下游 `find_package(agc_air)` 会报 "exports the
include directory … which doesn't exist" 警告），而全仓**无** `find_package(agc_air)` 消费者。

裁定：`agc_air_lib` 为**纯内部实现**，`agc_air` **不**对外承诺公共接口—— 移除上述导出与
`$<INSTALL_INTERFACE:include>`、不安装 `include/`（对齐「内部 / 仅 launch 包零导出」）。共享通用控制
继续以 `agc_control`（`INTERFACE` + 安装 `include/` + `ament_export_*`）为**唯一**公共库家
（见 [ADR-0004](0004-ground-control-stack-and-shared-control-lib.md#top)）。**未**为修 export 新建任何
跨域链接；将来某 helper 若需**真正公共**，须经包边界批准并**同时**安装头文件与正确导出。

### (d) 单一参数化入口与 backend 能力表
`agc_task` 顶层入口**统一为** `main.launch.py`（`backend` ∈ `lightweight` | `full`，默认 `lightweight`）；`skeleton.launch.py` 作为骨架基座被 `backend:=lightweight` include。共享配置解析抽取为单一真源
`composition.py`（`load_scene` / `carrier_entry` / `coverage_status` / `compose_params` /
`assertions` / `build_manifest` / `write_temp_params` / `write_manifest`），入口**不复述**解析逻辑；
约束类信息只引用不复述。

参数拼装**全部**归 `composition.py`（`merge_air_params` / `write_air_params` / `px4_paths` /
`require_toolchain` / `px4_cmd` / `seed_px4_run_root` / `spawn_args`），入口只做编排
（`_resolve` → `_compose_lightweight` / `_compose_full` → `_air_and_task_actions`）。两个 backend 的起法
与其报告字段集一致。

`BACKENDS` 能力表为每 backend 声明 `air_link` / `px4` / `target_source` / `required_nodes`（完整展开
节点）/ `supported_axes`；`not_carried` 状态由能力表**派生**（`entry.requires_air_link and not
BACKENDS[backend].air_link`），**不再**逐文件硬编码「轻量栈无空中链路」。

| backend | air_link / px4 | target_source | 支持轴 |
|---|---|---|---|
| `lightweight` | `false` / `false` | `gt_adapter` | 仅 `obstacle` / `outcome` |
| `full` | `true` / `true` | `gt_adapter` ⚠ | 全部 4 轴（含空中链路 4 节点与 `intruder_driver`） |

> **`target_source` 恒为 `gt_adapter`**（`air_fusion` 不参与运行，[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)）。
> `perception` 场景轴连同其节点、传感器通道文件与负例场景已整体删除，因此该轴在运行期**没有区分力**
> （台账见 [路线分支治理](../../docs/conventions/路线分支治理.md#rule)，覆盖矩阵见 [ADR-0018](0018-acceptance-and-coverage-matrix.md#top)）。

### (e) 入口名 == 报告身份
manifest 记 `launch='main.launch.py'` + 实际 `backend` + `nodes`（完整展开节点名）+ 生效参数（`scene` /
`seed` / `support_status` / `declared_axes` / `expected_terminal` / `expected_reason` / `carriers` /
`effective_params` / `assertions`）；runner / probe 报告的 `launch` 字段同步为 `main.launch.py`。
临时参数 / manifest 文件名含 backend 与唯一性（`w6_<backend>_<scene>_<seed>.yaml` /
`w6_<backend>_manifest_<scene>_<seed>.json`）。

### (f) 就绪依赖替代盲计时
`intruder_driver` 由 **`OnProcessStart(target_action=<入侵者 PX4 ExecuteProcess>)`** 事件驱动（其自身
已有就绪门控：无 odom 先 no-op），**移除** 35 s `TimerAction`。

> **所有启动依赖一律就绪门驱动**（[ADR-0038](0038-startup-readiness-gates.md#top)）：gz `create` 服务发现、
> `scene/info` 实体存在、世界时钟推进、`/agc/air/odom` 新鲜都是**可查询事实**，不再用固定秒数承载。
> 固定秒数此后只作**上界**（超时即显式失败）与**可选下限**（默认 0）。

### (g) 命名空间与坐标系

<a id="namespace"></a>

- 协同层统一命名空间 `/agc/`。
- **坐标系基准**：`agc_world`（Gazebo world，ENU：+x 东、+y 北、+z 上；位置 m、速度 m/s、角度 rad）为唯一基准。
- **机体系命名固定**：`drone/base_link`、`car/base_link`，**禁止裸 `base_link`**。
  > PX4 SITL 会一次性发布 `map` / `odom` / `base_link_frd` 等静态帧；协同层不发布裸 `base_link`。
- 含 Header 的协同位置/速度/地图/路径/状态消息 `frame_id=world` 或 Gazebo `world`；
  `/agc/ground/cmd_vel` 用车体系 `TwistStamped`。

### (h) 唯一执行口

<a id="execution-port"></a>

- **地面唯一执行口**：`/agc/ground/cmd_vel`；**唯一**命令车体运动的通道为地面执行中继
  （原 `ground_drive_adapter`），任何其它节点**不得**命令车体运动。车体位姿由 GZ Sim 物理引擎产生；
  **唯一例外**为场景复位的位姿写入（受运行期门控，见 [ADR-0014](0014-task-fsm-and-scenario-transaction.md#top)）。
- **空中控制权**：起飞阶段归起飞控制器（原 `drone_launch_controller`）；`release_control` 后由
  LQR 轨迹跟踪节点接管（见 [ADR-0010](0010-safety-thresholds-and-failsafe.md#top) (h) 的控制许可）。

### (i) 参数入口

<a id="params"></a>

由 launch **单一设置**，节点**不得覆写**：

`/agc/target/source`、`/agc/obstacles/source`、`/agc/air/takeoff_altitude_m`、`/agc/air/follow/*`、
`/agc/scenario/dynamic_obstacles`、`/agc/world_file`、`/agc/log/seed`

> `/agc/perception/sensors_file` **不存在**：`perception` 场景轴已取消，其 4 个通道变体无消费者，已整体删除
> （[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)）。量程 R=30.0 的推导登记在 `air.yaml`
> 的 `standoff_follower` 注释与[飞行高度规范 K1](../conventions/飞行高度分层与按地图定高.md#where)。

目标源选择（`/agc/target/source`）：`/agc/targets` 的**唯一发布者**恒为 `gt_adapter`，详见
[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)。

### (j) 消息与服务

<a id="messages"></a>

协同层消息（`agc_msgs`）共 9 个，**字段与顺序不得变更**：

`AgcTaskState`、`AirObservationArray`、`ObstacleObservation`、`ObstacleTrack`、`ObstacleTrackArray`、
`SensorObservation`、`TargetObservation`、`TargetTrack`、`TargetTrackArray`

> **接口语义不得变更**；其余包的消息 / 服务清单以各包 `msg/` `srv/` 目录为准。

<a id="empty-array-semantics"></a>

**数组消息的空数组语义**：`TargetTrackArray` 的空数组 = 「本拍无新观测」，不是「目标消失」。
消费者（`standoff_follower` / `trajectory_tracker` / `task_manager` / `capture_adjudicator`）
**SHALL** 保持上一有效航迹不动，由**年龄**判定失效——即硬约束「过期即冻结」（见 (k) 第 10 条）。
判定口径与四个消费者的误判后果见 (i)。

### (k) 硬约束（逐条复验）

<a id="hard-constraints"></a>

<a id="hc-1"></a>
1. 反无人机场景的己方机参考**必须由任务 / 感知驱动**（`tracking` / `hold`），**不得**回落到任何预设轨迹（`base`）；预设轨迹只用于流程验证 / 回归场景（[飞行高度分层 #no-fixed-trajectory](../conventions/飞行高度分层与按地图定高.md#no-fixed-trajectory)）。
<a id="hc-2"></a>
2. 距离阈值顺序必须满足 紧急 < 碰撞 < 安全。**顺序为不变量**；**绝对值为可标定量**，由地面安全层按 [ADR-0045](0045-ground-safety-layer-self-owned.md#top) 的制动距离口径、以实测动力学标定，现行值见 `ground.yaml`（[ADR-0010](0010-safety-thresholds-and-failsafe.md#top)）。
<a id="hc-3"></a>
3. 实证 / 验收**定性、关键场景**使用**非无头（GUI）**并留记录；**规模数值统计**允许 **headless**，但**须经 GUI ↔ headless 等价核验**（同参数 / 同 seed、关键指标一致），且产物**如实标注** `backend` / `mode`；默认仍无头以向后兼容（[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)）。
<a id="hc-4"></a>
4. 训练与评估成功定义统一：**超时一律算失败**，只有显式完成才算成功。
<a id="hc-5"></a>
5. 每个 episode 起始必须把轨迹相位复位到 t=0。
<a id="hc-6"></a>
6. 安全滤波器参数须用**真实逃逸能力**（如 `lateral_speed = min(max_offset_xy, max_offset_change/dt)`）。
<a id="hc-7"></a>
7. 场景生成须保证**出生净空 ≥ 可标定下限**（按安全档 + 实体外伸推导，见 [ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)）；复位失败最多重试 3 次且不占 episode 预算。
<a id="hc-8"></a>
8. 状态机终态为"抵近并持续跟踪"，`SUCCESS` **不得**表述为"捕获达成"。
<a id="hc-9"></a>
9. 评估报告须含 `shield_infeasible_rate` 与 `reset_failure_rate`。
<a id="hc-10"></a>
10. **无人机对目标的跟踪常开**（非可选）：保持**安全间距**（不紧贴），目的为**不丢失目标**；跟踪要求目标新鲜（`ref_max_age_s=0.5`）且 `confidence≥0.5`，过期即冻结。无人机同时负责**自身飞行安全**（自避障）。

> **回归挂载**：每条约束挂到"首次使其可验证"的能力项，而不是每个阶段一律重跑。
> 覆盖与判据归 [ADR-0018](0018-acceptance-and-coverage-matrix.md#top) 与 `scripts/checks/`。

### (l) 不可回退的两条门控

<a id="lessons"></a>

- **起始事务先 reset 后校验**：`/agc/task/start` 必须先调 `/agc/scenario/reset` 再校验 odom，否则 `odom_valid` 被无条件置 false、`evaluate()` 读到 `ODOM_INVALID`。
- **写位姿必须运行期门控**：非运行期写车体位姿会覆盖 `car_start`，必须用 `/agc/task/state` 门控。

<a id="dds-discovery"></a>
<a id="guard"></a>

### (m) DDS 发现范围与传输：按 `lo` 能力探测，禁止写死 `LOCALHOST`

- **单一真源**：唯一决定点是 `scripts/demo/dds_transport.py`；其它任何位置**禁止**写死 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。
- **探测判据**：只读内核标志 `/sys/class/net/lo/flags`。`lo` 实测 `0x9` = `UP|LOOPBACK`，无 `IFF_MULTICAST(0x1000)`；`ip link set lo multicast on` 回报 `Operation not permitted`；凭 `0.0.0.0` 加入的组套接字收不到 `lo` 组播包，须显式按 `lo` 加入。有组播 → `LOCALHOST` + 默认传输（原生 Linux 行为**不变**）；无组播 → `SUBNET` + `FASTDDS_BUILTIN_TRANSPORTS=SHM`（本机唯一稳定组合）；**未知 / 读不到 flags → 按「无组播」处理**，不得假设有。显式覆盖 `AGC_DDS_TRANSPORT_POLICY=auto|localhost-udp|subnet-shm|subnet-udp`。
- **禁止试发探活**：选择器不得引入 `rclpy` / `socket` / `subprocess` / `publish`；多 participant 并存时 1 订阅 ↔ N≥2 发布会被其它 participant 侧信道补通告，产生假阳性。`scripts/checks/self/test_dds_transport.py` 静态守护；防复发闸门 `scripts/checks/check_dds_contract.py::case_e_no_hardcoded_localhost` 扫描 `.py/.sh/.bash/.xml/.yaml/.yml`，写死即 FAIL，加入默认冒烟组 `dds`；豁免仅 `experiments/`、`build/`/`install/`、策略表自身与契约测试。
- **失败处理**：`LOCALHOST` 是「按拓扑不可靠」而非「恒废」——1 pub ↔ 1 sub 稳定零送达，1 sub ↔ N≥2 pub 偶通，故判定 DDS 通不通**必须用与目标同构的 1:1 拓扑**，多进程探活会骗人。矩阵（送达条数）：`SUBNET` + 默认 **0**、`SUBNET` + 仅 `SHM` **238**、`SUBNET` + 仅 `UDPv4` **0**、`LOCALHOST`（`SHM` / `UDPv4` / 默认）**0 / 0 / 0**。worker 隔离见 (n)（禁 SHM）只覆盖 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`，发现范围沿用探测结果。
- **被否**：改 `lo` 组播标志（宿主 / 内核层，不可修）；把 `SHM` 当通用修复（仅同主机多进程有效，跨机器仍须 UDP）；用 `pytest.skip` 绕过受影响测试；把 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 当本机修复（实测零送达）；本次引入「UDP 绑定具体网卡」XML profile（`useBuiltinTransports=false`，1:1 拓扑 3/3 通过且不产生 SHM 段，但要求精确配置、绑定 DHCP 地址、多网卡选路规则未定，留作跨机器 UDP 候选取 `nic-udp`）。
- **代码**：`scripts/demo/dds_transport.py`、`scripts/checks/check_dds_contract.py`、`scripts/checks/self/test_dds_transport.py`。

### (n) 多 worker 隔离与扩容准入

<a id="multi-worker"></a>

- **隔离单元 = 每 worker 一个 rootless user+net namespace，而非 ROS 域**：硬约束禁止按 `ROS_DOMAIN_ID` 隔离；独立 netns 下每 worker 各有 loopback，故所有 worker 统一 `ROS_DOMAIN_ID=0`（规避非 0 域 lifecycle 服务面缺陷），DDS 发现（`LOCALHOST`）天然不出 netns，PX4 MAVLink / agent UDP 端口互不冲突。以 `unshare -Urn` 实现（本机无 docker / podman；`unshare -n` 单独被拒）；每 worker 独立 mount ns（`unshare -Urnm`）+ private tmpfs `/tmp`（实测 25/25 同时启动会争同一 `/tmp/px4_lock-<instance>`），gz 每 worker 独立进程（世界名可同名），`GZ_PARTITION=agc_w_<worker_id>`。
- **`/dev/shm` 全局共享**（POSIX shm 不随 netns 隔离）：所有 worker 进程 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`（关 SHM 传输，防跨 worker 互发现），发现范围仍沿用 (m) 的探测结果；单 run 约余 100 段、累积数百段即 SHM 端口初始化失败。
- **独占资源**：uXRCE agent 端口 `8890 + 10*worker_id` / `+1`；PX4 实例在 worker 内仍 0 / 1；产物 `experiments/<campaign>/<run_id>/worker_<worker_id>/`；worker 模式注入 `run_id_override=<date>-<scene>-<seed>-<HHMMSS>-w<id>-<rand>`；进程继承 `AGC_WORKER_ID=<worker_id>`；`px4_run_root` 令 own / intruder / warmup 各实例独占 `dataman` / `parameters*.bson` / `log/` / `eeprom/`（私有 `etc` 副本由 `lock_px4_failsafe_params.sh` 写入 `px4-rc.params`，共享 build 只读，缺省空值保持既有命令 / cwd / 行为）。
- **清场归属**：`sweep_stale_processes(worker_id)` 凭 `/proc/<pid>/environ` 的 `AGC_WORKER_ID` 只清本 worker，无标记一律不杀；`worker_id=None` 保持既有全局清场。**禁止** worker 自动 `rm -f /dev/shm/fastrtps_*`（会误删同机其它 worker 的段）；处置须明确授权 + 精确路径 + 归属证明 + 无活跃持有者，归属不明停报。
- **准入指标改用 active 窗口**（口径见 [ADR-0016](0016-episode-window-and-sample-validity.md#top)）：primary `capture_opportunity_rate_active = episode_window_metrics.ticks_capture_opportunity / vis_ticks_total`，可见性 `episode_window_metrics.visibility_rate`；legacy `window_fixed_v1`（`arms.json.visibility_rate` / `capture_opportunity_rate`）降为描述 / 历史，**不得**用于准入（含终态后停泊，与 primary 不可比，曾把口径差异误归因并行负载）。
- **准入判据预声明**：`src/agc_rl/config/multi_worker_admission.yaml`（version 1，`frozen_before_runs`，首个 run 后不改、偏离单登）。设计 A 普通单 worker ×3 / B 隔离单 worker ×3 / A-B 交替 / P 两隔离 worker ×3 对（仅门通过时）；固定 `backend=full` / `s08_static_none_nominal_capture` / `p2_rl_high` / seed0 / headless / `--infra-retries 0`，错峰 own 25 s / intruder 35 s / warmup 关闭 / air odom 门。包络：`vis_rate` / `cco_rate` 取串行 `[min, max]` 且至少 ±0.01，计数 ±1 tick，`flight_s` ±0.05 s，重规划 ±1；硬不变量 = 3/3 `CAPTURE_CONFIRMED`、每发 `CAPTURE_FIRED` 恰一终局、事件身份一致（`ep=2`、`shot=2-*`）、0 条身份拒收（释放数 1–2 为物理 / 时序边界，**不**作硬门）。A/B 门：B 硬不变量全过、共享 PX4 可写文件零写入、infra ≤ A、active 窗口 `enter_s` 落在 A `[min−5 s, max+5 s]`、active 可见率 ≥0.90、无 `unexplained`。P 门：两 worker 硬不变量与身份通过、共享 build 只读、infra ≤ B、无跨 worker 污染。收尾：无跨 worker 残留、`/dev/shm` 增长近线性、`episode_window_metrics.ticks_total` ≥ 单 worker 中位数的 90%（RTF 未劣化到采不满窗口）。
- **任一失败 ⇒ 显式接受单 worker**；P 通过也只记「当前主机并行可行」，**不启动全量批跑**。**并行扩容仍 deferred**（A/B 门未过，不是隔离方案不可行），重试须先满足全部门并重新预声明容差。**不**按 `ROS_DOMAIN_ID` 隔离、**不**共享一个 gz 世界 + 多套节点（破坏 episode 隔离与复位语义）、**不**做「共享仿真 / 多策略」省资源变体；串行预启动下一个 gz 的流水线化只作备选（收益小、复杂度不低）；**不**在内改阈值 / 样本量；不改冻结 ABI / 唯一执行口语义 / 终态语义。

## 不做什么（边界）
- **不**允许任意包互依赖（无类别区分即退化为无架构）。
- **不**把 `agc_air_lib` 升格为公共库、**不**为修 export 新建跨域链接。
- **不**引入 `bt_navigator` / 行为树；**不**新增第二 ROS 命令者。
- **不**在 `launch` 内自造阻塞式「等话题 / 服务」动作（`launch_ros` 无内置能力，且在 launch 里
  阻塞会卡住整个事件循环）。**就绪判定一律在独立子进程里做**，结论经**退出码 / 事件**回传
  （见 [ADR-0038](0038-startup-readiness-gates.md#top)）——这不违反本条，反而正是它的落点。
- **不**把 `backend` 只作顶层变量而不落能力表（否则覆盖状态退回逐文件硬编码）。
- **不**改冻结 9 消息 / 服务 ABI、唯一执行口语义、[硬约束](#hard-constraints)。

## Considered Options
- **全域 Python / 全域 C++** —— 被否：前者点云处理与安全层实时性 / 吞吐不足，后者 RL 生态在 Python、
  重写代价高。
- **维持单一依赖规则（「唯一公共依赖」）** —— 被否：与真实运行拓扑不符，会误禁必要运行依赖或催生
  隐藏依赖。
- **只按 build / exec / test 三分** —— 被否：不解释「起进程 vs 链接库」的本质差异。
- **保留多入口、仅各自抽共享 helper** —— 被否：仍有第二份入口组装与 `backend` 身份分叉。
- **继续用绝对时间承载 `intruder_driver`** —— 被否：该依赖有**可达就绪信号**，盲计时引入不必要的
  时序脆弱。

## Consequences
- **正面**：语言选型有据可依；依赖方向图区分「链接」与「运行组合」，真实运行依赖不再被隐藏；
  导出承诺与安装产物一致；拓扑成为单一可审查实体，`backend` 贯穿身份与报告，`intruder_driver`
  随实际就绪启动（不早于入侵者 PX4 ≈25 s）。
- **代价 / 限制**：`lightweight` / `full` 除入口身份与就绪改动外**等价**；gz 引擎 spawn 段由就绪门承载
  （[ADR-0038](0038-startup-readiness-gates.md#top)），不再计时。
- **未决**：`intruder_driver` / `link_loss_monitor` 是否应归入独立「设备域」——若迁，按类别 ③ 调整 `exec_depend`、
  **不**引入库链接。

## 代码位置

- 包清单与依赖：`src/*/package.xml`、`src/*/CMakeLists.txt`
- 入口编排与能力表：`src/agc_task/launch/main.launch.py`、`composition.py`（`BACKENDS`）
- 单一参数注入：`src/agc_task/config/base.yaml`、`src/agc_air/config/air.yaml`
- 消息定义：`src/agc_msgs/msg/`、`src/agc_msgs/srv/`
- 边界核查：`scripts/tools/dep_audit.py`、`scripts/checks/self/test_branch_ledger.py`
- worker 环境与清场：`scripts/demo/`（`AGC_WORKER_ID` 注入、`sweep_stale_processes(worker_id)`）、`scripts/tools/episode_runner.py`
- 准入预声明：`src/agc_rl/config/multi_worker_admission.yaml`
- PX4 可写目录隔离：`src/agc_task/launch/main.launch.py`（`px4_run_root`）、`scripts/tools/lock_px4_failsafe_params.sh`

## 参考
- [ADR-0003](0003-open-source-reference-absorption.md#top)（开源参照项目：学习矩阵与边界）
- [ADR-0004](0004-ground-control-stack-and-shared-control-lib.md#top)（共享控制库 `agc_control`）
- [ADR-0038](0038-startup-readiness-gates.md#lifecycle-rebuild)（生命周期可重建与启动健壮性）
- [ADR-0021](0021-gui-headless-equivalence.md#top)（backend 与 GUI / headless 等价）
- 规范真源：[包边界](../conventions/包边界.md)、[目录与命名规范](../conventions/目录与命名规范.md#10-产物分类与生命周期)
- [ADR-0027](0027-uxrce-startup-reproducibility.md#top)（uXRCE 预热与错峰）、[ADR-0005](0005-px4-toolchain-and-link.md#top)（PX4 工具链 pin）、[ADR-0016](0016-episode-window-and-sample-validity.md#top)（episode 窗口指标）
- 证据与运维：[实验产物规范](../conventions/实验产物规范.md#top)（产物与 run 身份）、[整链排障速查](../conventions/整链排障速查.md#top)
- 并入：《DDS 发现范围与传输：按 `lo` 能力探测，禁止写死 `LOCALHOST`》
- 并入：《多 worker 隔离与扩容准入》
