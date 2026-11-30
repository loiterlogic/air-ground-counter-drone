# agc_sim（仿真世界与模型）

单一世界 + 车/目标模型 + `ros_gz` 桥。分两段交付：**基础段**（供最小闭环）与**完整段**（传感器链路，待补）。
> **打补丁（平台换装，[ADR-0010](../../docs/adr/0010-safety-thresholds-and-failsafe.md#top)）**：地面车由 TB3 级小车换装为 **Velodyne 语义差速 UGV**，基座取 Gazebo Fuel 官方模型 **Clearpath Robotics Husky A200**（来源 / 许可见 [第三方资产与许可](../../docs/conventions/第三方资产与许可.md)；保形换装：仅换视觉 mesh + 碰撞/惯量并 1:1 移植尺度，驱动内核仍为 gz-sim `DiffDrive`）。不变量保持：`car/base_link`、`car/lidar_link`（`/agc/car_lidar`）、`car/link_loss_monitor`、桥入/出、`config/car.yaml` 唯一参数源。

## 目录

```
agc_sim/
├── worlds/agc_world.sdf # 单一世界（地面/光照/静态障碍内联）
├── models/agc_car/agc_car.sdf.xacro # 地面平台（Husky 级 4 轮差速 UGV + DiffDrive；换装）
├── models/agc_car/meshes/*.stl # Fuel 官方网格（来源 / 许可见 docs/conventions/第三方资产与许可.md）
├── models/target_uav/target_uav.sdf.xacro # 目标被动模型（失重、无插件）
├── config/{car,target}.yaml # 模型与 spawn 参数（唯一来源）
├── config/bridge.yaml # ros_gz_bridge 声明式配置
└── launch/world_bringup.launch.py # 世界 + 桥 + spawn 车/目标
```

## 运行

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select agc_sim
source install/setup.bash
ros2 launch agc_sim world_bringup.launch.py # GUI
ros2 launch agc_sim world_bringup.launch.py gz_args:='-s -r -v 3 <world>' # 无头
```

独立世界默认不要求导航地图。顶层 `full` 地面锁步默认打开 `step_require_map`，`step_map_max_lag_s` 给出地图仿真时间的最大滞后；短步允许重用当前世代内仍有效且新鲜的地图。请求管线屏障的复位冻结会先有界等待该世代地图，超时不执行冻结。`SimStep.map_ready` 是独立诊断，不代表整链确定性。

## 桥类型映射与 QoS 标定（ROS 2 传感器 QoS / 类型映射）

| ROS 话题 | GZ 话题 | ROS 类型 | GZ 类型 | 方向 | QoS |
|---|---|---|---|---|---|
| `/clock` | `/clock` | `rosgraph_msgs/msg/Clock` | `gz.msgs.Clock` | GZ→ROS | 默认（reliable） |
| `/agc/sim/ground_odom_raw` | `/model/agc_car/odometry` | `nav_msgs/msg/Odometry` | `gz.msgs.Odometry` | GZ→ROS | 默认 |
| `/model/agc_car/cmd_vel` | `/agc/sim/cmd_intent` | `geometry_msgs/msg/Twist` | `gz.msgs.Twist` | ROS→GZ | 默认（reliable） |

>（[ADR-0010](../../docs/adr/0010-safety-thresholds-and-failsafe.md#top)）：ROS 侧话题名不变
> （`/model/agc_car/cmd_vel`），但 gz 侧改桥到**意图话题** `/agc/sim/cmd_intent`；GZ 侧守门人插件
> `agc_cmd_deadman` 订阅该意图（fresh→转发、stale→归零），再写 `DiffDrive` 默认订阅的 gz 话题
> `/model/agc_car/cmd_vel`（该话题的唯一写入者是插件）。

**服务**（CLI 形式桥接，见 `config/bridge.yaml` 注释）：

| ROS 服务 | GZ 服务 | ROS 类型 | 方向 |
|---|---|---|---|
| `/world/agc_world/set_pose` | `/world/agc_world/set_pose` | `ros_gz_interfaces/srv/SetEntityPose` | ROS→GZ |

>-min 各话题暂用桥默认 QoS；**sensor 类话题（点云等）的显式 QoS 标定随-full 落地**（对齐 Nav2 sensor QoS）。
> 世界真值位姿旁路（gt）不在-min；gz `dynamic_pose/info` 的 Pose_V→TF 在本机桥版本不写 frame 名，真值旁路属（专用适配节点）。

## 传感器链路与 costmap 输入端（完整段）

**传感器定义**：`agc_car` 挂 `gpu_lidar`（10 Hz，量程 0.2–20 m），束形及近场覆盖见 [ADR-0064](../../docs/adr/0064-dual-source-ground-obstacle-perception.md#决策)，
link `car/lidar_link`，`<topic>/agc/car_lidar</topic>`（点云发布于 `/agc/car_lidar/points`）。（旧树激光在己方无人机 `iris_3d_lidar` 上；
本次按"costmap 消费方在地面/"将激光先行挂车体，己方无人机激光随。）

**costmap 输入端数据契约（供地面导航 / 任务层消费）**：

| 数据 | 类型 | frame | 用途 |
|---|---|---|---|
| 3D 点云 | `sensor_msgs/PointCloud2`（ROS 侧 `/agc/car_lidar/points`） | `world` | 障碍层 / voxel 层 / collision_monitor 输入 |
| 占据栅格 | `nav_msgs/OccupancyGrid` | `world` | static / inflation 层（由生成） |

**sensor QoS 标定**：点云与 sensor 类话题使用 `SENSOR_DATA`（best-effort、KeepLast）profile；
TF/clock 等用默认 reliable。桥条目见 `config/bridge.yaml`。

**实现要点（已打通）**：world 内 **显式全量声明系统插件且按顺序**（`Physics → UserCommands →
SceneBroadcaster → Sensors`），与 Nav2 官方 `tb3_sandbox` 写法一致。默认 `server.config` 只含前三个；
**若仅额外声明 Sensors、其余靠默认，会导致插件加载顺序错位、server 在加载阶段挂死**（本机曾因此被
误判为"渲染不可用"，实为顺序问题）。sensor 的 `<topic>` 取绝对名 `/agc/car_lidar` → gz 点云话题
`/agc/car_lidar/points`（另有 `/agc/car_lidar` 的 `LaserScan`，未桥）。

**实测**：`/agc/car_lidar/points`（`sensor_msgs/PointCloud2`）@ **~10 Hz**，GUI 与无头均正常；最小闭环不受影响。

<a id="fidelity"></a>
## 下视传感器与渲染档位

从顶层启动入口选择 `fidelity_preset`，显式参数优先于档位默认值：

| 档位 | 用途 | 证据边界 |
|---|---|---|
| `accept_gui` | full、GUI、纯深度 768×768 @ 6 Hz | 正式 GUI 验收候选 |
| `eval_headless` | 和 `accept_gui` 同传感器、步进、阴影及宿主隔离策略，只切无头显示路径 | 必须另证等价，不继承既有冻结结果 |
| `train_headless` | full、EGL、锁步、纯深度 768×768 @ 6 Hz，关闭阴影和可视化 | 实验采样，不可当作模式等价证据 |

`minimal_ground` 是显式兼容的轻量无头地面冒烟档，不是论文档。未指定档位不改变默认拓扑；带下视的机型默认纯深度 768×768 @ 6 Hz（仿真时间），不创建分割传感器。生效参数、覆盖项与档位写入运行产物；历史冻结配置按原参数复现。
`nadir_resolution:=512` 是显式低保真消融，当前仍要求生成地面车并启用车载 3D LiDAR；未经独立细杆与安全回归不解除该校验。
`nadir_camera_type:=rgbd` 保留对照；两个档均桥接 `/agc/air/nadir/depth` 和 `/agc/air/nadir/camera_info`，不桥 RGB 或下视点云。
`nadir_update_rate_hz` 可显式改频率；`enable_nadir_seg:=true` 仅用于离线取证。

未指定档位时，无头（`gz sim -s`）默认关闭太阳及世界场景阴影和下视可视化，不改碰撞或步进；同配置评估档则保持与 GUI 相同的阴影设置。
`enable_shadows:=true|false` 可显式对照。验收时查看真实深度帧及内参，不能以话题出现在列表代替实际发布。

## 目标与载荷模型

- **可控目标**（`target_uav`）：模型改**双模 xacro**（`controlled` 参）—— 前置 P 起由**第二 PX4 SITL 实例** attach 并驱动（`agc_task/target_driver` 经 uXRCE / `px4_msgs`）；桥 `/agc/sim/target_cmd_vel`（gz `VelocityControl` 通道）**已退役**（ADR-0001 前置 P）。
- **链路中断载荷**（`agc_car`）：`car/link_loss_monitor`（行为级链路中断节点）。参数 `payload_mass` 落 `config/car.yaml` 并由 launch 单一设置；链路中断行为见 [ADR-0015](../../docs/adr/0015-link-loss-authorization-and-confirmation.md#top)。

## 物理与驱动

- 物理引擎 `dart`（GZ Sim 8/Harmonic 不支持 ODE）；`max_step_size=0.004`、`real_time_update_rate=250`，对齐旧树步长行为。
- 地面车为**真实物理**驱动（`gz-sim-diff-drive-system`，见 `docs/adr/0007-scene-geometry-single-source-and-layout.md#top`）；桥仅传命令，位姿由引擎产生。
- `set_pose` 为唯一允许写模型位姿的通道（供场景复位；须运行期门控）。

## 只读旧树边界

世界布局 / spawn 位 / 碰撞盒口径取自旧树对齐**行为事实**（WHAT）；实现为 GZ Sim 全新重写（HOW 不继承），未复制旧代码或资产。

## 打补丁（回退）

为供空中链路挂入本世界，`agc_sim` 做最小补丁（[ADR-0007](../../docs/adr/0007-scene-geometry-single-source-and-layout.md#top)）：

- `agc_world.sdf` 补 PX4 必需系统插件（`Contact`/`Imu`/`AirPressure`/`ApplyLinkWrench`/`NavSat`）+ `spherical_coordinates`，插件顺序对齐 PX4 官方 `Tools/simulation/gz/worlds/default.sdf`。
- 作业区放大到 **80×80 m**：`agc_car` / `target_uav` spawn 分离 **~30 m**（`car.yaml` / `target.yaml`）；`pole_1`(0,-6) / `pole_2`(6,6) 重排入作业区（供自避障验证）。
- 地面仍为 200×200，未改；物理步长 / 更新率不变。
