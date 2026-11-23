<a id="top"></a>
# 场景几何单一真源、布局范式与物理驱动

> **结论**：各地图 YAML 是几何与飞行高度的真源，各域从中派生并校验。`yard` 与 `empty_field` 用于日常使用，`sparse_map`、`dense_map` 用于功能验证。空中高度只认世界 ENU z，参考与生效同基准、差异可辨。

## Status

accepted（2026-11-02）

## 背景

同一几何事实**不得存在多份副本**（物理世界、安全列表、感知先验、地图栅格、出生校验默认值）；无单一真源、无版本哈希 ⇒ 移动一根立柱可能只改某一域，造成「地图安全但物理碰撞」。

车体位姿必须由 GZ 物理引擎产生（运动学积分会把车写成穿墙 / 悬空）（无质量 / 惯性 / 轮速约束），动力学不可信，而硬约束的「真实逃逸能力」要求安全层有真实对标对象。作业区放大后，靠「手工堆出来的多样性」不像现实场站，且规格写了「障碍覆盖 5%–12%」却**没有任何检查在算它**。飞行高度也曾散在三个互不相干的键里（碰巧都是同一个值），改一个不带动另两个，于是出现「两机比楼低 8 m」。

## 决策

### (a) 地面车用真实物理驱动（GZ DiffDrive）
`agc_car` 重设为差速两驱动轮 + 2 caster，挂 `gz::sim::systems::DiffDrive`；`wheel_separation` /
`wheel_radius` / `max_wheel_torque` / `max_wheel_accel` 落 `agc_sim/config`，由 launch 单一设置。
`/agc/ground/cmd_vel`（`TwistStamped`，车体系）经 `agc_ground` 的中继节点转 GZ
`/model/agc_car/cmd_vel`（`gz.msgs.Twist`，无戳、模型系）。odom 取 DiffDrive 插件输出（带轮速），
同时保留世界位姿**真值旁路**供感知与评估对照。唯一执行口语义由「唯一写车体位姿者」重述为
「**唯一命令车体运动者**」，唯一例外是场景复位的位姿写入（受运行期门控）。现行门禁不使用 `drive_backend == kinematic_sim`；车体轨迹数值按现行基线。

### (b) 每张地图一份几何文件

`agc_sim/config/maps/<地图 ID>.yaml` 保存 `work_area`（`resolution/size_x/size_y/origin_x/origin_y`）与静态障碍集合。障碍由 `id/x/y/z/yaw` 和形状、尺寸描述，`color` 与 `finish` 负责表面呈现。
`agc_sim/launch/world_map.py` 登记地图 ID 与分组。省略地图且预设无地图时使用 `empty_field`。运行归档包含地图 ID、几何版本和生效参数。

### (c) 按域派生（派生链集中，不内联重复）
- **物理世界**：`world_bringup.launch.py` 从 `agc_world.sdf` 派生地图地表。`world_obstacles: static` 注入该地图的障碍，`none` 保持空障碍集合。每个障碍的视觉与碰撞几何取自同一片段。
- **composition 集中派生**：`composition.py` 读真源（`load_geometry`）并派生—— 感知障碍先验
  （`write_derived_obstacles`）、感知地图几何（`write_derived_map`）、`scenario_reset` 障碍 / 边界
  （`compose_params` 注入）、空中安全列表（`apply_air_geometry` 注入
  `trajectory_tracker.safety.obstacle_names/x/y`）。空中安全余量仍由 `air.yaml` 提供。
- **独立启动回退**：`perception_bringup` 的 `map.yaml`、`obstacles.yaml` 与 `scenario_reset` 的几何默认值对应 `empty_field`，供独立运行使用。选择其他地图时，主入口注入派生值。
- **权限成文**：真源是**物理 / 真值**事实，**不等于**「所有算法都可读真值」；感知静态先验仍受
  [ADR-0009](0009-perception-truth-derived-and-vision-path.md#top) 约束（不受空观测清除）。

### (d) 几何版本身份
`geometry_sha256`（真源文件**字节** sha256）+ 真源路径记入 `scene_manifest` 的 `geometry` 块
（`source` / `sha256` / `work_area` / 障碍 `id/pose/size`）；`assertions` 增「派生几何 == 真源」
断言，不符即**拒绝运行**。

### (e) 地图内容身份与单调更新序号
- `/agc/map/version_hash`（`std_msgs/String`，latched）话题名保持，内容改为**内容身份 hash**：
  `FNV-1a(frame_id, obstacles_source, scenario_version, resolution, width, height, origin_x, origin_y,
  data)`，组装顺序须与核查脚本逐字节一致（字符串 + NUL，`double`/`uint64` 用 8 字节本机
  IEEE-754 binary64 / little-endian 内存字节，**不**用文本格式化）。`scenario_version`（string，默认
  `""`）与 `obstacles_source` 由 launch 单一注入。
- 新增 `update_seq_`（`uint64_t`）与 latched 诊断话题 `/agc/map/update_seq`（`std_msgs/UInt64`，参数
  `update_seq_topic`）：仅在**实质重建**（栅格内容或身份改变）时 +1；与内容 hash 分别可查询。
- 等价判定改为**真实 raster 逐字节比较**：`rebuild` 对候选有效障碍集合（含 static 覆盖 / 动态新鲜 /
  unknown 覆盖逻辑）实际栅格化出候选 `data`，与当前 `grid_.data` 逐字节比较—— 相同即内容等价
  （不重建、不发布、序号不变），不同才采用。**废弃**分辨率分箱 + 固定 yaw `0.1` 容差。
- 数据契约不变：`0=free / 100=occupied / -1=unknown`；`/agc/map/valid = geometry_ok_ &&
  knowledge_current`；静态先验永不被空观测清除；动态轨按 `dynamic_max_age_s` 过期覆盖为 unknown。

### (f) 作业区与地表

- `empty_field` 的作业区和视觉、碰撞地面均为 200 × 200 m，原点为 (−100, −100)，规划栅格为 400 × 400 @ 0.5 m。地图声明 `obstacles: []` 与 `ground_style: untextured`，只生成无贴图的 `ground_plane`。这张图让目标运动、感知和基础运行可以在同一空旷条件下检查。
- `yard`、`sparse_map` 与 `dense_map` 的作业区为 100 × 100 m，原点为 (−50, −50)，规划栅格为 200 × 200 @ 0.5 m。`yard` 采用场站式功能分区、道路留白和分段周界。`yard` 障碍投影并集覆盖率目标为 5%–12%。两张验证图的各自几何判据见 [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top)。

### (g) 材质与视觉保真（`finish`）
几何真源新增**可选**字段 `finish` ∈ {`concrete`,`steel`,`paint`,`glass`,`rust`,`asphalt`,`rubber`}
（逐 part 可覆盖实体级；非法值拒绝运行，留空时使用默认材质）。`world_bringup._material_sdf` 由 `finish` 生成 `<ambient>/<diffuse>/<specular>` +
`<pbr><metal>`（`sdformat 1.11` 的 `metalness` / `roughness` 是**标量**，不需要贴图）。**材质只进物理
世界 `<material>`**，不进感知先验 / 占位栅格。地面分层（基层混凝土 + 沥青环路 + 支路 + 中央作业坪，
抬升 2–6 mm 避免 z-fighting）写在 `agc_world.sdf`、**不是**障碍、不进几何真源。

### (h) 飞行高度随地图派生
高度是地图属性，写在几何文件顶层：

```yaml
flight_altitude:
  own_track_m: 14.0 # 己方机跟踪高度
  own_takeoff_m: 14.0 # 己方机起飞高度
  target_cruise_m: 12.0 # 目标机巡航高度
  own_clearance_min_m: 0.5 # 垂直净空下限
  derived: {h_max_map_m: 10.55, h_max_env_m: 7.975, rule_version: 1}
```

派生注入：`apply_flight_altitude_params`（`intruder_driver.cruise_alt_m` + 同值别名 `alt_m`、
`task_manager.air_hover_climb_m = own_takeoff_m − 0.2`、捕获网弹道条件派生、`link_loss_envelope_max_alt_m` =
目标高度 + 0.5，**只升不降**）与 `apply_flight_altitude_air`（`standoff_follower.height`、
`takeoff_controller.takeoff_altitude_m`），时序在 `compose_params` 之后、`apply_spawn_layout` /
`assertions` 之前。`air.yaml` / `base.yaml` 同名键保留作 standalone / 单测兜底并注明「运行期由
地图派生覆盖」。捕获网弹道**条件派生**：`target_cruise_m ≤ (v0·sinθ)²/(2g)` 时使用默认值，否则按「解析顶点 = 目标高度 + 0.65 m、θ=85°、timeout = 落地
时刻 + 0.3 s」重标定（`yard`：`v0=15.81 / θ=85° / timeout=3.51 s`，apex 12.643 m）。
capture 场景的任务目标和目标机之间需要所选预设配置的水平偏移。
四条启动断言并入 `assertions`、误配即拒绝运行：`flight_altitude_derived_matches_source`、
`own_height_covers_h_max_env`、`dz_within_perception_range`、`target_within_capture_envelope`；
四条与 backend 无关（lightweight 用地图声明值 + `air.yaml` 基线做判据，如实降级、不伪造通过）。
视觉平面来源白名单由 `{scene}` 扩为 `{map, scene}`，`base` 仍拒绝。

<a id="spawn-layout"></a>
### (i) 出生布局单一真源与坐标

**用户裁定**：「双方放在相对两条短边附近，己方车机初始位置相近」。
中央空旷区是 `agc_world.sdf` 的 `apron_center`（混凝土作业坪，**40 × 20 m**，中心 (0,0)），
两条**短边** = x = −20（西）/ x = +20（东）。实测可用矩形是 40 × 18.75 m
（北侧被 `sign_a`(−11, 9.5) 与 `tower_n`(−6, 11.5) 的图元侵入约 1.25 m）。

**坐标（单一真源 = `src/agc_task/config/spawn_layout.yaml`）**：

| 实体 | 坐标 |
|---|---|
| 车 `agc_car` | **(−15, 1)** |
| 目标 `intruder_uav` | **(15, −2)**（世界放置 `z=2.0`，PX4 attach 前瞬态） |
| 己方机 | **(−11, 1)**（`z=0.2`） |

**三组设计距离**：车↔目标 **30.15 m**（判据 ≥30）、己方机↔目标 **26.17 m**（判据 ≥25）、
车↔己方机 **4.00 m**（判据 3–8）。出生净空下限只增不减（由旧 11.85 m 提升到 30.15 m）。

`yard` 与 `empty_field` 使用以上默认坐标。验证图的出生位由 `spawn_layout.yaml` 的 `per_map` 指定。地图核查分别检查出生净空与待机环带可行解。

**派生规则**：`spawn_layout.yaml` 同时喂三处—— 世界 spawn、复位位置（`/agc/scenario/reset`）、
己方机起飞参考（`PX4_GZ_MODEL_POSE` / `origin_pose`），三处取**同一组坐标**，不可能漂移。
固定任务目标的默认 goal = 目标出生位 + `goal_dx_m`（取 −2.5，落在目标以西 2.5 m）。

车的生成和复位高度取 `agc_sim/config/car.yaml` 的平地轮触地根高 `0.143 m`，加上实际地表碰撞面的最高高度。`yard` 分层地表最高 `0.0075 m`，车高为 `0.1505 m`。其余现行地图为平地，车高为 `0.143 m`。统一高度覆盖随机出生点的地表变化。计算位置是 `agc_sim/launch/world_map.py` 的 `ground_car_spawn_z`。

**已知边界（如实登记）**：核查口径 (g)（`_obb_clearance − footprint_radius`）对 yard 两侧 30–34 m 分段围墙极为保守（footprint 取实体水平外接圆 ≈ 半长 15 m），故该口径下最小裕度 3.19 m；**真实几何净空**（点到图元表面距离）同点位为 car 8.85 / target 10.36 / own 8.34 m，仍 > 0。

> 地图内容表示（框层 / 栅格 / 相机）由 [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top) 定义；本篇只保留场景几何真源、布局范式与物理驱动。

<a id="air-height-datum"></a>
### (j) 空中高度基准：唯一世界 ENU z

- **唯一高度语义 = 世界 ENU z**：`world` frame（Gazebo `agc_world`，ENU，+z 向上）；world GT / PX4 估计 / base / effective / setpoint 五条曲线统一回到该基准表达。PX4 `TrajectorySetpoint` 内部为局部 NED：`z_world = -z_ned + origin_z`；速度 / 加速度为**自由矢量**、仅符号翻转（台架 `origin_pose=0` 时 `z_world = -z_ned`）。
- `z_offset_` = **层高基准**（接管时刻机体高度 − 轨迹 `h`），**非**世界原点代偿（世界原点平移由适配器 EKF 原点处理）；发布参考话题**前**对参考的**副本**加 `z_offset_` → 对外 `base_ref` 与生效 `effective` 同基准，下游使用的原参考不改。`tracking_status` JSON 追加显式字段（偏移数值 + 高度基准标识）、既有字段不变 → 差异**可辨**，不靠文字约定；实测基准差 P95 < 1e-7 m。
- **反例 / 被否**：用 PX4 估计（`/agc/air/odom`）当「世界真值」（估计偏置混入、三指标混用）；新增专用 effective 诊断话题（setpoint 反变换已可忠实重建）；把 `z_offset` 做成固定参数（它是**每次接管实测**的层高基准，由 `tracking_status` 报告实测值）；用「恒速 / 轨迹形状」口径约束本基准（参考形状由任务与感知决定，见 [ADR-0031](0031-target-motion-and-speed-regime.md#top) 与[飞行高度分层](../conventions/飞行高度分层与按地图定高.md#top)）。验收须把参考 / 机体估计 / 世界真值**分列**，不混算同一误差。
- **代价**：`base_ref` 消费者若假定旧的零偏移，须按 `height_datum` 字段读；估计偏置只作为估计指标单独统计。
- **代码**：`src/agc_air/src/px4_adapter.cpp`、`src/agc_air/src/trajectory_tracker.cpp`（`z_offset_` / `height_datum`）；`src/agc_air/config/air.yaml`（`origin_pose` / `c1.height_datum_tol_m`）；核查 `scripts/tracking/track_err_probe.py`、`scripts/checks/check_scene_geometry.py`。

### (k) 出生净空与复位事务：可标定量 + 逐候选校验

- **语义拆两条**：①「出生净空」是场景设计约束（任意两实体出生后互不侵入各自初始安全包络）；②「复位重试预算」是失败最多重试 **3 次**、且**不占 episode 预算**——与净空数值无关。
- **净空下限是可标定量，不写死 `2.4 m`**：以**地面安全包络**为最紧约束（安全档距离 + 车体半长 + 载荷外伸 + 最小裕度）⇒ 暂定约 **6 m**（参数 `spawn_clearance_min_m`）。实际布局远大于该下限，它只约束**场景随机化**、不约束常态布局；数值待实测回填，文档只引推导出的现行下限，不引常数。
- **按实体对类型取口径**：静态障碍对（车/目标 ↔ 立柱）用**几何不重叠**（两实体外伸之和）；车↔目标用**地面安全包络**（[硬约束 hc-7](0020-package-boundaries-and-runtime-topology.md#hc-7) 标定值）；己方 UAV 对用几何外伸。四对各有覆盖键，覆盖值为负时按外伸之和推导（默认几何口径）。
- **`validateCandidate` 逐候选按序检查**（含随机搜索每轮），任一不满足即拒并给出可定位 `reason`：① 边界（中心落在作业区内缩自身几何外伸）② 车↔目标 ≥ 净空下限 ③ 己方 UAV 对（仅当在场）④ 静态障碍逐项（原因带障碍名）。全部候选非法 → 返回 false，保留最后一次原因。
- **`own_uav_present` 是显式运行模式**：只有为 true 才校验己方 UAV 对，**不得由实体缺席推定**；真实空中链路入口置 true，轻量栈默认 false。
- **配置自洽**：障碍名与坐标三数组按索引对应，长度不一致即配置错误 → 专门原因 + **拒全部候选**（不静默截断）。
- **应答**：失败 `reset rejected: <reason>`（可含 `:<障碍名>`），成功 `reset ok`；不新增/修改冻结消息或服务 ABI（沿用 `std_srvs/Trigger`）。车位置写入用本篇的地表支承高度，读回时限内用连续两帧真值确认车速低于 `quiescence_eps` 再发布成功。
- **布局意图与三处易错点**：车/目标各贴作业坪短边内侧约 5 m、己方机在车一侧，三张地图**同坐标**；核查用 footprint 是水平外接圆（对分段长围墙保守），需更大裕度应改围墙口径，**不要**把出生点挪回中央。目标世界放置高度取到「延迟 attach 前的自由落体不可见」，它**不是**出生高度/巡航高度、也不与巡航高度叠加。默认场景任务目标 = 目标出生位 + 偏移，避免改布局忘改目标。
- **被否**：沿用固定 `2.4 m`（语义糅合、新标度无依据）；等比放大或拍更大常数；只查车↔目标的单一标量代理（己方机/障碍/边界/随机复核全缺）；全部实体对生硬套 6 m（对刚性立柱与 UAV-UAV 过紧，会破坏默认场景与登记表）。

## 不做什么（边界）
- **不**让各域运行时直读物理世界几何（会静默引入真值优势、破坏感知通道建模口径）。
- **不**把真源放 `air.yaml` / `base.yaml` 内（会加剧「谁是真源」的歧义）。
- **不**重写地图算法、**不**改 `/agc/map` 的 `OccupancyGrid` 契约与三态语义。
- **不**用一根通长围墙闭合 100×100（100 m 墙的二维静态圆盘会吃掉全部空域、把 8 字轨迹判为不可行）。
- **不**引入贴图 / mesh：材质只有标量 PBR + 纯色，出不了砖缝、锈斑、标线等纹理细节。
- **不**新增第二 ROS 命令者；**不**改冻结 9 消息 / 服务 ABI；**不**改 `/agc/ground/cmd_vel` 的
  「唯一执行口语义」。几何真源与派生链一律遵守[契约](0020-package-boundaries-and-runtime-topology.md#hard-constraints)，
  本篇不复述约束内容。
- 与[硬约束 hc-10](0020-package-boundaries-and-runtime-topology.md#hc-10) 的**分野**：跟踪冻结归跟踪常开约束，本篇只管几何与高度派生——高度派生只喂参数，不改变 `freeze` 语义。
- **保留运动学积分写位姿** —— 被否：动力学不可信，与真实逃逸口径不符。
- **仅文档标注、仍各自硬编码几何** —— 被否：移动立柱仍可能只改一域。
- **仅用 `hashBytes(data)` 作地图身份** —— 被否：同 `data` 不同几何仍判「未变」。
- **保留分箱 + 固定 yaw 容差、仅调大阈值** —— 被否：无法证明不欠包，边缘跨格必漏报。
- **用内容 hash 同时充当更新序号** —— 被否：hash 表内容等价、序号表更新计数，语义不同。
- **随机撒点 + 手工调朝向做多样性 / 照抄现成仓库资产** —— 被否：前者是伪多样性，后者是室内仓库，可借鉴的是分布范式，不是资产。
- **把覆盖目标改成「图元和」口径** —— 被否：多图元堆叠被重复计数，不是真实占地。
- **新建独立高度文件** —— 被否：引入「几何文件 ↔ 高度文件」两处需同步的清单。

## Consequences
- **正面**：单点修改只改真源、各域随之派生、几何版本可复核；地图身份含几何元数据 + 源版本，
  「内容等价」与「实质重建」分别可查且不欠包；车体动力学可对标安全层；`yard` 抬到 12 / 14 m 后净空
  3.45 m、`dz=2.0` ⇒ 水平预算 11.83 ≥ 10.2、三维斜距 10.39 ≤ 12、俯仰角 11.1° ≤ 35°，全部通过；
  视觉平面误差放大从 2.0× 降到 1.25×。
- **代价 / 限制**：内容身份 hash 的字节序依赖**同机同架构**（本项目全链满足，跨架构须复核）；
  `rebuild` 每次候选都做完整栅格化。相同分辨率下，空地地图的栅格单元数是其他地图的四倍。
- **验证**：`scripts/checks/check_scene_geometry.py` 核对每图尺寸、原点、地表、障碍派生、材质与出生净空。地图身份与序号由 `scripts/checks/self/test_map_stability_recompute.py` 与 `check_map_content_identity` 覆盖。
- **未决**：① standalone 回退副本现由检查器保一致，长期可统一改派生以彻底消除副本；② 长围墙在
  二维静态圆盘安全层下仍是**降级表达**（分段），安全层升级为多边形 / 线障碍后可改回通长围墙；
  ③ 覆盖目标只对 `yard` 断言；④ 测绘相机正俯视**未实施、也未立项**：机载俯视须改 xacro 加 −90° 俯角，不能只改参数；
  且单目正俯视拿不到障碍高度 Z（需双视差）。该需求**当前无承载者**；⑤ GUI 窗口截图仍未取得（本机
  Wayland 无可用截屏工具），视觉取证改用同姿态相机传感器渲染并标注 `backend=gz-offscreen-camera`。

## 代码位置

- 几何与高度真源：`src/agc_sim/config/maps/{yard,empty_field,dense_map,sparse_map}.yaml`
- 出生布局：`src/agc_task/config/spawn_layout.yaml`
- 派生链：`src/agc_task/launch/composition.py`（`load_geometry` / `write_derived_obstacles` / `write_derived_map` / `apply_air_geometry` / `apply_flight_altitude_params` / `apply_flight_altitude_air`）
- 世界生成：`src/agc_sim/launch/world_bringup.launch.py`（`_inject_static_obstacles` / `_material_sdf`）
- 地图身份与序号：`src/agc_perception/`（`/agc/map/version_hash`、`/agc/map/update_seq`）
- 核查：`scripts/checks/check_scene_geometry.py`、`scripts/checks/check_dense_map_layout.py`

## 参考
- [ADR-0004](0004-ground-control-stack-and-shared-control-lib.md#top)（地面控制栈：RL 主控 / Nav2 安全层）
- [ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)（感知真值派生与视觉路径）
- [ADR-0011](0011-capture-protocol-and-net-ballistics.md#top)（捕获网弹道与捕获包络）
- [ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)（出生净空：用派生几何）
- [实验产物规范](../conventions/实验产物规范.md#top)（产物与证据纪律）
- 并入：《空中高度基准：唯一世界 ENU z 与参考 / 生效同基准》
- 并入：《出生净空与场景复位事务》
