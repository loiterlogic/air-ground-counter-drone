# 地面障碍感知改造计划：去语义标签 + 车体激光回接 + 失联降级

> **临时文档**（[AGENTS.md](../AGENTS.md) 元规则 1）：本计划是一次性设计稿，**开工落 ADR 并验收完成后删除本文件**，不得被代码 / ADR / 规范引用。
> 状态：实现与非实验验证在独立分支推进；场景验收、A/B 与标定未运行。

---

## 0. 一句话

正下视相机改用**纯深度几何**切障碍（在线链路彻底去 Gazebo 语义标签），车体 3D 激光**同时**进入两处：① 感知地图的独立证据层（给规划用、给记忆）；② 地面安全层的**直连否决通道**（低延迟、高精度、进程与失效模式独立）。仲裁原则是 **「直连激光只能收紧，放行只走地图」**。本计划最后阶段落地**空中感知断流 / 大前倾时的纯激光降级行驶**，确保不漏项。

---

## 1. 现状与问题

### 1.1 现行链路

```mermaid
flowchart LR
  D["nadir 深度 10 Hz"] --> P["nadir_projection"]
  L["/seg/labels_map（Gazebo 语义标签）"] --> P
  P -->|"/agc/obstacle_footprints"| M["map_adapter（log-odds 0.25 m）"]
  M -->|"/agc/map 2 Hz + ground_snapshot"| PL["Hybrid A* 规划"]
  M -->|"同上（唯一障碍输入）"| S["ground_safety_filter"]
  LI["car_lidar 3D 16 线"] -.->|"只做离线诊断"| X["（不进主链）"]
```

### 1.2 目标链路

```mermaid
flowchart LR
  D["nadir 深度 10 Hz（含噪声）"] --> P["nadir_projection（纯深度几何）"]
  T["/agc/targets + /agc/ground/odom"] --> P
  P -->|"/agc/obstacle_footprints (nadir_depth)"| M["map_adapter（双源 0.25 m 证据层 + 保守合并）"]
  LI["/agc/car_lidar/points 10 Hz（含噪声）"] --> M
  LI -->|"直连原始点云（零中转）"| S["ground_safety_filter（地图 ∨ 激光单调否决）"]
  M -->|"/agc/map 2 Hz + ground_snapshot + source_status"| PL["Hybrid A* 规划（含 ADR-0048(u) 未知前沿）"]
  M -->|"/agc/map + ground_snapshot + source_status"| S
```

### 1.3 问题清单

| # | 问题 | 现行依据 | 后果 |
|---|---|---|---|
| ① | 前端用 Gazebo 真值语义标签挑障碍像素（标签 10 = 静态障碍，11 = 地面车） | [ADR-0035](adr/0035-perception-map-representation-and-unknown-policy.md#top) (r)、[ADR-0063](adr/0063-ground-start-self-occlusion.md#top) 1 | 「前端作弊、后端苦干」：分割完美掩盖了后端稳健性的真实表现 |
| ② | 车体激光被架空；安全层只读 `/agc/map` | [ADR-0009](adr/0009-perception-truth-derived-and-vision-path.md#top) (c)、[ADR-0045](adr/0045-ground-safety-layer-self-owned.md#top) | `< 0.24 m` 细杆全盲（0045 已自登记为能力退化）；无人机失联 / 大前倾 → `/agc/map/valid=false` → 车停死；安全层吃 2 Hz 地图 + 0.5 m 量化的延迟与误差 |
| ③ | `min_hit_points_per_cell(3)` 等门槛沿用 0.5 m 时代 | 0035 (y)(z) 已登记「未重新标定」 | 见 第 4.4：真正的漂移是「按点数计 → 随高度漂移」和「跨格碎片被逐格门槛吞掉」 |
| ④ | 纯 2D 压扁、无动态层 | 0035 不做物体级跟踪 | 当前场景下真正的动态体只有目标无人机（第 3.3）；「上宽下空」在 `yard` 真实存在（第 3.6） |

### 1.4 当前场景与平台的关键几何事实（据 `src/agc_sim/config/maps/*.yaml` 与车模）

| 项 | 数值 | 影响 |
|---|---|---|
| 己方机跟踪高 / 目标机巡航高 | 14.0 m / 12.0 m（`sparse_map`、`dense_map`、`yard`） | 目标机在己方机下方 2 m，可能进入下视画幅 |
| `yard` 最高建筑 | `admin_block` 10.55 m | 与目标机高度只差 ~1.45 m，**不能**单靠高度上限把目标机切掉 |
| `yard` 细杆 | `tank_farm_e` 内 0.12 × 0.12 × 6.4 m 独立立柱（世界约 (38, 4.8)） | 现行相机链看不到（< 0.24 m），是现成的细杆回归点 |
| `yard` 低障碍 | `admin_block_part11` 台阶 3.6 × 1.2 × **0.3 m** | 地面切割阈值必须 < 0.3 m |
| `yard` 悬空结构 | `pipe_rack_e`：管道底 1.14 m，墩间净距 3.1 m | 车身顶 ~0.48 m，物理可从管下通过；正下视会标成占据（过度阻挡，方向安全） |
| `sparse_map` / `dense_map` | 障碍高 0.6–3.0 m，无细杆、无低障碍 | 主压力图不受低 / 细障碍影响 |
| 车体碰撞盒 | 1.0074 × 0.5709 m；激光 `car/lidar_link` z = 0.48 m | 激光装在车顶 |
| 载荷（无 collision，有可视几何） | 网面 z = 1.60 m、外伸 1.0 m；发射器 z = 0.30 m | 深度相机看得见；激光下倾束近处可能打到发射器 |
| 激光规格 | `gpu_lidar` H 360 束 / 1°，V 16 线 ±15°（2° 间隔），0.2–20 m，10 Hz；**现未配噪声** | 仿真里当前误差为零；`/agc/car_lidar/points` 已在 `bridge.yaml` 桥接 |
| 制动 | `v_max = 1.5 m/s`，`a_brake = 3.2754 m/s²` ⇒ 制动距离项 `v²/2a ≈ 0.34 m` | 用于延迟预算与降级限速推导（第 5.1、第 5.3、第 8） |

---

## 2. 目标与非目标

### 目标

1. 在线链路**不再读取**任何 Gazebo 语义标签；标签只保留给**离线评价真值**。
2. `< 0.24 m` 细杆、近距盲区进入规划地图与安全层视野。
3. 安全层获得与相机链**进程级和失效模式都独立**的直连激光否决通道。
4. 证据门槛改成物理量，按源分别标定；同批补齐深度与激光噪声模型。
5. 空中感知断流或大前倾时，车可在激光已证明的局部自由区内降级推进，不因相机单源失效而停死。

### 非目标（本轮登记边界，不实现）

- 物体级跟踪 / 通用动态障碍层（当前没有地面动态障碍场景）。
- 2.5D 高度区间栅格（`pipe_rack_e` 过度阻挡先登记）。
- 无人机自身避障的感知改造（hc-10 的空中自避障不在本计划内）。

---

## 3. 相机前端：语义掩码 → 深度几何掩码

### 3.1 管线

```mermaid
flowchart LR
  D["深度帧（含噪声）"] --> B["像素→世界点（camera_geometry.hpp，不变）"]
  B --> G["逐帧地面高度估计"]
  G --> H["相对高度掩码 h_rel > h_min"]
  H --> E1["扣自车 3D 包络（含载荷）"]
  E1 --> E2["扣目标无人机（/agc/targets 球）"]
  E2 --> C["CC → 屋顶带 → 碎片合并 → 实例层（全部不变）"]
  C --> F["/agc/obstacle_footprints（source=nadir_depth）"]
```

改动面集中在 `nadir_projection.cpp` 的掩码生成（现行约 L400–L470 读 `labels_map` 的那段），下游 CC / 屋顶带 / 碎片合并 / 实例 / log-odds **全部复用**。

### 3.2 地面估计（不用固定绝对高度）

- **为什么不用固定 z 阈值**：点的世界 z = 机体 z − 深度投影，无人机 z 估计偏差会让整帧地面整体上浮 / 下沉，固定阈值一偏就要么吞掉 0.3 m 台阶、要么把整片地面画成障碍。
- **做法**：逐帧对点池 z 做直方图，取**最低的显著峰**（不是全局众数——己方机悬停在大屋顶上方时，众数可能是屋顶），并用「机体 z 估计 ± 容差」做先验窗；画幅分块（4×4）各估一个地面高、取中位，抗局部遮挡。
- `h_min`（地面切割阈值）物理含义 = **车能压过去的最大高度**，下限由 第 6 的噪声标定推导得出，上限必须 < 0.3 m（`yard` 台阶）。初值 0.15 m，最终值由噪声扫描确定。
- 需核查：`layered` 地表的装饰族模型若有厚度，必须低于 `h_min`。

### 3.3 目标无人机排除

- 目标机巡航 12 m、己方机 14 m，目标机进入画幅时深度约 2 m，相对高 ~12 m，会被几何掩码当成一根「高柱」，并在 log-odds 层留下沿其地面投影的**残影带**。
- **单靠高度上限不可靠**：`yard` 建筑顶 10.55 m 与目标机仅差 ~1.45 m，且 `cruise_alt_m` 是相对 episode 原点的量。
- **主方案**：用 `/agc/targets`（`gt_adapter` 带噪真值通道，任务本来就在用的合法输入）给出的位置 + 不确定度，扣除半径 `r_uav + k·σ` 的 3D 球内点。
- **兜底**：目标估计过期（超 `ref_max_age_s`）时，对「相对高 > `cruise − Δ`」的近相机团块整体不进 hit；启动期断言 `h_max_map + 余量 < cruise − Δ`，不满足即拒绝启动（与现有 `flight_altitude` 守护断言同一风格）。
- 目标机下方被它遮挡的地面像素按**遮挡**处理（`point_class = 4`），**不 carve**。

### 3.4 自车排除（替代语义标签 11）

- 3D 包络 = 车体碰撞盒 + 激光支架 + **载荷可视几何**（网面 z = 1.60、外伸 1.0 m，发射器 z = 0.30），外扩一个小余量；几何尺寸从 `agc_car.sdf.xacro` 单一来源派生，不在感知里手抄常数。
- 车位姿按**深度帧时戳插值**（与无人机位姿同一套环形缓冲，位置线性、姿态球面），超容差丢帧。理由：1.5 m/s × 0.15 s = 0.225 m，足以让车边缘漏成障碍 → `start_not_free`。
- [ADR-0063](adr/0063-ground-start-self-occlusion.md#top) 的快照 / 位图 / 误差带机制**不变**，只换「自车点」的来源；0063 已规定「车体已占据的格自身即证据（新鲜里程计 + 车体矩形）」，相机自车观测原本只用于「外部障碍与车体同格重叠」的判别——3D 包络内的外部点物理上只可能是碰撞，该判别可直接取消。

### 3.5 语义标签的去向

- 在线链路删除 `labels_map` 订阅、`label_id_`、`kSelfOcclusionLabel`、`depth_pair_tolerance_s` 中「标签 ↔ 深度」配对与位移补偿逻辑（0035 (q)(y) 相应条款随之删除）。
- Gazebo `Label` 插件**保留**，`/seg/labels_map` 只给离线评价器做真值（precision / recall / `missed_danger`），不得被任何在线节点订阅——加 L2 静态闸门守护。

### 3.6 已知边界（如实登记）

- 悬空结构（`pipe_rack_e`）：相机看到顶面 → 占据，过度阻挡、方向安全。
- 墙与屋顶同 z 不可分（0035 (d) 原边界不变）。
- 深度边缘飞点：沿用 `depth_edge_m`。

---

## 4. 车体激光进入感知地图

### 4.1 为什么必须进地图（不能只进安全层）

只让安全层看见细杆、规划器看不见，会出现「规划穿杆 → 安全层停车 → 重规划仍穿杆」的死循环，最后落到 [ADR-0054](adr/0054-ground-stuck-recovery-and-bounded-stop.md#top) 的卡死恢复。规划器必须通过地图知道激光看到的东西。

### 4.2 预处理与包边界方案（已拍板）

遵循 [包边界](conventions/包边界.md#deps) 铁律：**禁止业务库互链**（编译期链接库仅允许 `agc_air` / `agc_ground` → `agc_control`），**不新增第 10 个包**。

因此 **不** 跨包共享编译库，也 **不** 增加中转过滤节点（避免额外一跳 DDS 延迟和进程耦合），采用 **「各自直连原始点云 + 参数单一来源 + 静态一致性闸门」**：

| 消费者 | 所在包 | 订阅 | 做什么 | 头文件位置（零 ROS 依赖、可脱离 ROS 单测） |
|---|---|---|---|---|
| 感知地图 | `agc_perception` | `/agc/car_lidar/points` | 自车 3D 剔除 + 高度带 + **地面回波识别 + 自由段反传感器模型 + odom 插值转世界系** | `agc_perception/include/agc_perception/car_lidar_geometry.hpp` |
| 安全层 | `agc_ground` | `/agc/car_lidar/points` | **仅车体系** AABB 自车剔除 + 高度带 `[h_min, h_top + margin]` + 短时记忆 + 制动扫掠（约 30 行过滤逻辑，无需世界变换与地面自由段） | `agc_ground/include/agc_ground/lidar_safety_filter.hpp` |

- **单一来源与防漂移**：自车 3D 包络（车体 + 载荷）和 `h_min` / `h_top` 由 `agc_car.sdf.xacro` 派生，通过统一参数注入两侧；新增 L2 pytest 一致性闸门校验两侧配置与 `agc_car.sdf.xacro` 数值一致（与 ADR-0063 守护 `self_filter_margin_m == footprint_margin` 同一做法）。
- 收益：零包边界修改、零中转延迟、安全层与 `agc_perception` 进程级故障完全隔离。

### 4.3 激光反传感器模型（与相机分开）

**占据**：每格每扫描一次 hit（逐格去重，沿用 0035 (o)）；激光精度高，单格 1 点即可进 hit，仍需跨地图帧确认（`lidar_min_hits_for_occupied` 独立标定，初值 2）。

**自由——必须带高度限定**：一束水平光扫 20 m 没碰到东西，只证明 0.48 m 高度上是空的，不证明没有低障碍。正确的自由证据来自**下倾束的地面回波**：

- 车顶 0.48 m、俯角 θ 的光束在 `d_g = 0.48 / tanθ` 处落地。若它真的打到地面（`h_rel < h_ground_tol`），则对 `d < d_g` 的每一点，**没有高于 `0.48·(1 − d/d_g)` 的障碍**。
- 要证明「没有高于 `h_min` 的障碍」，只能取 `d ∈ [d_g·(1 − h_min/0.48), d_g]` 这一段打 free。

`h_min = 0.15 m` 时各下倾线可证明的自由环：

| 俯角 | 落地距离 `d_g` | 可证自由段 |
|---|---|---|
| 15° | 1.79 m | 1.23–1.79 m |
| 13° | 2.08 m | 1.43–2.08 m |
| 11° | 2.47 m | 1.70–2.47 m |
| 9° | 3.03 m | 2.08–3.03 m |
| 7° | 3.91 m | 2.69–3.91 m |
| 5° | 5.49 m | 3.77–5.49 m |
| 3° | 9.16 m | 6.30–9.16 m |
| 1° | 27.5 m（超量程） | — |

⇒ 静止时激光可证自由区 ≈ **1.23–5.49 m 连续 + 6.30–9.16 m**，5.49–6.30 m 环缝在车移动 0.8 m 后即填补；更远的自由仍靠相机。水平分辨率 1°：9 m 处弧长间距 ~16 cm，对 0.25 m 格足够。

**近距盲环**：高 `h` 的障碍在 `d < (0.48 − h)/tan15°` 内看不见（h = 0.3 → 0.67 m；h = 0.15 → 1.23 m），且车身会遮挡部分近距下倾束。靠「远处先看见 + 地图记忆 + 安全层短时记忆」覆盖（第 5.3）。

### 4.4 证据门槛重标定（问题 ③ 的实质）

- 3 个点覆盖的物理面积 = `3·GSD²`，与格子大小无关；真正的漂移有两处：
  1. **按点数计 → 随飞行高度漂移**（与 0035 (e) 修过的 `min_area_px` 同一类毛病）；
  2. **小障碍跨格时**，四个 0.25 m 子格各自都不到 3 点，整体被吞掉。
- 改法：
  - 相机：`min_hit_points_per_cell` → `min_hit_area_m2`，每帧按 GSD 换算点数；支持判定改在 **3×3 邻域**累计（不用对齐的 2×2，避免边界对齐依赖），本格至少 1 点。
  - 激光：独立参数族（`lidar_*`），不与相机共用任何门槛。
  - `instance_confirm_hits` 等实例参数按 0.25 m 证据层重标（0035 (z) 已登记的同一项）。
- 标定方法见 第 7.2。

### 4.5 多源合并：分层存、保守合

**不把两个源写进同一个 log-odds 格**：细杆周围的地面像素会把那一格 carve 成 free，激光又打回 occupied，两者每帧拉锯，正是 0035 想消灭的翻转。

- 证据层拆成两份同几何的 `LogOddsGrid`：`cam`（0.25 m）与 `lidar`（0.25 m），各自生命周期参数。
- 逐细格合并：

| `cam` \ `lidar` | unknown | free | 有证据未过门限 | occupied |
|---|---|---|---|---|
| **unknown** | unknown | free | 有证据 | occupied |
| **free** | free | free | 有证据 | occupied |
| **有证据未过门限** | 有证据 | 有证据 | 取大 | occupied |
| **occupied** | occupied | occupied（悬空结构 → 过度阻挡，登记） | occupied | occupied |

- 合并后的细格再走 0035 (u) 的「占据 > 有证据 > 未知 > 自由」派生 0.5 m 规划层，下游 `/agc/map` 五档语义**完全不变**。
- `/agc/map/cell_meta` 增加来源位（cam / lidar / both），`/agc/map/evidence` 可按源分别发布以供评价。
- `ObstacleFootprintArray.source` 取值：`nadir_depth` / `car_lidar`。

---

## 5. 地面安全层：直连激光

### 5.1 为什么直连激光比「只读地图」更好

| 维度 | 只读 `/agc/map` | 直连激光 |
|---|---|---|
| 延迟 | 2 Hz 发布（≤ 0.5 s）+ 感知链路（≤ 0.15 s）⇒ 最坏 ~0.65 s，1.5 m/s 下 **~1.0 m** 行程 | 10 Hz（≤ 0.1 s）⇒ **~0.15 m** |
| 精度 | 0.5 m 规划格 + `footprint_margin 0.3536` | 厘米级连续几何，**在车体系判定不受 odom 误差影响** |
| 细杆 | 看不到（< 0.24 m） | 近距可见（5 m 处束距 8.7 cm） |
| 失效模式 | 与规划共用同一条相机链：无人机失联 / 大前倾 / `map_adapter` 卡顿时**同时失效** | 独立传感器、独立进程、零中转——最后一道防线不与主感知共享失效模式 |

### 5.2 仲裁规则：直连激光只能收紧，放行只走地图

- 否决 = `地图判阻挡` **或** `激光判阻挡`。激光直连通道**永远不能**把地图的 occupied / unknown 放行。
- 「把未知变可走」只发生在地图里（第 4.5 的 lidar free 证据），规划与安全层看到同一个放行答案，不形成第二个「放行」真相源。
- 保住了 0045 想守护的本质（不存在两套互相矛盾的放行依据），把「单一输入」修订为「单一放行源 + 多源单调否决」。

### 5.3 安全层侧的激光判定与失效降级（已拍板）

1. 直接订阅 `/agc/car_lidar/points`（`SensorDataQoS`），用 `lidar_safety_filter.hpp`（零 ROS 依赖）在车体系做 AABB 自车剔除 + 高度带 `[h_min, h_top + margin]`。
2. **短时记忆**：保留最近 `T_mem`（初值 2.0 s）的障碍点，每拍用 odom 相对位移变到当前车体系（2 s 内 odom 漂移可忽略）。理由：低障碍进入近距盲环（0.67–1.23 m）后，无状态判定会把它「忘掉」，停车后再起步就会压上去。更长的记忆由地图 lidar 层承担。
3. **制动扫掠**：与现行地图侧同一套制动模型（`s_brake = |v|·t_react + v²/(2·a_brake)`），对连续几何点做车体扫掠多边形包含判定；三档顺序 `紧急 < 碰撞 < 安全`（hc-2）不变。激光通道的外扩余量可独立配置（默认小于地图侧 `0.3536`，按激光噪声 + 车体定位余量标定，避免无谓误停）。
4. **激光断流降级（已拍板：退回地图 + 降级限速）**：
   - 判据：连续 > `lidar_max_age_s`（0.3 s）无新帧或整帧点数异常。
   - 行为：若 `/agc/map/valid == true`（相机地图仍新鲜），**不停车**，退回只读地图（现行已验收基线），**同时把输出线速度钳位至 `v_max_lidar_degraded`**（初值 **0.8 m/s**：按 2 Hz 地图最坏 0.65 s 延迟反推，最坏停距 `0.8×0.65 + 0.8²/(2×3.2754) ≈ 0.62 m`，保持在安全余量内）。
   - `/agc/ground/safety_status` 如实记录 `lidar_stale=true` 与限速原因。
   - 若激光断流 **且** 地图失效（`/agc/map/valid == false`），立即归零停车。

### 5.4 需要修订的 0045 条款

- 将「**禁止**订阅 scan / 点云」改为「允许直连订阅车体 3D 激光点云作为**单调否决**输入；允许有界短时点记忆（不是平行栅格、不参与放行）」。
- 删除「细杆不再进入安全层视野」的能力退化登记，改为激光通道可见性边界（近距盲环、高度带、20 m 量程）及激光断流限速规则。

---

## 6. 噪声与诚实性（已拍板：同批加噪）

去掉标签后，Gazebo 深度与激光仍是理想测量。本批同时补齐噪声模型，并保留零噪声开关仅用于单测与对照基准：

| 传感器 | 模型 | 参数 | 说明 |
|---|---|---|---|
| 车体激光 | `agc_car.sdf.xacro` `gpu_lidar` `<noise>` 高斯 | `mean=0.0`, `stddev=0.015 m` | 对应 VLP-16 级 ±3 cm（2σ） |
| 下视深度 | 距离相关高斯 `σ(d) = σ_0 + k_d · d`（注入 `nadir_projection` 输入端，单点可配） | 默认 `σ_0 = 0.01 m`，标定扫描 `k_d ∈ {0.5%, 1%, 2%}` | 14 m 深度下 1% ≈ 0.14 m，直接决定 `h_min` 下限 |

- `h_min` 不手填：由噪声扫描得出 `σ_z`（深度噪声竖直分量 + 地面估计残差），按 `h_min = max(h_clearance, k·σ_z)` 推导并登记。
- 若选定噪声档下相机检不出 `yard` 的 0.3 m 台阶，如实登记为相机能力边界（激光仍能稳定检出）。

---

## 7. 验证

### 7.1 场景与判据

| 场景 | 验证什么 | 判据 | 模式 |
|---|---|---|---|
| `sparse_map` / `dense_map` A/B（标签链 vs 几何链，同 seed） | 去标签不劣化 | 覆盖率 / 误覆盖率 / IoU / `missed_danger` / 稳定性主判据与现行同口径对比；`missed_danger` 不得上升 | headless 统计 + GUI 等价核验（hc-3） |
| `yard` 起步 | 自车排除替代标签 11 | 起步成功、`start_not_free` / `start_evidence_missing` 次数、原始碰撞 = 0 | **GUI**（关键场景） |
| 目标机残影 | 第 3.3 | 目标机地面投影 ±r 内、非真值的 occupied 细格数 ≈ 0 | headless |
| `yard` 细杆 `tank_farm_e` 0.12 m 立柱 | 激光进地图 + 安全层 | 杆在 lidar 层出现 occupied；车绕杆或停住，碰撞 = 0 | **GUI** |
| `yard` 0.3 m 台阶 | 低障碍 + 盲环记忆 | 台阶被标出；停车后再起步不压台阶 | **GUI** |
| `yard` 管廊 `pipe_rack_e` | 悬空结构边界 | 预期过度阻挡（不通行），登记即可，不作失败 | GUI 取证 |
| 合成细杆台架（按 `map-design` 技能过几何闸门） | 0045 登记的「车对立柱」快速回归复活 | 安全层在 `s_brake` 内停住 | headless |
| 安全层延迟 | 第 5.1 | 障碍进入量程 → 首个否决的时延分布：直连激光 vs 只读地图 | headless |
| 激光断流注入 | 第 5.3 第 4 条 | 退回地图 + 限速 `v_max_lidar_degraded` + `lidar_stale=true`、零碰撞、不崩 | headless |
| **空中感知断流 / 大前倾降级**（阶段四） | 第 8 | 停相机或注入大前倾 > 2 s，目标仍有效：`/agc/map/source_status` 切 `LIDAR_ONLY`、车不停死、在 `v_max_cam_degraded` 下持续朝目标推进、零碰撞；恢复相机后无缝回 `FULL` | **GUI** + headless |
| **双源全断负例**（阶段四） | 第 8 | 同时停相机与激光：`/agc/map/valid=false`、1 拍内归零停车 | headless |

### 7.2 门槛与噪声标定方法

- 在 `sparse_map` 与 `yard` 上扫 `min_hit_area_m2`、`h_min`、`k_d`、激光 `lidar_min_hits_for_occupied`，以**离线标签真值**算 `missed_danger`（主）与 `over_blocked`（次），选「`missed_danger` 不劣于现行」前提下 `over_blocked` 最小的点。
- 预登记判据在取数前冻结；既有六项 `GATES` 不动（0035 (x)）。
- 每组至少重复 3 次（0035 已登记 IoU / 覆盖率余量不足、单次通过不算达标）。

### 7.3 资源

- 激光 360 × 16 = 5760 点 / 帧 × 10 Hz，处理成本极低；相机链去掉标签后少一路 1152² 图像订阅与配对，预期 CPU 下降。由 `run_logger` 的 `resource_metrics` 实测对比。

---

## 8. 阶段四：空中感知断流 / 大前倾的纯激光降级（正式纳入本计划末尾）

> 现行代码查证结果：**[ADR-0048](adr/0048-ground-hybrid-astar-se2-planner.md#top) (u) 已经实现了「目标在未知区 → 沿已观测自由区搜到前沿、末端截断在可停视界（`commit_unknown_scan_m`）之前、发布 `kBestApproach` 部分路径」**。因此降级不需要重新发明局部前沿规划，只需打通「地图源有效性拆分 + 过期策略 + 消费侧距离门限核查 + 降级限速」。

### 8.1 精确触发边界（区分「感知断流」与「目标丢失」）

| 相机感知 | 车体激光 | 任务目标 (`goal_info`) | 期望行为 |
|---|---|---|---|
| 正常 | 正常 | 有效 | `FULL`：全速 1.5 m/s，双源融合 |
| 正常 | 断流 | 有效 | `CAM_ONLY`：退回只读地图 + 限速 `v_max_lidar_degraded`（0.8 m/s，第 5.3） |
| **断流 / 大前倾连续丢帧** | **正常** | **有效** | **`LIDAR_ONLY`：纯激光局部自由区推进 + 限速 `v_max_cam_degraded`（本节）** |
| 任意 | 任意 | **无效** (`valid=0`) | 立即停车（按 ADR-0013，无目标不乱跑） |
| **断流** | **断流** | 有效 | `INVALID`：`/agc/map/valid=false`，立即停车 |

### 8.2 四项具体改动

1. **地图有效性按源拆分（`map_adapter`）**：
   - 内部独立跟踪 `cam_valid`（`nadir_depth` 距今 ≤ `cam_source_max_age_s = 1.0 s`）与 `lidar_valid`（`car_lidar` 距今 ≤ `lidar_source_max_age_s = 0.5 s`）。
   - `/agc/map/valid` 语义升级为 `cam_valid || lidar_valid`（兼容全部既有订阅者，不改消息 ABI）。
   - 新增状态话题 `/agc/map/source_status`（`transient_local`，`mode` / `cam_valid` / `lidar_valid` / `cam_age_s` / `lidar_age_s`），供安全层、规划器与 `run_logger` 消费和审计。
2. **相机历史层的诚实过期策略**：
   - `cam_valid == false` 时，相机层停止更新；连续断流超过 `cam_free_expire_s`（初值 **5.0 s**）后，将相机层的 `free` 格退回 `unknown`（不再担保 5 秒前看过的空地现在仍空），但相机层已确认的 `occupied` 格保留更长（`cam_occ_hold_s`，初值 30 s，静态建筑不会凭空消失，宁保守不漏障）。
   - 车周边的自由区由激光层（第 4.3，静止连续自由带 1.23–5.49 m + 运动中持续填平的 6.3–9.2 m）实时供给。
3. **规划器与消费侧的两处耦合核查**：
   - **单步推进步长**：静止时激光连续自由带外缘约 5.49 m，扣除 `commit_unknown_scan_m`（~1.7 m）后单步可推进 ~3.8 m，足够触发一次合法的 `kBestApproach` 前沿路径；车推进 > 0.8 m 后 5.49–6.30 m 环缝自然填平，形成「走一段 → 扫一段 → 再规划一段」的滚动前进。
   - **消费侧 `approach_allow_m` 核查**：现行 `rl.yaml` 中 `path.approach_allow_m = 30 m`。当 `LIDAR_ONLY` 下车距目标 > 30 m（如 `dense_map` 40 m）时，3.8 m 前沿路径的末端仍距目标 > 30 m，可能被消费侧拒收。阶段四须核查消费侧逻辑，在 `LIDAR_ONLY` 模式下按「末端严格比起点更接近目标」放行前沿部分路径（不放松任何碰撞或未知视界检查）。
4. **降级限速（安全层统一执行）**：
   - 收到 `/agc/map/source_status == LIDAR_ONLY` 时，安全层把输出线速度钳位至 `v_max_cam_degraded`（初值 **1.0 m/s**，使 10 Hz 反应 + 制动距离 ~0.25 m 远小于激光可证自由带与 1.7 m 未知视界）。
   - `safety_status` 如实登记 `cam_degraded=true`；相机恢复连续有效 ≥ 1.0 s 后迟滞切回 `FULL`，防大前倾抖动反复切换。

### 8.3 能力边界（如实登记）

- `LIDAR_ONLY` 是**明确降级模式**，不是与空中全局视野等价的能力：缺少全局视野时规划器只能按当前局部自由区朝目标推进，在 U 型建筑或密图中可能进入局部死胡同并触发 [ADR-0054](adr/0054-ground-stuck-recovery-and-bounded-stop.md#top) 的卡死恢复。

---

## 9. 分阶段实施路线图

相机线与激光线互相独立，可并行推进；合并加噪后统一做阶段四（失联降级），最后收口 ADR 并删除本文件。

```mermaid
flowchart TD
  S0["阶段零：提交 proposed ADR 草案"] --> A1
  S0 --> B1
  subgraph 阶段一：相机去标签
    A1["1.1 几何掩码 + 地面估计 + 自车/目标机排除"] --> A2["1.2 门槛改物理面积 + 3×3 邻域 + 实例参数重标"]
    A2 --> A3["1.3 A/B 对照验收 → 删除在线标签路径 + 加静态闸门"]
  end
  subgraph 阶段二：车体激光回接
    B1["2.1 感知侧 car_lidar_geometry + 地面回波自由段"] --> B2["2.2 map_adapter 双源证据层 + 保守合并 + cell_meta"]
    B2 --> B3["2.3 安全层 lidar_safety_filter + 短时记忆 + 断流限速"]
  end
  A3 --> S3["阶段三：深度 + 激光加噪 + h_min 标定"]
  B3 --> S3
  S3 --> S4["阶段四：空中感知断流 / 大前倾纯激光降级（第 8）"]
  S4 --> S5["收口：ADR 转 accepted、删 docs/plan.md"]
```

| 阶段 | 产出 | 主要文件 | 完成判据 |
|---|---|---|---|
| **阶段零** | 0035 / 0045 / 0009 / 0063（及 0013 / 0048 视需要）的 `proposed` 草案 | `docs/adr/` | 草案自足闸门通过 |
| **阶段 1.1** | 几何掩码、地面估计、自车 3D 包络、目标机排除 | `nadir_projection.cpp`、`nadir_geometry.hpp`、`camera_geometry.hpp`、`perception.yaml` | 台阶 / 屋顶 / 目标机 / 自车 / 地面偏置单测绿；`yard` GUI 起步通过 |
| **阶段 1.2** | `min_hit_area_m2`、3×3 邻域支持、实例参数按 0.25 m 重标 | `log_odds_grid.hpp`、`map_adapter.cpp` | 第 7.2 扫描登记 |
| **阶段 1.3** | 删除在线标签订阅与配对代码；离线评价器保真；L2 防复活静态闸门 | `perception_bringup.launch.py`、`bridge.yaml`、`scripts/checks/` | A/B 判据 3 次重复通过 |
| **阶段 2.1** | 感知侧激光几何库（自车剔除 / 高度带 / 地面回波自由段）+ 一致性闸门 | `car_lidar_geometry.hpp`、`scripts/checks/self/` | 自由段公式与自车过滤 gtest 绿；参数一致性 pytest 绿 |
| **阶段 2.2** | lidar 0.25 m 证据层、合并表、cell_meta 来源位 | `map_adapter.cpp`、`multi_res_grid.hpp`、`PerceptionCellMeta.msg` | `tank_farm_e` 细杆与 0.3 m 台阶进入 `/agc/map`；五档全出现 |
| **阶段 2.3** | 安全层直连激光 + 2 s 短时记忆 + 断流退回地图与限速；退役 2D `scan_self_filter` | `lidar_safety_filter.hpp`、`ground_safety_filter.cpp`、`ground.yaml` | 延迟对比、细杆停车、盲环再起步、断流注入全通过 |
| **阶段三** | 激光 + 深度加噪、`h_min` 推导标定与能力边界登记 | `agc_car.sdf.xacro`、`nadir_projection.cpp`、`perception.yaml` | 第 7.2 扫描 3 次重复通过 |
| **阶段四** | 按源拆分有效性、相机层诚实过期、`approach_allow_m` 核查、`LIDAR_ONLY` 降级限速 | `map_adapter.cpp`、`ground_safety_filter.cpp`、`hybrid_astar_se2_planner.cpp`、`run_logger` | 中途断相机 / 大前倾 GUI 推进零碰撞；双源全断 1 拍停；恢复回 `FULL` |
| **收口** | ADR 更新为 `accepted`，物理删除 `docs/plan.md` | `docs/adr/`、`docs/plan.md` | L1 + L2 回归全绿 |

---

## 10. 已拍板决策汇总

| # | 议题 | 裁定 | 理由 |
|---|---|---|---|
| D1 | 感知消费车体点云（推翻 ADR-0009 旧否决） | **同意** | 口径明确为「几何占据建图，不做目标检测」 |
| D2 | 安全层输入 | **地图 + 直连车体激光单调否决** | 延迟降 6 倍（0.65 s → 0.1 s）、车体系厘米级无 odom 误差、与相机链失效模式独立；放行仍只走地图 |
| D3 | 传感器噪声 | **同批加噪**（激光 σ=1.5 cm，深度距离相关高斯扫描） | 避免从「标签作弊」退化为「零噪作弊」，`h_min` 由噪声推导 |
| D4 | 激光断流时安全层行为 | **退回只读地图 + 降级限速（初值 0.8 m/s）** | 保任务不闪断停死，同时补偿 2 Hz 地图延迟增长与细杆失明 |
| D5 | 激光预处理归属（包边界） | **各自直连原始点云 + 单一参数源 + L2 一致性闸门** | 遵守[包边界](conventions/包边界.md#deps)「禁止业务库互链、不扩包清单」，且零中转延迟、进程级故障隔离 |
| D6 | 动态层 / 2.5D 悬空结构 | **本轮只登记边界，不实现** | 目标机用排除解决；`pipe_rack_e` 过度阻挡方向安全 |
| D7 | 空中感知断流 / 大前倾降级 | **纳入本计划阶段四（最后阶段，不做遗漏）** | 直接复用 ADR-0048 (u) 未知前沿规划，补齐源有效性拆分、历史过期与降级限速 |

---

## 11. 将要修订的 ADR（收口时并入，随后删除本文件）

| ADR | 改什么 |
|---|---|
| [ADR-0035](adr/0035-perception-map-representation-and-unknown-policy.md#top) | (r) 相机接入改为深度几何链；新增「深度几何掩码 / 地面估计 / 目标机排除」与「多源证据层、合并与源有效性」；(y)(z) 门槛改物理面积并按 0.25 m 重标；删除标签↔深度配对条款；(m) 改指新的自车来源 |
| [ADR-0045](adr/0045-ground-safety-layer-self-owned.md#top) | 输入改为「地图 + 车体 3D 激光单调否决」；允许有界短时点记忆；新增 `lidar_stale` 与 `LIDAR_ONLY` 两档降级限速；改写可见性边界 |
| [ADR-0009](adr/0009-perception-truth-derived-and-vision-path.md#top) | (c) 障碍可见性归「相机深度几何 + 车体激光」；改写「感知不消费点云」及对应否决项（明确边界为几何占据、非目标检测） |
| [ADR-0063](adr/0063-ground-start-self-occlusion.md#top) | 自车识别改为 odom + 3D 包络（含载荷），删除语义标签 11 依赖 |
| [ADR-0048](adr/0048-ground-hybrid-astar-se2-planner.md#top) / [ADR-0013](adr/0013-ground-planning-path-contract.md#top) | 若阶段四需在 `LIDAR_ONLY` 模式下放宽消费侧 `approach_allow_m`（30 m）对远距前沿部分路径的截断，按需补充条款 |
| [ADR-0007](adr/0007-scene-geometry-single-source-and-layout.md#top) | 若新造合成细杆回归台架，按场景几何单一来源登记 |
