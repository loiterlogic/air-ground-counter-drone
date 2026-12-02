<a id="flight-altitude"></a>
<a id="top"></a>
# 飞行高度分层与按地图定高

> **Status**：accepted（2026-11-18；来源 [ADR-0007](../../docs/adr/0007-scene-geometry-single-source-and-layout.md#top)、[ADR-0007](../../docs/adr/0007-scene-geometry-single-source-and-layout.md#top)、[ADR-0010](../../docs/adr/0010-safety-thresholds-and-failsafe.md#top)、[ADR-0015](../../docs/adr/0015-link-loss-authorization-and-confirmation.md#top)）
> **适用范围**：高度的语义分层、参考来源约束、按地图定高的**落地规则**。判据推导与决策理由见各 ADR；**现行数值只存在于地图几何文件的 `flight_altitude` 与 `air.yaml`**，本文不复述。

<a id="layers"></a>
## 1. 高度的语义分层（每层一个来源，禁止互相冒充）

| 层 | 名称 | 唯一来源 | 基准 | 谁写 | 谁读 |
|---|---|---|---|---|---|
| **L0** | 世界 ENU z | Gazebo world `agc_world`（+z 向上） | m，绝对 | 物理引擎 / 场景复位 | 位姿、TF、`/agc/gt/*`、安全层、日志 |
| **L1** | 局部 NED | PX4 EKF2 local origin。`target_driver` 以首次复位提交后的有效 odom 建立起飞原点 | m，**向下为正** | PX4 | `px4_adapter`（转 ENU）、`target_driver`（发 setpoint） |
| **L2a** | 目标机巡航高度 | `target_driver.cruise_alt_m`（场景显式声明） | 相对 L1 原点的上升量 | `scenarios.yaml` | `target_driver` |
| **L2b** | 己方机跟踪高度 | `standoff_follower.height`（运行期由地图派生） | 世界 ENU z（绝对） | 地图 `flight_altitude` | `standoff_follower` → `/agc/air/tracking_ref` |
| **L2c** | 己方机起飞高度 | `takeoff_controller.takeoff_altitude_m`（运行期由地图派生） | 相对起飞时刻机体高度 | 地图 `flight_altitude` | `takeoff_controller` |
| **L2d** | 预设轨迹几何高度 | `trajectory_tracker.traj.height` | 层高基准（`z_offset_` 由接管时刻实测） | `air.yaml` | `trajectory_tracker` 的兜底参考 |
| **L3** | AGL / 真高 | **本项目不具备** | — | 无 | 无 |

- **L3 没有唯一来源**：本仓任何「高度」都**不是**真高，文档**不得**称 AGL。
- **L2a 不是世界高度**：`cruise_alt_m` 是相对 episode 原点的上升量；世界放置值另有其家，**不叠加**。
- **L2a 唯一权威输入 = `cruise_alt_m`**：`alt_m` 为弃用别名（仅在未显式给出时生效）；两者同时显式且不等、或都缺 → **拒绝启动**。manifest 须记 `effective_params.cruise_altitude` 与 `world_enu_absolute: false` / `stacks_on_spawn_z: false`。
- **L2d 只有兜底意义**：参考优先级 `tracking` > `hold` > `base`；主任务场景禁用预设轨迹后，L2d 不决定飞行高度。
- **`acquired_` 判据 = 连续新鲜**：须连续满足新鲜度才置位，任一拍失新鲜即清零；「一帧看见」不等于「已确认」。

<a id="no-fixed-trajectory"></a>
## 2. 主任务场景禁用预设轨迹（**硬规则**）

1. **主任务场景不得选择任何预设固定轨迹作为己方机参考来源**；载体是 `air.yaml` 的 `trajectory_tracker.trajectory_plugin`。
2. **不是删插件**：插件保留，供流程验证 / 回归基线；禁止的是在主任务场景里选它们。
3. 主任务场景的己方机参考**必须由任务 / 感知驱动**：`/agc/targets` → `standoff_follower` → `/agc/air/tracking_ref` → `trajectory_tracker`（插件仅兜底）→ LQR → PX4。
4. **兜底插件必须是不产生运动的实现**（`HoverTrajectory`，保持接管位置、无速度前馈），**不得**让任何预设运动轨迹留兜底位；选悬停后 `traj.*` 全部失效。

**落地**：`scenarios.yaml` 与 `air.yaml` 同名节点段做通用合并；`observe_yaw_mode` 只有**场景 > `air.yaml`** 两级，无 run 级 CLI 覆盖口。

**浅合并坑（必须避开）**：合并用 `dict.update()`，不是深合并；改一个叶子键须写全该段，或走派生注入。

**守护**：`src/agc_task/test/test_scene_config_invariants.py` 三条——① 场景实际生效值必须在「不产生运动」白名单内；② `air.yaml` 缺省值本身不得是预设轨迹；③ 显式 `usage=flow_validation` 放行。

<a id="rule"></a>
## 3. 定高判据（只给形式，现行值见地图文件）

定高必须同时满足下列判据；不满足时**不得单方面取舍**，交用户裁定。

| 编号 | 判据（形式） | 落点 |
|---|---|---|
| **K1** | 感知量程三维球：`√(R² − dz²) ≥ S` | 配置自洽性验算（不运行期生效） |
| **K2** | 相机垂直视场：`|dz| ≤ S·tan(vfov/2)` | 同上 |
| **K3** | 垂直净空：`h_o ≥ H_max_env + c_clear` | 地图 `own_clearance_min_m` |
| **K4** | 链路中断包络：目标高度 ≤ 带上限 | `link_loss_envelope_max_alt_m` |
| **K5** | 遮挡阴影：`h_o ≥ h_b + d_near / tan(θ)` | 相机半视场与作业区最高顶 |

- **`H_max_env` 不是全图最高障碍**：只算己方机水平可达包络内（目标位置 / 路径 ⊕ `safe_max`，流程验证场景另加所选预设轨迹足迹）。
- **K2 通常先绑定**；抬高必须同时问「抬谁的、抬多少、链路中断包络还成不成立」。
- **不得**用「提高高度」作为通用避障手段；垂直门控只覆盖「顶面在脚下」这一种情形（[ADR-0010](../../docs/adr/0010-safety-thresholds-and-failsafe.md#top) (j)）。

<a id="where"></a>
## 4. 落到配置的哪一层（避免第二份来源）

1. **声明位置**：各地图几何文件顶层 `flight_altitude` 段（五键）；地图清单以 `world_map.MAP_GEOMETRY_FILES` 为准。**不新建**独立高度文件。
2. **单一清单**：新增地图 = 清单加一行 + 一个几何文件 + 填 `flight_altitude` 五键；不另设对照表。
3. **谁消费**：launch 的 `apply_flight_altitude_air` / `apply_flight_altitude_params` 在参数合并之后、`assertions()` 之前覆盖 `standoff_follower.height`、`takeoff_controller.takeoff_altitude_m`、`target_driver.cruise_alt_m`。**地图值优先**；场景层硬编码高度会被测试判失败。`air.yaml` 同名键只作 standalone / 单测兜底。
4. **守护断言**（并入 `assertions()`，误配即拒绝运行）：`flight_altitude_derived_matches_source`、`own_height_covers_h_max_env`、`dz_within_perception_range`、`target_within_capture_envelope`。

<a id="reuse"></a>
## 5. 新地图 / 新场景的复用步骤

1. **画图**：按地图设计规范落几何；`MAP_GEOMETRY_FILES` 加一行。
2. **算 `H_max_env`**：作业包络内最高障碍（含边界余量）；目标会移动时另算移动形态。
3. **定 `h_t`**：先按场景语义定目标机高度，再验 K4；超了就停——要么不抬目标机，要么先抬链路中断包络带上限。
4. **定 `h_o`**：取 `max(H_max_env + c_clear, h_t)`，再验 K1 / K2 / K5；冲突不得单方面取舍。
5. **填 `flight_altitude` 五键**，跑几何核查。
6. **断言守护**：确认第 4 节四条断言在新地图上为 `true`。
7. **场景侧**：主任务场景设 `HoverTrajectory`；**高度不在场景层声明**（权威来源 = 地图），硬编码会被测试判失败。

<a id="camera-split"></a>
## 6. 相机几何边界（只引用）

高度被投影成位移、比例尺随下视角恶化、正俯视与目标跟踪的视场冲突，属相机能力边界，口径见 [ADR-0035](../../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top)。本文不复述几何推导。

<a id="checks"></a>
## 7. 自动核对

- `python3 -m pytest -q src/agc_task/test/test_scene_config_invariants.py`：禁用预设轨迹三条断言；
- 几何核查脚本与 `assertions()` 的四条派生断言。

<a id="air-backends"></a>
## 8. 空中执行后端

[空中独立入口](launch/air_bringup.launch.py)默认 `air_backend:=px4_uxrce`。`air_backend:=kinematic_uav` 复用起飞、悬停与控制许可逻辑，在 ROS 侧发布 ENU odom、TF 和版本化 `AirVehicleStatus`，不启动 PX4 或 uXRCE Agent，也不提供机载下视或飞行动力学证据。该入口用于无飞控联调，不替换 full 主任务的默认后端。轻量机队中的只读观测者使用独立命名空间，不授予任务控制权，见 [ADR-0020](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#fleet)。
