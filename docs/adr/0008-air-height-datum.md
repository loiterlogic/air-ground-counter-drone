<a id="top"></a>
# 空中高度基准：唯一世界 ENU z 与参考 / 生效同基准

> **结论**：空中一切高度统一回到世界 ENU z；PX4 局部 NED 只在适配器内换算；`z_offset_` 是每次接管的层高基准；对外 `base_ref` 与生效 `effective` 同一基准，并在 `tracking_status` 显式可辨。

## Status

accepted（2026-11-18）

## 背景

高度语义曾不统一：接管高度对齐使命令高度成为**相对**基准，而对外参考未加该偏移，与生效值的基准静默不同；验收又把参考 / 机体估计 / 世界真值三条曲线混用，同一误差被算出两种值。

## 决策

### (a) 唯一世界高度语义 = 世界 ENU z

- `world` frame（Gazebo `agc_world`，ENU，+z 向上）。world GT / PX4 估计 / base / effective / setpoint 五条曲线统一回到该基准表达。
- PX4 `TrajectorySetpoint` 内部为局部 NED：`z_world = -z_ned + origin_z`；速度 / 加速度为**自由矢量**、仅符号翻转（台架 `origin_pose=0` 时 `z_world = -z_ned`）。
- `z_offset_` 语义 = **层高基准**（接管时刻机体高度 − 轨迹 `h`），**非**世界原点代偿；世界原点平移由适配器 EKF 原点处理。

### (b) `base_ref` 与 `effective` 同基准且可辨

- 发布参考话题**前**对参考的**副本**加 `z_offset_` → 对外参考与生效值同一世界高度基准；下游使用的原参考不改。
- `tracking_status` JSON 追加显式字段（偏移数值 + 高度基准标识），既有字段不变 → 差异**可辨**，不靠文字约定。

## 不做什么

- **不**用 PX4 估计（`/agc/air/odom`）当「世界真值」：会把估计偏置混入真值，仍三指标混用。
- **不**新增专用 effective 诊断话题：setpoint 反变换已可忠实重建。
- **不**把 `z_offset` 做成固定参数：它是**每次接管实测**的层高基准，由 `tracking_status` 报告实测值。
- **不**用「恒速 / 轨迹形状」口径约束本基准：空中参考形状由任务与感知决定，见 [ADR-0031](0031-target-motion-and-speed-regime.md#top) 与 [飞行高度分层](../conventions/飞行高度分层与按地图定高.md#top)。

## Consequences

- **正面**：对外参考与生效值同一基准（实测基准差 P95 < 1e-7 m）；`z_offset` / `height_datum` 在 `tracking_status` 可辨；三指标分别报告，不再混用。
- **代价 / 限制**：`base_ref` 的消费者若假定旧的零偏移，须按 `height_datum` 字段读；估计偏置只作为估计指标单独统计。

## 代码位置

- 高度换算与状态：`src/agc_air/src/px4_adapter.cpp`、`src/agc_air/src/trajectory_tracker.cpp`（`z_offset_` / `height_datum`）
- 配置：`src/agc_air/config/air.yaml`（`origin_pose`、`c1.height_datum_tol_m`）
- 取证与核查：`scripts/tracking/track_err_probe.py`、`scripts/checks/check_scene_geometry.py`

## 参考

- 契约：[#hard-constraints](0020-package-boundaries-and-runtime-topology.md#hard-constraints)、[#namespace](0020-package-boundaries-and-runtime-topology.md#namespace)
- 高度分层、按地图定高与参考来源：[飞行高度分层与按地图定高](../conventions/飞行高度分层与按地图定高.md#top)
- 目标运动与速度体制：[ADR-0031](0031-target-motion-and-speed-regime.md#top)
- 感知口径与机头指向：[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)