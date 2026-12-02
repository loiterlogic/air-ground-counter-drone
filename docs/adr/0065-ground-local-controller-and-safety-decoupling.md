<a id="top"></a>
# 地面确定性局部避障控制器、安全层减速带解耦与激光射线穿透清除

> **结论**：地面侧新增零 ROS 依赖的 20 Hz C++ 确定性局部控制器 `local_dwa_se2`（经 `standalone_node` 与 `samson` 并列登记，仍只写 `/agc/ground/cmd_vel_raw`）；安全层保持线/角同比例缩放与 `d_emergency < d_collision < d_safety` 顺序不变量，通过 `enforce_lateral_escape_floor` 与动态停障边界 `d_stop_eff(v)` 恢复有效 `SLOW` 减速带；直连激光记忆新增盲环外 1D 射线穿透清除以消除动态障碍幽灵尾迹。

## Status

proposed（2026-12-01）

## 决策

### (a) 20 Hz 确定性局部控制器（`local_dwa_se2`）与职责边界

- **唯一命令口与可插拔注册**：`local_controller_node` 作为 `trajectory_trackers.local_dwa_se2`（`mode: standalone_node`）登记在 `src/agc_task/config/ground_algorithms.yaml`，在 `command_source=rl` 下与 `ground_policy_rl`（`samson`）互斥替换，唯一输出口仍为 `/agc/ground/cmd_vel_raw`（`car/base_link`），严禁绕过 `ground_safety_filter` 或链接 `nav2_*`。
- **感知与碰撞同源**：放行只读 `/agc/map/navigation`（消费 `GroundMapSnapshotView` 自车遮挡豁免，`-1`/`99`/`100` 一律作硬碰撞，绝不用激光空白覆盖地图未知格）；近场 `/agc/car_lidar/points`（0.05 m 体素去重）只作附加硬避让与排斥代价；车体包络与制动模型同源于 `safety_policy.hpp`。
- **滑移补偿与内生减速**：滚动预测引入 Husky 侧滑角速度折扣 $\eta_\omega$，结合前方走廊净空与 TTC 形成连续期望速度上界 $v_{\text{ref}}$；若全局路径上的标称前视点落入新障碍，自动沿路径前滑至越过障碍的首个自由路点，避免局部层在障碍前锁死。

### (b) 安全层 `SLOW` 解耦与动态停障边界

- **保留曲率不变的同比例缩放**：`SLOW` 仍按同一比例收缩 `(v, ω)` 以保证车体不偏离 `evaluateSweep()` 已验证的扫掠走廊。
- **解耦横向逃逸下限**：新增 `enforce_lateral_escape_floor`（C++ 结构体默认 `true` 以兼容既有黄金回放，`ground.yaml` 置 `false` 并将 `slow_min_ratio` 降至 `0.30`），在具备主动局部避障层时解除旧规则策略对 `slow_min_ratio = 1.0` 的硬锁定。
- **动态可停性主导碰撞边界**：开启 `dynamic_stop_distance` 后，在紧急净空之外计入制动距离和余量，$d_{\text{stop\_eff}}(v) = \min(d_{\text{collision}}, d_{\text{emergency}} + s_{\text{brake}}(v) + d_{\text{stop\_margin}})$。余量无法形成有效距离带时使用 `d_collision`。低速下碰撞档保持正宽度，满足 [ADR-0010](0010-safety-thresholds-and-failsafe.md#top) 的严格档位顺序。`SLOW` 继续以有效碰撞阈值为裁剪下界。
- **局部控制器共用碰撞阈值**：地面 launch 从安全层参数段向 DWA 注入同一组制动和距离参数。前向净空不足以支持当前速度窗时，优先连续选择通过扫掠校验的转向，避免反复提交会在下游硬停的前进指令。

### (c) 直连激光记忆的射线穿透清除（Ray-clearing）

- 在 `onLidar()` 写入新帧前，用当帧水平 360 扇区建立保守穿透包络 `LidarRayClearEnvelope`：某扇区存在障碍命中时以最近障碍距离扣余量封顶（防止高线束越过低矮障碍误清），无障碍命中时仅允许车体高度带以下的真实地面回波确立通透距离（忽略高空/顶棚射线）。
- 仅清除历史帧中满足 $r_q > r_{\text{blind\_min}}$（`1.8 m`）且 $r_q + r_{\text{voxel}} < r_{\text{clear}}[\text{bin}]$ 的旧点：盲环内静态细杆与被遮挡旧点保持 2.0 s 记忆，移开的动态障碍在 1 帧（≤ 0.2 s）内解除 `lidar_braking_sweep` 误停。

### (d) 受控短距倒车脱困与恢复联动

- **触发与严格前置**：仅当前向与有效原地旋转候选全部不可行，或 ADR-0054 恢复进入卡死态且前向净空不足时触发；前提为后方制动扫掠与最小退避行程在地图中全为**已知自由**且直连激光无后向阻挡（绝不倒进 `-1` 未知格）。
- **有界执行与无锚点重规划**：倒车速度限定在 `[-0.40, -0.15] m/s`，单次行程上限 `0.80 m`、仿真钟超时 `3.0 s`；退避完成或触发上限后立即停稳并经 `/agc/ground/replan_request` 请求一次全局无锚点重规划（`hybrid_astar_se2_planner` 对 `recovery_requested` 跳过连续锚点并解除锚点挂起）。

## 不做什么 / 被否方案

- **随机采样 Python MPPI** —— 否因：20 Hz 实时预算不可控且破坏 `lockstep_sync` 与离线确定性复现。
- **在 `SLOW` 档只降 `v` 不降 `ω`** —— 否因：放大曲率 $\kappa = \omega / v$ 导致车体偏离已验证的安全扫掠走廊。
- **用激光空白覆盖地图未知格或清除 1.8 m 盲环内历史点** —— 否因：违反 [ADR-0064](0064-dual-source-ground-obstacle-perception.md#top) 单一放行边界并丢失近场细杆保护。
- **把倒车动作放进 `ground_safety_filter`** —— 否因：违反 [ADR-0045](0045-ground-safety-layer-self-owned.md#top) 安全层只裁不造边界。

## Consequences

- **正面**：高频局部避障与内生减速减少安全层硬停介入；`SLOW` 恢复真实减速缓冲；动态障碍离开后不再残留 2.0 s 幽灵尾迹；死胡同在已知自由后方条件下可安全短距退避并触发无锚点重规划。
- **代价 / 限制**：新增 `local_controller_node` 独立节点与一套纯 C++ 恢复适配壳（与 `progress_monitor.hpp` 共用 6 项卡死判据）；`dense_map` 几何负例与后方未知死胡同仍按设计诚实拒行；整链 Gazebo A/B 与 GUI/headless 等价性需在后续仿真回归中补采。

## 代码位置

- 局部控制器与恢复纯核：`src/agc_ground/include/agc_ground/local_dwa_se2.hpp`、`src/agc_ground/include/agc_ground/local_recovery_fsm.hpp`、`src/agc_ground/src/local_controller_node.cpp`
- 安全层与激光清除：`src/agc_ground/include/agc_ground/safety_policy.hpp`、`src/agc_ground/include/agc_ground/lidar_safety_filter.hpp`、`src/agc_ground/include/agc_ground/safety_trace.hpp`、`src/agc_ground/src/ground_safety_filter.cpp`
- 规划器无锚点联动：`src/agc_ground/include/agc_ground/replan_policy.hpp`、`src/agc_ground/src/hybrid_astar_se2_planner.cpp`
- 配置与注册：`src/agc_ground/config/ground.yaml`、`src/agc_ground/launch/ground_bringup.launch.py`、`src/agc_task/config/ground_algorithms.yaml`
- 单测与回放：`src/agc_ground/test/test_local_dwa_se2.cpp`、`src/agc_ground/test/test_safety_policy.cpp`、`src/agc_ground/test/test_safety_golden_replay.cpp`、`src/agc_ground/test/test_replan_policy.cpp`、`src/agc_task/test/test_ground_algorithms.py`

## 参考

- 安全层边界：[ADR-0045](0045-ground-safety-layer-self-owned.md#top)｜卡死恢复：[ADR-0054](0054-ground-stuck-recovery-and-bounded-stop.md#top)｜路径跟踪与宿主守卫：[ADR-0056](0056-ground-path-tracking-feedforward-feedback.md#top)｜双源感知：[ADR-0064](0064-dual-source-ground-obstacle-perception.md#top)｜包边界与唯一执行口：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints)
