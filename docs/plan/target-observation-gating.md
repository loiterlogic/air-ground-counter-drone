# 目标观测几何门控（gt_adapter）

<a id="goal"></a>
## 目标

给 `/agc/targets` 的真值链路加一层**几何门控**：只有己方机的前视相机**看得见**目标时才产生观测，判据是视锥、量程和静态障碍遮挡。这样观测质量会随机位变化，协同规划才有可优化的对象。门控默认关闭，需显式开启。代码与单测完成后跑**两次整链**，通过即结档。

## 背景与选型（本任务已定）

- **现状问题**：[ADR-0009](../adr/0009-perception-truth-derived-and-vision-path.md#top) (a2) 规定真值链路不做几何门控，所以不论己方机或车在哪里，观测都一样。[ADR-0022 (m)](../adr/0022-research-propositions-and-decision-rule.md#m) 里 P1 判为 `falsified`，与「目标永远可见、机位无关」的解释一致。这只是假设，本任务不检验。
- **选型**：采用解析门控，不渲染、不用神经网络。深度聚类检测和轻量神经网络检测都不做：前者工作量中等，收益只是「非 oracle」这个说法；后者需要自建数据集、维护模型，而纯仿真项目不承诺 sim-to-real（[ADR-0001](../adr/0001-project-positioning-and-execution-scope.md#top)），研究价值低。
- **下视相机不能用**：跟踪带的水平站距是 8–11.2 m（`standoff_follower.safe_min/safe_max`），垂直高差约 2.5 m，目标偏离天底 73°–77°。下视 RGBD 相机半视场 65°（对角约 72°），所以跟踪带内的目标**始终在下视视场外**。因此改用**虚拟前视相机**（解析模型、不渲染）。它和现有的 `observe_yaw_mode=track` 机头对准、无航迹时的确定性偏航搜索直接衔接：`custom` 场景已启用 `track`，`trajectory_tracker.cpp` 里的注释也按 ±50° 前视视场设计。
- **遮挡的实际作用**：yard 中相机到目标的射线位于 12–14 m 高度带，全图最高的障碍只有 10.55 m，所以 yard 里基本不会发生遮挡。遮挡逻辑主要靠单测证明，整链运行中如实报告计数（预计约为 0）。

## 方案

### 传感器模型（解析、不渲染）

虚拟前视外参由 `agc_sim/config/sensor_extrinsics.yaml` 注入 `gt_adapter`。门控和成像参数配置在 `perception.yaml` 的 `gt_adapter` 段。

| 参数 | 值 | 说明 |
|---|---|---|
| `gate_enabled` | `false` | 关闭时与现行行为**逐位一致** |
| `gate_acquire_cue` | `true` | 首次捕获前使用外部指示，见下文判定第 2 步 |
| `cam_offset_m` | 由外参配置注入 | `drone/base_link` 下的安装位置 |
| `cam_pitch_down_deg` | 由外参配置注入 | 光轴下俯角 |
| `cam_hfov_deg` / `cam_vfov_deg` | 100 / 60 | 矩形视锥；与 `track` 注释的 ±50° 一致 |
| `cam_width_px` | 640 | 用于派生焦距 `f = (W/2)/tan(hfov/2) ≈ 268.5 px` |
| `target_span_m` | 0.32 | 取 `target_uav` xacro 的 `body_length` |
| `min_target_px` | 4 | 派生 `r_max = f·span/min_px ≈ 21.5 m`，启动日志打印该派生值 |
| `r_min_m` | 0.5 | |
| `min_visible_fraction` | 0.4 | 5 个采样点中至少 2 个未被遮挡 |
| `own_pose_max_age_s` | 0.2 | 己方位姿的新鲜门 |

**可行性自检**（落进单测）：
- 跟踪带内斜距约 8.4–11.5 m，小于 `r_max`。
- 俯视角 12.6°–17.4°，落在下俯 15° ± 30° 的垂直视场内。
- 目标以 1 m/s 运动、站距 8 m 时，方位角速度约 7°/s，`track` 机头可以跟上。

### 判定（每个源样本都判，位于丢包 / 加噪之前）

1. `gate_enabled=false`：样本原样往下走。
2. **首次捕获前的指示**：每个 reset epoch（`/agc/scenario/reset_epoch`）开始后，在第一帧通过全部门之前，样本不经门控直接放行，诊断里标为 `cue`。
   - 理由：起飞时初始站距可能超出量程，不放行会让 `AIR_SEARCH` 死锁。
   - 语义：外部目标指示把目标交接给己方机。
   - 捕获一次之后，本 epoch 内不再回到指示模式；丢失后靠现有的偏航搜索重新捕获。
3. **己方位姿**：取 `/agc/air/odom`（ENU）的最新一帧，年龄超过 `own_pose_max_age_s` 就记为 `no_own_pose` 并门控掉。
4. **量程**：相机到目标中心的距离须落在 `[r_min, r_max]` 内。
5. **视锥**：把目标中心变换到相机系（使用 odom 的完整姿态），要求 |方位角| ≤ hfov/2 且 |俯仰角| ≤ vfov/2。
6. **遮挡**：在目标中心和水平四角（±span/2）共取 5 个点，相机到每个点连一条线段，与障碍 OBB 做 slab 相交测试。障碍来自派生障碍文件，与 `map_adapter` 用同一个 `obstacles_file`。未遮挡比例须 ≥ `min_visible_fraction`。
7. **通过**：之后的丢包、成簇丢失、噪声、延迟和 α-β 滤波全部不变。**被门控**：按丢包处理，不发布，也不喂滤波器。

门控原因按 `no_own_pose → range → fov → occlusion` 的顺序只计第一个失败项。

### 诊断与产物

- gt_adapter 发布 latched 话题 `/agc/perception/target_gate_diag`（`std_msgs/String` JSON，不属于 ABI），字段如下：
  - `enabled`、`cue_active`、`first_acquire_sim_t`
  - `n_src`、`n_pass`、`n_cue`
  - `n_gated_{no_own_pose,range,fov,occlusion}`
  - `visible_ratio_post_acquire`
  - 派生值 `r_max_m`
- `run_logger` 把这些字段写进 summary 的 `target_gate` 块。
- `TargetTrack` 消息不改；`perception_path` 等 schema 的固定值不改，仍为 `truth`。

### 不改的东西

[hc-10](../adr/0020-package-boundaries-and-runtime-topology.md#hc-10) 的新鲜度与冻结语义、置信度与协方差解耦、α-β 滤波、三档噪声、`standoff_follower`，这些都不动。

**需要核对的一项**：目标丢失后，偏航搜索的中心是不是最后一条航迹的方位。如果现在是以接管时的机头为中心，就改成最后航迹方位。这个改动只影响 `track` 模式。

<a id="scope"></a>
## 实施边界（不做）

- 不做渲染、神经网络，也不从像素反推位置。ADR-0009 (b) 不变。
- **不做虚警，也不做按距离衰减的检测率**。虚警需要多假设航迹管理，现在的链路只有单个 target id；检测率曲线没有标定来源。硬门控加现有丢包已经够用。
- 车不加目标观测通道，也不作为遮挡物：跟踪带内的射线到不了地面附近。
- **不翻转默认值**，不重跑 P1/P2，不做预登记，不跑回归矩阵，不跑其他地图。

<a id="steps"></a>
## 步骤

1. **代码**：
   - 新增纯函数头文件 `include/agc_perception/target_visibility.hpp`，包含视锥、量程、slab 相交和可见比例。
   - 在 gt_adapter 里接入：订阅 odom 和 reset epoch，读取 `obstacles_file`，发布诊断。
   - 新增 launch 参数 `target_gate:=on|off`，路径 `main.launch.py` → `perception_bringup`，默认 `off`。
   - `run_logger` 写入 summary 的 `target_gate` 块。
   - 核对并按需修改偏航搜索的中心。
2. **单测** `test/test_target_visibility.cpp`，覆盖以下内容：
   - 量程边界。
   - 视锥四条边，含下俯角。
   - slab 相交的命中、未命中、擦边，以及线段端点在盒内的情况。
   - 派生障碍文件的 `z` 语义（中心还是底面），用一个真实障碍钉住。
   - 可见比例。
   - **门控关闭时同一 seed 的输出序列逐位一致**。
   - cue 的切换，以及 reset epoch 后重新进入 cue。
   - 上面「可行性自检」的三条。
3. **构建与包测试**：`colcon build` / `colcon test`，范围是 `agc_perception agc_task agc_air`。
4. **两次整链运行**（交给 dsh，见下文出口判据）。
5. **结论归位，删除本文件。**

<a id="exit"></a>
## 出口判据

| 项 | 判据 |
|---|---|
| 单测 | 第 2 步的全部用例通过；三个包的 `colcon test` 0 失败 |
| 第 1 次运行（headless，门控关） | `custom` + `yard` + `irregular` + `full`、nominal 档、seed 253：终态 `TRACKING_SUCCESS`；`target_gate.enabled=false`；发布计数与丢包率保持现行口径（约 0.1） |
| 第 2 次运行（**GUI**，门控开） | 条件与第 1 次相同，另加 `target_gate:=on`：终态 `TRACKING_SUCCESS`；`first_acquire_sim_t` 存在（指示阶段已结束）；捕获之后 `n_pass > 0`；四类门控计数都已落盘；GUI 记录按 [hc-3](../adr/0020-package-boundaries-and-runtime-topology.md#hc-3) 保留。`visible_ratio_post_acquire` 只作描述，不设门槛 |
| 失败处理 | 最多修一次再重跑一次；仍失败就如实登记失败证据、报告并停止。**不得**为了通过而事后放大 FOV、`r_max` 或放宽门 |

<a id="landing"></a>
## 结论归位

- **ADR-0009**：
  - 改写 (a2) 中「唯一差别」那句，改为「几何门控可选，默认关闭」。
  - 新增「(a3) 目标观测几何门控」：传感器模型与派生量、判定顺序、指示语义、产物字段、不做什么、代码位置，以及两次运行的 `run_id` 与关键数字。
  - 同步 [ADR 索引](../adr/README.md#adr-index) 中 0009 一行。
  - 在「未决」里记一条：主场景要把门控默认翻为开启，须随下一次预登记批次进行。
- **根 README「已知边界」**：注明目标门控是解析模型、不渲染、默认关闭。
- **`target_takeoff_guard.cpp` 文件头注释**：更新「无几何门控」这一表述。
- 删除本文件，并确认没有断链。

<a id="deps"></a>
## 依赖与并行

- 第 1–3 步由反重力完成，不占用仿真。第 4 步需要**独占仿真**，按[交接流程](../adr/0059-codex-dsh-handoff.md#flow)交给 dsh 执行。
- **风险**：
  - 复合障碍按外接盒处理，会偏保守地多算遮挡。在 yard 里，射线高度带高于全部障碍，所以不受影响。
  - 偏航搜索中心如果需要改，会影响 `track` 臂的丢失恢复，但不影响门控关闭时的行为。
