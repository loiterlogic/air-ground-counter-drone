<a id="goal"></a>
## 目标

汇总本轮执行中**实际观察到、但不在当前任务链出口判据内**的问题。本文件只登记与保留证据指针，不做修复、不替代任何 ADR 结论；每条都注明「是否已复现」「证据在哪」。

<a id="scope"></a>
## 实施边界

- **不**在本文件里下结论或改判据；结论归 ADR，修复另立任务链。
- 登记时区分三态：**已复现**（有可重跑入口与产物）、**单次观察**（只有一次 run 的证据）、**仅静态推断**（读了代码/文档得出，未跑）。
- 不收录已结档任务链出口判据内的事项（那些归各自 plan 或 ADR）。

<a id="issues"></a>
## 已登记问题

### I-1｜`sparse_survey` 整链在 goal 侧持续失败（已复现，单次）

`./run_demo.sh --headless --scene sparse_survey --duration 300` → `MISSION_FAILED / TIMEOUT`，结束时距目标 **17.0 m**（判据 ≤3 m），累计路程 28.58 m。

同一 run 内规划器**在成功**（单次路径 17–30 m、约 3.0 s），但 goal 持续不可行：

| 失败原因 | 次数 |
|---|---:|
| `dynamics_infeasible` | 15 |
| `goal_collision` | 9 |
| `validation_failed` | 2 |
| `goal_not_free` | 1 |

`start_collision` 为 0，自车排除生效——失败与 [ADR-0058](../adr/0058-perception-map-self-filter.md#top) 无关。

证据：`experiments/mission-eval/20261119-sparse_survey-0-160952-5315/metrics/summary.json`、`experiments/demo/20261119-160951/launch.log`、`panel.txt`。

**待查**：`goal_collision` 与 `dynamics_infeasible` 是两个不同病灶（前者是目标点落在障碍里，后者是搜索空间/运动学约束不可达），需分别定位。`goal_projection_max_m = 3.0` 的投影是否覆盖了目标巡游到障碍附近的情形，也需核对。

### I-2｜同场景同配置的终态在多次 run 间不稳定（已复现，多次）

`sparse_survey` + `sparse_map` + `backend:=full` + headless + seed 0，代码与配置相同（仅构建类型一度不同）：

| run | 终态 | 累计路程 | `start_collision` |
|---|---|---:|---:|
| `mission-eval/20261119-sparse_survey-0-151531-1867` | `TRACKING_SUCCESS` | 46.22 m | 0 |
| `mission-eval/20261119-sparse_survey-0-151824-8961` | `TRACKING_SUCCESS` | 64.45 m | 1 |
| `mission-eval/20261119-sparse_survey-0-160952-5315` | `MISSION_FAILED / TIMEOUT` | 28.58 m | 0 |
| `mission-eval/20261119-sparse_survey-0-150358-9651` | `MISSION_FAILED / TIMEOUT` | 48.50 m | 11 |

**影响**：单次 run 的终态**不能**当作某项改动的因果证据。任何「改了 X ⇒ 从失败变成功」的表述都需要多次 run 或至少同配置重复验证。

**待查**：目标巡游相位（`sparse_survey` 的 `irregular` 轨迹）是否足以解释全部差异；若不是，需找第二个变量。

### I-3｜整链结论对构建类型敏感（已复现，本会话内两次反转）

本会话中一度把 `agc_msgs / agc_ground / agc_perception / agc_task / agc_rl` 单独编成 `CMAKE_BUILD_TYPE=Release`（其余 3 包为默认无优化），同配置 run 的结论与默认构建**相反**：`Release` 下两次 `MISSION_FAILED`，恢复默认后 `TRACKING_SUCCESS`。

已恢复全仓默认类型（`build/*/CMakeCache.txt` 的 `CMAKE_BUILD_TYPE` 为空）。

**待查**：是否有既存判据能发现「构建类型不一致」？当前冒烟**不**检查这一项。若整链行为对优化敏感，则构建类型应像 `toolchain` pin 一样被显式固定并纳入闸门，否则任何人的本地构建都可能得出不同结论。

### I-4｜`goal` 相关失败原因缺判据脚本（仅静态推断）

`dynamics_infeasible` / `goal_collision` / `goal_not_free` / `validation_failed` 这四个 `PlanFailure` 值都只在 `planner_types.hpp` 与日志里出现，没有对应的 `scripts/checks/` 判据，也没有进 `summary.json`。I-1 的定位目前只能靠 grep 日志。

**待查**：`planner_failed_attempts` 只记总次数，不记**分类**。若 I-1 需要长期跟踪，应把失败原因分布也落进 `ground_motion_metrics`。

### I-5｜`--duration` 与任务时限的关系易误用（已复现）

`t_max_s = 240` 而 `--duration 300` 时，run 在 275 s 结束（任务先超时）。`--duration 120` 那次则被 `--duration` 提前截断成 `GROUND_APPROACH`，**不是**任务失败。两者都会显示「未达终态」，但原因不同。

**待查**：`--duration` 小于 `t_max_s` 时，输出里是否应显式区分「被 duration 截断」与「任务判据未达成」。当前两者在结论段措辞上接近。

### I-6｜安全层标定脚本在同一条整链里只能拿到 1 个有效样本（已复现）

`check_safety_calibration.py` 的 `brake` / `reaction` 各做 3 次 trial，但同一条整链里只有 trial 0 有效：

| 阶段 | trial 0 | trial 1 | trial 2 |
|---|---|---|---|
| brake `a_meas_mps2` | **3.273**（v_settle 1.41） | 1.1036（v_settle 0.15） | 0.0（v_settle 0.0） |
| reaction `t_react_after_zero_s` | **−0.4138**（无效） | −0.4974（无效） | 0.0359 |

症状是后续 trial 的 `v_settle` 掉到 0 —— 车没能加速到目标速度。同一 run 的日志显示安全层在介入（`STOP_COLLISION`，`corridor d=1.926`）与规划器 `goal_not_free`，即**整链已不在可驱动态**，trial 1/2 测到的是「安全层不让它动」，不是制动。

后果：单次标定产出 **1 个有效样本**，不足以替代配置里的既有值（`a_brake: 3.2754` 与本次 trial 0 的 3.273 几乎一致，但这是 1 个样本的巧合级吻合，不能当确认）。

**待查**：`_permit_before` 只在阶段入口检查一次许可态，trial 之间没有重新确认；且整链进入终态后安全层恒零速，脚本只打印告警、仍继续跑完 3 次 trial。应改为「每次 trial 前重新确认许可态，不满足即中止并标记样本不足」，否则会静默产出看起来 PASS 的退化数据。

证据：`experiments/ground-nav-safety/20261119-calib-brake-2/metrics/safety_calibration.json`、`experiments/ground-nav-safety/20261119-calib-reaction-1/metrics/safety_calibration.json`。

### I-7｜地面跟踪横向误差没有产物字段（已确认，阻塞 0.20 m 误差包络标定）

`summary.json` 的 `tracking_error_metrics` 是**空中**链路口径（`/agc/air/tracking_ref` vs `/agc/air/odom`）。地面路径跟踪的横向误差 `e_y` 只在 `pursuit.reference()` 里算出来、供控制律使用，**不落盘**。

后果：[ADR-0057](../adr/0057-ground-replan-budget-and-lifetime.md#top) 的 `0.20 m` 误差预算无法用整链实测替换，只能引用离线闭环判据（`check_pursuit_closed_loop.py`，理想执行近似）。

**待查**：是否应在 `ground_motion_metrics` 里加 `lateral_error_p50/p95/max`，由消费端（`path_consumer`）逐拍上报或由 `run_logger` 从 `/agc/ground/path` + `/agc/ground/odom` 现算。前者改动小但引入新发布者，后者纯诊断、不新增命令者——倾向后者。

### I-8｜`a_brake` 标定的有效样本依赖「车能加速到 1.2 m/s 以上」（已复现）

8 个 brake trial 里只有 6 个 `v_settle ≥ 1.2`，另 2 个（`v_settle` 0.81 / 0.69）测到的是低速段，斜率被安全层限速污染。更差的情况是整条 trial 全 0（见 I-6）。

脚本按 `median_mps2` / `min_mps2` 直接出结论，**不区分**「有效高速样本」与「低速污染样本」。本次我人工按 `v_settle ≥ 1.2` 过滤后才得到 6 个样本。

**待查**：`calibrate_brake` 应在样本 `v_settle < 阈值` 时标为无效并在汇总里剔除，而不是只记 `v_settle` 让读者自己筛。

### I-9｜`planner_status` 的 `plan_wall_ms` 稳定在 3040 ms，接近 `plan_budget_s = 3.6`（单次采样）

连续采样只拿到 1 条（链条在 `sparse_survey` 下重规划频率低，`replan_period_s = 4.0`），值 **3040.83 ms**，`planning_time_ms` 3040.05。距硬预算 `3.6 s` 只剩约 0.56 s 余量。

**待查**：采样量不足以给分布（p95/max 都等于单点）。需要 `yard` 与 `dense_map` 上各采到足够样本后，才能判断 `3.6 s` 是否被实际逼近、以及是否存在超预算即不发布的真实案例。

### I-10｜`self_filter_margin_m` 无法用现有观测口径标定（已复现）

尝试用 `/agc/obstacle_footprints` 量取自车轮廓相对几何盒（半长 0.5037 / 半宽 0.28545）的外扩，结论是**该方法不可用**：

| 量 | 实测 | 说明 |
|---|---|---|
| 车心 1.5 m 内点的横向 `|e_y|` p95 | 中位 **0.234 m**，max 1.30 m | 中位**小于**几何半宽 0.28545，不可能是轮廓 |
| 车心 2 m 内点的纵向 `|e_x|` | 恒等于截断半径 | 纵向**没有**自车轮廓点 |

根因：车体高 `0.2675 m`（`agc_car.sdf.xacro`），屋顶带门限 `max(0.25, 0.15·h) ≈ 0.25 m`，只保留车顶面；车顶面投影到地面后与几何盒几乎重合，而横向点里混着旁边的真实障碍。

**待查**：要标定须先有能把自车轮廓与其他障碍分开的口径（例如按车身先验做点级归属，或用 `point_class` / 协方差信息）。在那之前 `0.35 m` 只能作为**保守估计**，ADR-0058 已如实标注。

### I-11｜`/agc/obstacle_footprints` 的车心 2 m 内点数为 0，与「自车轮廓被写进地图」的表述张力（已复现，需澄清）

连续多帧观测：以 `odom` 车心为原点，`0–2 m` 环带内**零个**足迹点，最近点距车心 **0.914 m**（p50 1.617 m）。

而 [ADR-0058](../adr/0058-perception-map-self-filter.md#top) 的前提是「自车轮廓被分割成障碍写进 `/agc/map`」。两者不必然矛盾（`/agc/obstacle_footprints` 是点池、`/agc/map` 是 log-odds 栅格，可能有不同过滤），但**目前没有一条判据能把「自车轮廓确实进了 `/agc/map`」与「它没进」区分开**。

**待查**：`clearSelfFootprint` 每拍清掉多少格（`self_filtered_cells_`）**没有进日志也没有进产物**。该计数是「自车轮廓是否真的存在」的直接证据，应至少进诊断日志。

### I-12｜`perception_quality.evaluate` 存在二次复杂度，2 帧需 3 分钟（已修复）

`n=1 → 1.3 s`、`n=2 → 60.8 s`、`n=4 → 更久`：`_boundary_jitter_by_id` 对**每个实例对**都构建两张全图（0.25 m 证据层 = 400×400）掩码并跑两次距离场。剖析显示 `distance_field_meters` 占 171 s / 185 s。

已修复：只在两者**包围盒并集**上建掩码（Hausdorff 与 `boundary_distance` 都取足迹格到对侧最近格的距离，框外格不可能是最近邻，语义不变）。同时把聚类口径抖动从「主判据 + 诊断各调一次」改为只算一次。实测 `n=2` 60.8 s → **2.70 s**、`n=8` 7.36 s。

**注意**：该缺陷此前一直存在，只是评估帧数少时没人察觉；判据结论不受影响（同一口径下数值不变）。

### I-13｜`perception_quality` 的 `--map` 必须与场景实际地图一致（已复现）

`sparse_survey` 场景跑的是 **`sparse_map`**（`scenarios.yaml` 登记），而脚本默认 `--map yard`。用错地图时真值与地图几何完全不同，实测误覆盖率 0.94、覆盖率 0.02 —— 看起来像"感知彻底崩了"，实际是**量错了尺子**。

**待查**：`--map` 是否应能从 run 的 `config/` 自动推断，或在两者不匹配时直接报错退出（当前静默给出无意义数字）。

### I-14｜`dense_map` 与 `yard` 的 GUI 截图静态区域完全相同（已复现，未定位）

两次独立 run 的 `world_map` 分别确为 `yard` / `dense_map`（`scene_manifest.json` 与 launch 日志一致），但 GUI 取帧（`scripts/demo/gui_capture.py`，Gazebo `Screenshot` 插件，固定正俯视 118 m）得到的两张图：

| 量 | 结果 |
|---|---|
| 像素差异 | **848 / 791112（0.1%）**，散布全图、不成片 |
| 中心区 400×400 的 mean/std/min/max | **逐项相等** |

`dense_map` 有 486 个障碍（高 0.6–3.0 m），`yard` 有 42 个；在 118 m 正俯视下前者本应铺满画面。

**待查**：`--map` 已透传（`world_map=yard` / `world_map=dense_map` 均出现在日志），怀疑点依次是 ① `world_bringup` 的 SDF 生成是否按实际 `world_map` 重读几何；② gz 实际加载的 `/tmp/agc_world_static_obstacles_*.sdf` 是否与参数一致；③ `Screenshot` 插件取的是否为同一渲染目标。定位前 `dense_map` 的视觉基线**不得**宣称已验收。

### I-15｜GUI 取帧要求非 headless 形态，且整链时长决定采集窗口

`run_demo.sh` 默认形态带 GUI（`gz_args` 不含 `-s`）；加 `--headless` 后 `Screenshot` 服务不存在，取帧必然失败（服务清单 0 条）。此外 `s04` 这类场景整链只跑约 150 s，而采集脚本等待 170–190 s 会**错过整链**。

**待查**：采集脚本与整链的时序耦合应显式化（例如以 `/gui/screenshot` 服务就绪为触发条件，而不是固定 sleep）。

<a id="exit"></a>
## 出口判据

本文件不是任务链，无「完成」概念；结档方式：每条问题要么移入对应 ADR / 新任务链，要么确认已由其它改动解决并删除该条。全部清空后删除本文件。

<a id="deps"></a>
## 依赖与并行

- 不占用仿真、不阻塞任何任务链；登记新问题时只读证据。
- I-1 / I-2 的定位需要整链仿真，与整链实测链争资源。
