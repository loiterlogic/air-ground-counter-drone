<a id="top"></a>
# 感知地图的本车排除：按车体 footprint 把地面车自身从 `/agc/map` 清成未知

> **结论**：`map_adapter` 订阅 `/agc/ground/odom`，在**证据快照生成之后、规划风险派生之前**，把车体矩形（半长 `0.5037` / 半宽 `0.28545` 外扩 `0.35` m）覆盖的格清成**未知 `-1`**（不是自由 `0`）。位姿年龄超过 `0.5 s` 即**不排除**（fail-closed）。判据 `insideSelfFootprint` 用**车体系矩形**，不用外接圆。

## Status

accepted（2026-11-19）

## 背景

正下视相机在 `12 m` 高度、约 `33 m` 画幅上做语义分割。地面车自身 `1.0074 × 0.5709 m` 的轮廓同样被分割出来，约占 200 像素，远大于 `min_area_px = 21`，于是被当作障碍写进 `/agc/map`。

后果是**整条地面链被自己钉死**（`sparse_survey`、`sparse_map`、`backend:=full`、headless、seed 0）：

| 症状 | 观测值 |
|---|---|
| 规划器 `start_collision` | 持续命中（起点 footprint 压在自己身上） |
| 车位置 | 恒定不变 `(-21.2, -4.5)`，直至 TIMEOUT |
| 安全层 `corridor d` | `0.000 < emergency` |
| 有效运动 | 大部分拍无位移 |

这不是规划器或安全层判错——两者都是**正确拒绝**了一个「起点就在障碍里」的请求。病灶在障碍集合本身。

> 上述现象来自 [ADR-0056](0056-ground-path-tracking-feedforward-feedback.md#top) 与 [ADR-0057](0057-ground-replan-budget-and-lifetime.md#top) 落地**之前**的工作树，当前树无法逐值复现；可复现的对照见 [Consequences](#top) 的整链表。

## 决策

### (a) 排除点选在证据快照之后

`/agc/map` 的障碍有两个来源：逐点 log-odds 证据与实例层（[ADR-0041](0041-geometry-metadata-instances-and-risk-map.md#top)）。两者在 `rebuild()` 里并入 `fine` 之后、`planningSnapshot` 与风险派生之前。

在这一处清理即可同时覆盖两条来源。放到更上游要改两处（逐点 hit 与实例 `stampConfirmedInstances`），容易漏一侧；放到更下游则膨胀已经围绕车体展开，清不干净。

### (b) 清成**未知**，不是自由

车体轮廓不可信，不等于「这格确认自由」。写 `0` 等于凭空给出负证据，会把车身后方的真实障碍一起擦掉（车长 1.0 m、外扩 0.35 m，覆盖范围不小）。

未知格的语义是「这里没有可用观测」，与 [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top) 的三态纪律一致。

### (c) 判据是车体系**矩形**，不是外接圆

```
u =  dx·cos(yaw) + dy·sin(yaw)      // 纵向
v = -dx·sin(yaw) + dy·cos(yaw)      // 横向
inside = |u| ≤ half_length+margin ∧ |v| ≤ half_width+margin
```

车长是宽的两倍。用外接圆（半径 `√(hl²+hw²) ≈ 1.06 m`）会把车头前方约 `0.5 m` 的**真实障碍**一起挖掉——那正好是安全层 `d_emergency = 1.0 m` 的判据范围，属于安全方向的反向错误。

### (d) 外扩取 `0.35 m`，与位姿年龄 fail-closed

| 参数 | 值 | 依据 |
|---|---:|---|
| `self_filter_half_length_m` | 0.5037 | 与 `agc_sim` 碰撞盒、安全层 footprint 同源 |
| `self_filter_half_width_m` | 0.28545 | 同上 |
| `self_filter_margin_m` | 0.35 | 覆盖分割边缘抖动与位姿插值误差（33 m 画幅下实测轮廓比几何盒大约 0.15–0.3 m） |
| `self_filter_odom_max_age_s` | 0.5 | 超过即**不排除**：用旧位姿挖洞会挖掉真实障碍 |

位姿过旧时宁可把车当障碍（车会停住并如实报 `start_collision`），也不能按过期位置挖一个可能压在真实障碍上的洞。

### (e) 边界

- **不**改分割算法本身，**不**动 `min_area_px`，**不**改障碍判定阈值。
- **不**给规划器或安全层加「忽略起点障碍」的白名单——那会把真实的自陷也一起放过。
- 本车排除只对**地面车**生效；空中机在画幅里出现时仍是障碍（它是真的在那儿）。
- 不引入第二个障碍真源；`/agc/map` 仍是唯一障碍来源。

## 不做什么 / 被否方案

- **在规划器里跳过 `start_collision`** —— 否因：那会让「真的卡在障碍里」也静默放行，是安全方向的错误。
- **把车体覆盖格写成自由 `0`** —— 否因：凭空负证据，会擦掉车身后的真实障碍。
- **用外接圆代替矩形** —— 否因：会挖掉车头前约 0.5 m 的真实障碍（见 (c)）。
- **无条件排除（不看位姿年龄）** —— 否因：reset / 丢帧后用旧位姿挖洞是安全方向的反向错误。

## Consequences

- **正面**：开启本车排除后，`sparse_survey` 整链的 `start_collision` 为 **0**，车不再被自身轮廓钉死；`collision_count = 0` 不变。
- **代价 / 限制**：车体覆盖范围内**真实存在**的障碍（例如车紧贴柱子）在那一小块里不可见。这是有意的取舍——那一块本来也无法区分「车」与「贴着车的障碍」。外扩 `0.35 m` 是保守方向的估计，**整链实测未能验证或推翻它**（见下）。
- **验证**：`src/agc_perception/test/test_self_filter.cpp`（8 条：中心 / 横向 / 纵向 / 纵横独立 / 航向旋转 / 平移 / 边界含端点 / 零外扩）；整链实测见下表。

整链实测（`sparse_survey`、`sparse_map`、`backend:=full`、headless、seed 0、默认构建类型）：

| 工况 | `start_collision`（次） | 累计路程 | 终态 | run |
|---|---:|---:|---|---|
| 排除后（`self_filter_enabled: true`） | **0** | 46.22 m | `TRACKING_SUCCESS` | `mission-eval/20261119-sparse_survey-0-151531-1867` |
| 排除前（`self_filter_enabled: false`，其余代码不变） | 1 | 64.45 m | `TRACKING_SUCCESS` | `mission-eval/20261119-sparse_survey-0-151824-8961` |

**读法（口径边界，防误读）**：

- `start_collision` 计的是 `planner_status` 中 `failure == "start_collision"` 的**次数**（`summary.json` 的 `ground_motion_metrics.start_collision_attempts`），不是日志行数——WARN 有节流，数日志行得到的不是事件数。
- **仅关闭 `self_filter_enabled` 不构成失败工况**：这两个 run 都 `TRACKING_SUCCESS`。本车排除解决的是「起点 footprint 压在自己身上」这一具体病灶，**不**承诺单独决定整链成败——成败同时受 [ADR-0056](0056-ground-path-tracking-feedforward-feedback.md#top) 与 [ADR-0057](0057-ground-replan-budget-and-lifetime.md#top) 影响。
- 单次 run 的路程与拍数受目标巡游相位影响，46.22 m 与 64.45 m 是两次独立 run，**不**构成「排除后路程更短」的结论。
- 判据是**本表两行**；本 ADR 不以任何无法由当前树复现的数值作为验收依据。
- **`self_filter_margin_m = 0.35` 保持未标定**：`/agc/obstacle_footprints` 上无法干净分离自车轮廓——车心 1.5 m 内的足迹点里，横向 `|e_y|` 的 p95 中位数是 **0.234 m**（**小于**几何半宽 `0.28545 m`），最大值 1.30 m 来自旁边真实障碍而非车身。根因是车体高 `0.2675 m` 而屋顶带门限 `max(0.25, 0.15·h) ≈ 0.25`，只保留车顶面，纵向轮廓点被裁掉、横向与邻近障碍混叠。**该值仍是保守估计，不得表述为已标定**；要标定须先有能把自车轮廓与其他障碍分开的观测口径（例如按车身先验做点级归属），那属独立提案。

## 代码位置

- `src/agc_perception/include/agc_perception/footprint_geometry.hpp`：`insideSelfFootprint`（纯函数，可单测）。
- `src/agc_perception/src/map_adapter.cpp`：`clearSelfFootprint`（在 `rebuild()` 里、`evidence_snapshot_` 之前调用）；`sub_self_odom_` 订阅与 `self_filter_*` 参数。
- `src/agc_perception/config/perception.yaml`：`map_adapter.self_filter_*`。
- `src/agc_perception/test/test_self_filter.cpp`：判据单测。
- `src/agc_task/src/run_logger.cpp`、`src/agc_task/src/run_logger_summary.cpp`：`ground_motion_metrics`（`travel_m` / `start_collision_attempts` / `planner_failed_attempts`）——上表的数字由它落盘，不靠数日志。
