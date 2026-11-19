<a id="current"></a>
# 当前交接

> 本表由 **Leader 独占写入**（[写入归属](README.md#files)）；Worker 不改本文件任何字段。
> 状态口径见[状态机与流转](README.md#states)：`空闲` 时**不接单**。

- 状态：**阻塞**（取证欠账链剩最小障碍场景，须用户裁定是否新建场景）
- 任务 ID：**`20261119-004-ground-evidence-debts`** · 轮次：**1**
- 最近更新：2026-11-19（Leader）

## 在办与排队

任务链文件在 `docs/plan/`（临时工作区，结档即删）。**同一时刻只推进一条**；跨链并行须用户授权。

| 序 | 任务链 | plan 文件 | 状态 |
|---|---|---|---|
| 1 | 地面整链实测与数值标定 | `ground-chain-field-calibration.md` | 暂停（3/5 项已回写；剩两项需先补观测口径） |
| 2 | 感知地图判据缺口 | `perception-map-criteria-gaps.md` | **已收口**（换口径 + 实例层核实 + set_iou 降级） |
| 3 | 取证类欠账 | `ground-evidence-debts.md` | **阻塞**（`irregular` 峰值已解决；GUI 取证登记异常 I-14；最小障碍场景须裁定是否新建） |
| 4 | 科研主线裁定前置 | `research-proposition-decisions.md` | 排队（终点是用户裁定，不是工程交付） |

## 最近结档

| 任务 | 结档日 | 结论归宿 |
|---|---|---|
| 地面链改造（路径跟踪 / 重规划预算 / 自车排除） | 2026-11-19 | [ADR-0056](../docs/adr/0056-ground-path-tracking-feedforward-feedback.md#top)、[ADR-0057](../docs/adr/0057-ground-replan-budget-and-lifetime.md#top)、[ADR-0058](../docs/adr/0058-perception-map-self-filter.md#top)；提交 `1836eaf` |
| 地面链第 1 轮标定（制动 / 反应 / 误差包络 / 增益） | 2026-11-19 | [ADR-0056](../docs/adr/0056-ground-path-tracking-feedforward-feedback.md#top)、[ADR-0057](../docs/adr/0057-ground-replan-budget-and-lifetime.md#top)、[ADR-0058](../docs/adr/0058-perception-map-self-filter.md#top)；提交 `6e56bd3` |
| 感知地图判据缺口（换口径 / 实例层 / set_iou） | 2026-11-19 | [ADR-0035](../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top)、[ADR-0042](../docs/adr/0042-point-uncertainty-arbitrary-resolution-and-reachability.md#top)、[ADR-0043](../docs/adr/0043-instance-drift-percentile-and-stability-criteria.md#top)；提交 `d802429`、`b61c67b`、`6bc5e38` |
| `irregular` 机体峰值实测 + GUI 取帧 | 2026-11-19 | [ADR-0031](../docs/adr/0031-target-motion-and-speed-regime.md#known-gaps)、[ADR-0055](../docs/adr/0055-rviz-visual-baseline-and-episode-cleanup.md#top)；提交 `7ccdcc6`、`ea4c38a` |
| `20261104-002-target-motion-speed` 目标运动规则与三主体速度体制 | 2026-11-17（第 4 轮补验收） | [ADR-0031](../docs/adr/0031-target-motion-and-speed-regime.md#rework)（含 P1/P2/P3 逐项验收与 **P3 未达标**的如实登记） |
| `20261104-001-nadir-camera` 机载正下视相机 | 2026-11-04 | [ADR-0030](../docs/adr/0030-nadir-camera-capability.md#top)、[飞行高度分层](../docs/conventions/飞行高度分层与按地图定高.md#camera-split) |
| `20261102-002-n1-vision-minimal-loop` 视觉最小闭环 | **不结档，已被退役取代** | 视觉定位路径于 2026-11-04 整体退役（[ADR-0009](../docs/adr/0009-perception-truth-derived-and-vision-path.md#top)）；N1 的缺口随之失效，逐轮台账已于 2026-11-17 删除 |
| `20261102-001-h0-altitude-semantics` 高度语义 | 2026-11-02 | ADR-0014 / ADR-0007 |

## 交接说明

- **三篇新 ADR 已入库且有可执行判据**：0056 有闭环判据脚本，0057 有寿命门与预算参数，0058 有 8 条判据单测与整链对照 run。数值里仍有候选值，属链 1 的范围，**不得**读成已标定。
- **ADR-0058 的整链表已改为可复现口径**：`start_collision` 计的是 `planner_status` 次数（`summary.json` 的 `ground_motion_metrics.start_collision_attempts`），不是日志行数。仅关闭自车排除**已不构成失败工况**，成败同时受 0056 / 0057 影响。
- **`ground_motion_metrics` 是新增产物字段**（`travel_m` / `start_collision_attempts` / `planner_failed_attempts`）：此前这两项没有字段承载，数字只能靠数日志。新增有单测守住。
- **构建类型须全仓一致**：整链行为对构建优化敏感。本次排查中一度把 5 个包单独编成 `Release`（其余为默认），直接导致两次 run 结论反转；已恢复为默认类型。后续整链实测**先核对** `build/*/CMakeCache.txt` 的 `CMAKE_BUILD_TYPE`。
- **地面跟踪横向误差已进产物**：`ground_motion_metrics.lateral_error_m`（`n`/`mean`/`max`/`p50`/`p95`，口径 `ground_lateral_ey_v1`）。此前该量只有空中版本，是 ADR-0056/0057 三组数值的共同卡点。
- **感知判据已换口径**：真值栅格化用「格与形状相交」（不是「格中心在形状内」），与地图侧「点落在格内即命中」对齐。误覆盖率 0.66 → **0.269**（判据 ≤0.35 通过）。稳定性主判据只剩**两条实例口径**，`set_iou` 已降为诊断（门限不调）。
- **`perception_quality` 的 `--map` 必须与场景实际地图一致**：`sparse_survey` 跑的是 `sparse_map`，用错地图会得到"感知彻底崩了"的假象（实测误覆盖率 0.94）。见 `open-issues-found.md` 的 I-13。
- **`self_filter_margin_m = 0.35` 仍是未标定值**，不得读成已确认：现有观测口径无法把自车轮廓与邻近障碍分开（见 `docs/plan/open-issues-found.md` 的 I-10/I-11）。
- **`check_plan_dir` 已放宽**为允许 `README.md` + 在办 `*.md`：原先「只留 README」与 plan 规则「文件列表即在办」自相矛盾，任何在办任务都让冒烟变红。
- **B 链的 P3 仍是已知未完成项**，不得读成已达标：`prove_pure_addition.py` 的前提（改动未入库）已消失，当前退出码 1；ADR-0031「返工记录」写明替代证据与"重写为 commit 级断言"的后续项。
- 视觉路径相关的一切（`perception_path` / `vision_detector` / `camera_tf` / `vision_target`）**不存在**；产物 schema 里残留的三个键是 ABI 不漂移，不是可选路径。

## 编排史

`sim.lock` / `docs.lock` 的并行与串行规则、`/dev/shm` 判据修正、STOP-20261104 的根因与重启记录，均属**已结档的过程事实**，原样保留在 [STOP-20261104.md](STOP-20261104.md#stop) 与 [协作规则](README.md#protocol)，本节不复述。
