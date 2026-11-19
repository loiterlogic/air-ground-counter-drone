<a id="current"></a>
# 当前交接

> 本表由 **Leader 独占写入**（[写入归属](README.md#files)）；Worker 不改本文件任何字段。
> 状态口径见[状态机与流转](README.md#states)：`空闲` 时**不接单**。

- 状态：**执行中**（地面整链实测，第 1 轮已完成 3/5 项）
- 任务 ID：**`20261119-002-ground-field-calibration`** · 轮次：**1**
- 最近更新：2026-11-19（Leader）

## 在办与排队

任务链文件在 `docs/plan/`（临时工作区，结档即删）。**同一时刻只推进一条**；跨链并行须用户授权。

| 序 | 任务链 | plan 文件 | 状态 |
|---|---|---|---|
| 1 | 地面整链实测与数值标定 | `ground-chain-field-calibration.md` | **执行中**（3/5 项已回写，剩 `plan_budget_s` 与 `self_filter_margin`） |
| 2 | 感知地图判据缺口 | `perception-map-criteria-gaps.md` | 排队（含需用户裁定的口径问题） |
| 3 | 取证类欠账 | `ground-evidence-debts.md` | 排队（与链 1 争仿真，不得并行） |
| 4 | 科研主线裁定前置 | `research-proposition-decisions.md` | 排队（终点是用户裁定，不是工程交付） |

## 最近结档

| 任务 | 结档日 | 结论归宿 |
|---|---|---|
| 地面链改造（路径跟踪 / 重规划预算 / 自车排除） | 2026-11-19 | [ADR-0056](../docs/adr/0056-ground-path-tracking-feedforward-feedback.md#top)、[ADR-0057](../docs/adr/0057-ground-replan-budget-and-lifetime.md#top)、[ADR-0058](../docs/adr/0058-perception-map-self-filter.md#top)；提交 `1836eaf` |
| 地面链第 1 轮标定（制动 / 反应 / 误差包络 / 增益） | 2026-11-19 | [ADR-0056](../docs/adr/0056-ground-path-tracking-feedforward-feedback.md#top)、[ADR-0057](../docs/adr/0057-ground-replan-budget-and-lifetime.md#top)、[ADR-0058](../docs/adr/0058-perception-map-self-filter.md#top)；提交 `6e56bd3` |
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
- **`self_filter_margin_m = 0.35` 仍是未标定值**，不得读成已确认：现有观测口径无法把自车轮廓与邻近障碍分开（见 `docs/plan/open-issues-found.md` 的 I-10/I-11）。
- **`check_plan_dir` 已放宽**为允许 `README.md` + 在办 `*.md`：原先「只留 README」与 plan 规则「文件列表即在办」自相矛盾，任何在办任务都让冒烟变红。
- **B 链的 P3 仍是已知未完成项**，不得读成已达标：`prove_pure_addition.py` 的前提（改动未入库）已消失，当前退出码 1；ADR-0031「返工记录」写明替代证据与"重写为 commit 级断言"的后续项。
- 视觉路径相关的一切（`perception_path` / `vision_detector` / `camera_tf` / `vision_target`）**不存在**；产物 schema 里残留的三个键是 ABI 不漂移，不是可选路径。

## 编排史

`sim.lock` / `docs.lock` 的并行与串行规则、`/dev/shm` 判据修正、STOP-20261104 的根因与重启记录，均属**已结档的过程事实**，原样保留在 [STOP-20261104.md](STOP-20261104.md#stop) 与 [协作规则](README.md#protocol)，本节不复述。
