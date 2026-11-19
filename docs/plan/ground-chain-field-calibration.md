<a id="goal"></a>
## 目标

把 [ADR-0056](../adr/0056-ground-path-tracking-feedforward-feedback.md#top)、[ADR-0057](../adr/0057-ground-replan-budget-and-lifetime.md#top)、[ADR-0058](../adr/0058-perception-map-self-filter.md#top) 里所有标成"候选 / 待实测"的数值，用**整链实测**替换成带口径的实测值，并回写三篇 ADR 的数值与标注。

现状问题：这三篇的证据全是离线 / 单元级，而它们的数字同时喂给寿命门、锚点提前量、提交门 `commit_unknown_scan_m` 与跟踪限速。**不实测就是拿未标定数值当安全判据**，直接踩 [hc-4](../adr/0020-package-boundaries-and-runtime-topology.md#hc-4) 与[不把未验证假设当结论](../plan/README.md#discipline)。

<a id="scope"></a>
## 待替换的数值

| 出处 | 现行值 | 状态 |
|---|---|---|
| ADR-0057 (f) | `a = 1.0 m/s²`、`τ = 0.2341 s` | **已实测确认**（仍在保守侧） |
| ADR-0057 | `margin = 0.20 → 0.43 m` | **已实测替换**（p95） |
| ADR-0056 | `k_x / k_y = 1.0 / 1.0` | **已标定**（整链包络下无区分性改进） |
| ADR-0057 | `plan_budget_s = 3.6` | **未标定**（样本不足，见下） |
| ADR-0058 (d) | `self_filter_margin_m = 0.35` | **未标定**（观测口径无法分离自车轮廓） |

<a id="scope-out"></a>
## 实施边界

- **不**改判据门槛（阈值、MME、稳定性 p99 等）；本链只做标定与回写。
- **不**动感知地图的表示口径（那条链单独立项，需用户裁定）。
- **不**改 RL 策略、不改火控状态机。
- 实测只覆盖三个地图：`yard`、`sparse_map`、`dense_map`；不扩地图集。

<a id="steps"></a>
## 步骤

1. 用 `scripts/episode_runner.py` 在三个地图各跑整链（headless、`backend:=full`、固定 seed），记录：实际 `Δsim/Δwall`、规划器端到端延迟分布（p50/p95/max）、制动距离与 `τ` 实测、跟踪横向误差包络、`self_filter` 覆盖轮廓实测尺寸。
2. 每个地图出**误差包络**与**制动下界**两组数字，写入 `experiments/` 的 campaign（按[收录标准](../conventions/实验产物规范.md#accept)判是否长期保留）。
3. 回写三篇 ADR：数值替换 + 标注从"候选"改为"实测（口径：地图 / backend / seed / 样本数）"；未达标项如实留在"未决"。
4. 若实测值比候选更保守，同步检查依赖它的硬门（`2.0 m` 硬门、提交门未知视界）是否需要相应上调——**上调判据须用户裁定**。

<a id="remaining"></a>
## 剩余两项（未完成，理由已登记）

- **`plan_budget_s = 3.6`**：只采到 1 个样本（`plan_wall_ms` 3040.83 ms，距预算剩 0.56 s）。`sparse_survey` 下重规划频率低（`replan_period_s = 4.0`），需在 `yard` / `dense_map` 上各采足够样本才能给分布。
- **`self_filter_margin_m = 0.35`**：`/agc/obstacle_footprints` 无法干净分离自车轮廓（车体高 `0.2675 m` 被屋顶带门限裁掉纵向点；横向近车点里混着真实障碍）。需先有点级归属口径。

两项的现场与待查见 [open-issues-found](open-issues-found.md#issues) 的 I-9 / I-10 / I-11。

<a id="exit"></a>
## 出口判据

- `yard` / `sparse_map` / `dense_map` 三地图各有至少一个完整 run，含 `metrics/` 与 `config/` 快照。
- 三篇 ADR 里不再有"未经实测"的候选值直接参与硬判据：每个数值要么带实测口径，要么明确留在"未决"且不被硬门引用。
- 跟踪律 `k_x / k_y` 给出标定后的值与选择依据（不是"起点"）。
- `check_safety_calibration.py` 与相关判据脚本在新数值下仍绿。

<a id="deps"></a>
## 依赖与并行

- **前置**：`ground-chain-intake`（在制品验收入库）——否则实测跑的是未入库代码。
- **独占**：仿真 / 构建全程独占；三地图 run 串行执行，不并行占用。
- **并行**：与感知地图判据链、取证欠账链**不并行**（同占仿真），须用户授权才能交叉。

<a id="risks"></a>
## 风险

- 实测误差包络可能比 `0.20 m` 更大，导致制动下界与既有 `2.0 m` 硬门冲突；届时按"未决"登记并请用户裁定，不自行放宽。
- 快于实时的仿真需按 `Δsim/Δwall` 换算预算；暂停 / 复位后的结果必须重跑，不复用。
