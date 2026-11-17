<a id="top"></a>
# 持续验证：三个回归入口与「负例加严」判定

> **结论**：离线冒烟 / 整链回归 / 回归矩阵是三个互不替代的入口，各自有明确触发时机；负例不得只断言终态，必须同时证明「失败原因是看不见」；infra 与能力失败分开统计。

## Status

accepted（2026-11-04）

## 背景

改完一行代码该跑什么，长期没有可执行答案：缺**每次提交能跑的离线门槛**、缺**定时的整链回归**、缺**回归矩阵**。后果是仿真类缺陷（DDS 丢包、PX4 起飞竞态）只能靠人肉复现。

更具体的缺口是**负例从未跑过**。矩阵要求「目标不在视场内时不得产生虚假航迹并导向成功」——这是唯一能证明系统**不造假**的验证；缺了它，所有「能成功」的记录都缺少对照。

## 决策

<a id="three-layers"></a>
### (a) 三个入口，职责不重叠

| 入口 | 跑什么 | 何时 | 启仿真 | 预算 |
|---|---|---|---|---|
| `scripts/run/run_smoke.py` | 离线冒烟 9 组 | 每次提交 | 否 | ~45 s |
| `scripts/run/run_full_regression.py` | `full` 整链 3 场景 | 定时 | 是 | ~240 s |
| `scripts/run/run_regression_matrix.py` | 回归矩阵 **4 格** | 里程碑 | 是 | ~520 s |

三者**不得互相替代**：headless 回归替代不了 GUI 验收；离线冒烟也证明不了整链能力。`run_demo.sh test` 委托给冒烟入口，不另维护第二套清单。

<a id="negative"></a>
### (b) 负例必须「加严」判定

只断言「终态是 `MISSION_FAILED`」是**无效**的——链路没起来也会失败。负例通过还须同时证明**失败原因是看不见**：

- `visibility_rate == 0.0`（整个 episode 从未认可见目标）；
- `reason_code == TIMEOUT`；
- 无任何 `fco_exposure_s > 0`（没有「看见过」的证据）。

**该负例当前无有效承载者，已从矩阵移除。** 原设计用「视场收窄到近零」（`hfov/vfov = 0.1°`）制造「看不见」，目标真值仍在世界里照常发布；该机制依赖感知的几何门控被消费。但融合节点退役后观测话题**无人订阅**，而目标真值发布者**无几何门控、不分远近** ⇒「看不见」**无法构造**。

> **旧实测记录不再作为负例成立的证据**：那几次实跑确实落到 `MISSION_FAILED(TIMEOUT)`，但那只是时间预算到点，**不是**被感知拒；当时引用的门控诊断出自无人消费的节点——用无消费者的门控当「负例成立」的证据属**错口径**。

恢复需给真值发布者加可致盲开关（`confidence < confidence_min` 或 `drop_prob = 1.0`），属**新决策、未立项**。上面三条加严判据**保留**，作为恢复后的判据模板。

<a id="vision"></a>
### (c) 「某臂不要求成功」的判据纪律

视觉定位路径整体退役（[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)），矩阵不再有视觉代价格，因此也不再有「视觉判定口径」。保留的教训对将来任何「某臂不要求成功」的判据都适用：

**不要求成功的臂，必须给出可判定的事实清单**，否则「没成功」与「没跑起来」无法区分。可复用的三条是：证据可区分 / 代价可测 / 不得假成功。

<a id="infra"></a>
### (d) infra 与能力失败分开统计

`ready=false`、`wall_watchdog_timeout`、`air_hover_timeout` 属 **infra**，标记为 `INFRA` 而非 `FAIL`。把它们混进「能力失败」会让通过率失去意义，也会诱导「改预算」这种假修复。

<a id="gui"></a>
### (e) GUI 验收独立留证

`scripts/demo/capture_run.py --scene <可达终态场景>` 取三张代表帧 + 连续帧 + `capture-manifest.json`（含 `run_exit`、帧数、skyband 判定）。**必须给可达终态的场景**：默认场景在 GUI 下偶发 `air_hover_timeout`，那时时间线无状态跳变，三张图取不到。固定俯视机位下「启动 / 跟踪」两图可能几乎相同——工具在 manifest 的 `notes` 里**如实标注**，不伪装成三张不同时刻。

<a id="toolchain"></a>
### (f) toolchain pin 一致性进冒烟

`scripts/tools/toolchain_pin_check.py` 若只有单测而没有门槛，等于不跑。故接入冒烟 `toolchain` 组。pin 清单真源仍是 `toolchain/README.md` 的机器可读块（[ADR-0005](0005-px4-toolchain-and-link.md#top)(c)），本项只负责「每次提交都验证它没漂」。

## 不做什么

- **不**把全部验收判据塞进冒烟：多数需整链环境，语义是「验收」而非「冒烟」。
- **不**以 headless 回归替代 GUI 验收（契约）。
- **不**为了「看起来绿」而放宽负例判据或跳过矩阵格。
- **不**把「无目标负例」写成现状能力：它当前无承载者。
- **不**追求 PX4 / toolchain 的**从空目录重建**自动化：pin 一致性与「可从零重建」是两件事，后者未验证（[ADR-0005](0005-px4-toolchain-and-link.md#top)(g)）。

## Consequences

- 三个入口可独立执行，触发时机写入 `scripts/README.md`。
- 负例判据有**自测**守护（`scripts/checks/self/test_dds_contract_guard.py`），防止断言被悄悄放宽成「只看终态」；视觉路径退役有**防复活闸门**。
- **已知未修**：`full` 整链偶发 `air_hover_timeout`（约 1/10，与 GUI / headless、错峰参数均无稳定相关，重跑即过）。根因未定位，已在[整链排障速查](../conventions/整链排障速查.md#invalid-setpoints)登记为 infra 竞态。

## 代码位置

- 入口：`scripts/run/run_smoke.py`、`scripts/run/run_full_regression.py`、`scripts/run/run_regression_matrix.py`
- GUI 留证：`scripts/demo/capture_run.py`
- pin 门槛：`scripts/run/run_smoke.py` 的 `toolchain` 组 → `scripts/tools/toolchain_pin_check.py`
- 判据自测：`scripts/checks/self/test_dds_contract_guard.py`

## 参考

- 验收判定与覆盖矩阵：[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)
- 脚本单树与门禁：[ADR-0052](0052-script-single-tree-and-base-lib.md#top)
- PX4 工具链 pin：[ADR-0005](0005-px4-toolchain-and-link.md#top)
- 感知口径与视觉路径退役：[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)
