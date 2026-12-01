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
| `./run_demo.sh test` | 9 组离线冒烟（不编译） | 每次提交 | 否 | 300 s 上限 |
| `scripts/run/run_full_regression.py` | `full` 整链 2 场景及实际地面执行口发布者 | 接线或启动语义变更、定时 | 是 | 单场景默认 300 s |
| `scripts/run/run_regression_matrix.py` | 空地上静止、直线和圆周目标跟随 | 里程碑 | 是 | 按各组墙钟预算 |

整链回归使用空地静态跟踪配置和短名预设 `timeout_check`。矩阵直接选择目标运动规则；丢包配置为三组共用条件。[ADR-0062](0062-workbench-run-configuration.md#top)

三者**不得互相替代**：headless 回归替代不了 GUI 验收；离线冒烟也证明不了整链能力。日常可用 `test --fast --base <ref>` 只跑受影响的离线门禁；需要编译时用独立的 `./run_demo.sh fast`，它按 colcon 下游闭包构建、运行受影响的 C++ gtest，再执行离线冒烟。`test --only cpp_unit` 只运行已有构建产物，合入前与全量 L1 配套执行。面向 `main` 的 PR 与合并队列统一使用容器检查 `agc-pr`，验证无宿主构建树的 lightweight 闭环；通过不替代宿主（native）验证、`full` 整链或 GUI 验收。

<a id="negative"></a>
### (b) 负例必须「加严」判定

只断言「终态是 `MISSION_FAILED`」是**无效**的——链路没起来也会失败。负例通过还须同时证明**失败原因是看不见**：

- `visibility_rate == 0.0`（整个 episode 从未认可见目标）；
- `reason_code == TIMEOUT`；
- 无任何 `cco_exposure_s > 0`（没有「看见过」的证据）。

**该负例当前无有效承载者，已从矩阵移除。** 「视场收窄到近零」需要感知的几何门控被消费；但观测话题当前无人订阅，而目标真值发布者无几何门控、不分远近 ⇒「看不见」**无法构造**。

> 实跑到 `MISSION_FAILED(TIMEOUT)` 只是时间预算到点，不是被感知拒；用无人消费的门控当「负例成立」的证据属**错口径**。

恢复需给真值发布者加可致盲开关（`confidence < confidence_min` 或 `drop_prob = 1.0`），属**新决策、未立项**。上面三条加严判据**保留**，作为恢复后的判据模板。

<a id="vision"></a>
### (c) 「某臂不要求成功」的判据纪律

矩阵没有视觉代价格，也没有「视觉判定口径」。对将来任何「某臂不要求成功」的判据，保留的纪律是：

**不要求成功的臂，必须给出可判定的事实清单**，否则「没成功」与「没跑起来」无法区分。可复用的三条是：证据可区分 / 代价可测 / 不得假成功。

<a id="infra"></a>
### (d) infra 与能力失败分开统计

`ready=false`、`wall_watchdog_timeout`、`launch_early_exit`、`air_hover_timeout` 属 **infra**，标记为 `INFRA` 而非 `FAIL`。把它们混进「能力失败」会让通过率失去意义，也会诱导「改预算」这种假修复。

<a id="gui"></a>
### (e) GUI 验收独立留证

`scripts/demo/capture_run.py --scene <可达终态场景>` 取三张代表帧和连续帧，输出含 `run_exit`、帧数和 `skyband` 图像诊断的 `capture-manifest.json`。代表帧按时间线和画幅选择。场景需要能达到终态，默认场景在 GUI 下偶发 `air_hover_timeout` 时可能缺少状态跳变。取帧和时间窗缺项在 manifest 登记。

`agc_world.sdf` 中的 `MinimalScene` 使用 50 m 正俯视机位，画面北朝上、东朝右，优先保证近处模型可辨认。水平视场显式设为 90°，与 Gazebo GUI 8 的渲染器默认值一致。俯视探针通过 `gz.msgs.GUICamera` 的 `pose` 请求调整显示相机，只在服务返回 `data: true` 后取帧。像素复现属于独立静态验证，需要核对实际相机位姿、视口大小、渲染后端和加载的世界，并记录稳定窗口内的帧序列。服务应答只证明请求被接受。[Gazebo GUI 8 配置解析](https://github.com/gazebosim/gz-gui/blob/gz-gui8/src/plugins/minimal_scene/MinimalScene.cc#L1442-L1459)

俯视探针在收到应答后读取 `/gui/camera/pose`，取 2 s 窗口的最后一条样本。请求匹配容差为位置 0.01 m、姿态夹角 0.1°。`forced_topdown` 对应匹配为 `true`、可测但不匹配为 `false`、缺少有效回读为 `null`。`skyband` 是受地面覆盖、视口和背景影响的图像比例，只作诊断。

真实 GUI 复验在静态 `sparse_map` 上两次确认 118 m 位姿，误差均为 0，平灰比例均为 0.1292。固定 831×952 视口下，用已知坐标平面标定板测得 90° 配置为 90.086°，60° 阳性对照为 60.056°。比较静态像素时，记录相机请求和实体到达事件。两者分别可使同位姿画面出现局部差异。[位姿与投影标定证据](../../experiments/gui-camera-pose-calibration/README.md#top)

<a id="toolchain"></a>
### (f) toolchain pin 一致性进冒烟

`scripts/tools/toolchain_pin_check.py` 若只有单测而没有门槛，等于不跑。故接入冒烟 `toolchain` 组。pin 清单真源仍是 `toolchain/README.md` 的机器可读块（[ADR-0005](0005-px4-toolchain-and-link.md#top)(c)），本项只负责「每次提交都验证它没漂」。

## 不做什么

- **不**把全部验收判据塞进冒烟：多数需整链环境，语义是「验收」而非「冒烟」。
- **不**以 headless 回归替代 GUI 验收（契约）。
- **不**为了「看起来绿」而放宽负例判据或跳过矩阵格。
- **不**把「无目标负例」写成现状能力：它当前无承载者。
- 默认冒烟不重编 PX4 / Agent。宿主 pin 一致性、容器源码校验与干净环境端到端重建是独立证据，不互相替代（[ADR-0005](0005-px4-toolchain-and-link.md#clean-rebuild)）。

## Consequences

- 三个入口可独立执行，触发时机写入 `scripts/README.md`。
- 负例判据有**自测**守护（`scripts/checks/self/test_dds_contract_guard.py`），防止断言被悄悄放宽成「只看终态」；退役物有**防复活闸门**。
- **空中启动与整链韧性分开验收**：启动事务按当轮实际悬停证据交接；`air_hover_timeout` 仍计基础设施故障，不用历史偶发率代替当前验证。正常关闭中的非预期进程信号退出也计基础设施故障，即使此前已到达任务终态或写出摘要。桥断流、复位与冷启动分别由[韧性探针](../../scripts/checks/check_resilience_soak.py)采证；单轮通过不代替长时浸泡。

## 代码位置

- 入口：`scripts/run/run_smoke.py`、`scripts/run/run_full_regression.py`、`scripts/run/run_regression_matrix.py`
- GUI 留证：`scripts/demo/capture_run.py`
- pin 门槛：`scripts/run/run_smoke.py` 的 `toolchain` 组 → `scripts/tools/toolchain_pin_check.py`
- 判据自测：`scripts/checks/self/test_dds_contract_guard.py`

## 参考

- 验收判定与覆盖矩阵：[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)
- 脚本单树与门禁：[ADR-0052](0052-script-single-tree-and-base-lib.md#top)
- PX4 工具链 pin：[ADR-0005](0005-px4-toolchain-and-link.md#top)
- 感知口径与不可见性边界：[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)
