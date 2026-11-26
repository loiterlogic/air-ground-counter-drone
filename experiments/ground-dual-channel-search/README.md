> 本文件是 campaign 的一页入口；细节与数字见各 run 的 `metrics/report.md`。

# ground-dual-channel-search

## 问题

双通道样例（`double_channel`）上，两条**完整**的 SE(2) 见证路径究竟是不是现有 Hybrid A* on SE(2) 搜索**自己找到**的？在**同一份栅格字节、同一组起终点/航向/速度、同一套后处理与预算**下，把三种调用方式逐项对照：

| 组 | 调用 | 搜索次数 | 每次扩展/时间上限 |
|---|---|---|---|
| `baseline` | `--channel-comparison baseline` | 1 次 | 60000 次扩展 / 3.0 s |
| `unguided-split` | `--channel-comparison unguided-split` | 2 次，无引导 | 首试 30000 / 1.5 s；后试只拿实际剩余 |
| `guided` | `--channel-comparison guided` | 2 次，每门一条栅格引导 | 同上，每试带门号引导 |

总预算 3.6 s（= 3.0 s 搜索 + 0.35 s 优化 + 0.25 s 复核余量）、累计 60000 次扩展上限对三组**逐值相同**。

**准入修正（2026-11-25 run B）**：只有生成**两条门号不同、各自只穿自己那道门**的栅格引导时才启用引导搜索；否则 `guided` 退回与 `baseline` **同一个**现行引擎（单次搜索、无引导）。修正前只要凑够两条引导（哪怕只有一门）就启用，于是单通道夹具上出现 `no_path` 的真实反例。

**等预算消融**覆盖 48 个预登记双门布局，每臂重复 3 次，另有历史回归、健壮性探针、独立可通行见证与独立路径复核。主验收结论为**证据不足**。B 对 S 的结果支持通道机制的增量。正式试次使用 `backend=offline`、`mode=planner_replay`，归档清单中的 `backend` 字段为空。见 [封存的预登记口径](20261126-ground-dual-channel-search-194420-5164/config/frozen_criteria.md)。

## 相关决策

[ADR-0048](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top)（引擎本体、复核顺序、失败语义）、[ADR-0057](../../docs/adr/0057-ground-replan-budget-and-lifetime.md#top)（端到端预算与提交门）、[ADR-0060](../../docs/adr/0060-static-navigation-performance-metrics.md#top)（指标口径）、[ADR-0035](../../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top)（栅格语义）、[ADR-0059](../../docs/adr/0059-codex-dsh-handoff.md#top)（交接）。

## 场景与参数范围

- 主夹具 `double_channel`：100×60 栅格、0.5 m 分辨率，墙列 = 第 50 列（世界 x = 25.25 m），两个门 `[6,11]` 与 `[49,54]`（各 5 格 = 2.5 m 自由宽，门宽门槛 1.2781 m）。
- 起终点/航向/速度、生产参数（`PlannerParams` C++ 默认值，与 `ground.yaml` 同源）全部不注入；只注入搜索时限做短预算探针。
- 重复：3 次正式试次 × 3 组，顺序交错（每轮 baseline → unguided-split → guided），另有 2 轮热机（不入统计）。同一 (组, 重复) 的**状态、扩展数、路径位姿逐字节相同**——这只证明单夹具的复现性，不是跨场景结论。
- 反例：`single_channel`（只一门）、`unknown_goal`（目标不可达 → 部分路径）、`closed_wall`、`closed_box`（无完整路径）。
- 安全层全程关闭，只做离线回放。

## 入口

```bash
# run A：准入修正前（每门一条引导即启用，不要求两条）
RUN=experiments/ground-dual-channel-search/20261125-ground-dual-channel-search-205108-be53
python3 $RUN/config/channel_bench.py --out $RUN --reps 3 --warmup 2
python3 $RUN/config/independent_check.py $RUN

# run B：准入修正后（要求两条不同门号的引导）
RUN=experiments/ground-dual-channel-search/20261125-ground-dual-channel-search-210143-fffe
python3 $RUN/config/channel_recheck.py --out $RUN --reps 3 --warmup 2
python3 $RUN/config/independent_check.py $RUN
python3 $RUN/config/guard_admission_check.py $RUN
python3 $RUN/config/build_report.py $RUN

# run D：48 布局等预算消融（A/B/S）
RUN=experiments/ground-dual-channel-search/20261126-ground-dual-channel-search-194420-5164
python3 $RUN/config/gen_main_grids.py $RUN/config/grids
python3 $RUN/config/build_witnesses.py $RUN $PWD/build/agc_ground/planner_replay
python3 $RUN/config/snapshot_identity.py $RUN
python3 $RUN/config/robustness_probe.py $RUN
python3 $RUN/config/guard_fallback_check.py $RUN
python3 $RUN/config/channel_batch.py $RUN --phase main --reps 3
python3 $RUN/config/channel_batch.py $RUN --phase history --reps 1
python3 $RUN/config/history_check.py $RUN
python3 $RUN/config/analyze.py $RUN
python3 $RUN/config/protection_check.py $RUN
python3 $RUN/config/make_figures.py $RUN
python3 $RUN/config/build_report.py $RUN
python3 scripts/tools/evidence_archive.py --run-id 20261126-ground-dual-channel-search-194420-5164

# 单次最小复验（固定二进制，SHA256 见下）
BIN=build/agc_ground/planner_replay   # sha256 见各 run 的 config/run_identity.json
$BIN $RUN/config/grids/main_00_w56_lo12_up44_s1525_g1525.txt --channel-comparison guided
$BIN $RUN/config/grids/main_00_w56_lo12_up44_s1525_g1525.txt --channel-comparison baseline
$BIN $RUN/config/grids/main_00_w56_lo12_up44_s1525_g1525.txt --channel-comparison unguided-split
$BIN $RUN/config/history_grids/double_channel.txt --channel-comparison guided
$BIN $RUN/config/history_grids/single_channel.txt --channel-comparison guided
```

## run 表

| run_id | 矩阵 | 结论指向 |
|---|---|---|
| `20261125-ground-dual-channel-search-205108-be53` | 准入修正前：`double_channel` × 3 组 × 3 次（+2 轮热机）；4 个反例 × 3 组；6 档短预算探针；独立几何复核 + 独立 `--validate-path` | `metrics/trials_summary.json`、`metrics/counterexamples.json`、`metrics/budget_probes.json`、`metrics/independent_validation.json`、`metrics/independent_geometry.json` |
| `20261125-ground-dual-channel-search-210143-fffe` | 准入修正后：同一矩阵重跑，并新增单通道 baseline/guided 逐位姿对拍、双引导准入核对、与上一轮 guided 路径/扩展对拍 | `metrics/guard_admission.json`、`metrics/single_channel_guard.json`、`metrics/previous_run_parity.json`、`metrics/trials_summary.json`、`metrics/report.{json,md}` |
| `20261126-ground-dual-channel-search-184947-80e5` | 第三步首批消融的**第一次跑批**（作废样本，仅留档）：A 仍带槽内重试、A/S 的 `path_gate` 恒 −1，不符冻结口径 | `metrics/main_trials.json`、`metrics/report.md`；差异登记在该 run 的 `config/run_identity.json` |
| `20261126-ground-dual-channel-search-191900-66cd` | 口径已对（A 单次、B/S 双槽与槽内重试）但构建类型为 `RelWithDebInfo`；过渡证据，不作正式结论 | `metrics/report.md`、`metrics/analysis.json` |
| `20261126-ground-dual-channel-search-194420-5164` | 第三步首批消融的**正式跑批**：48 布局 × 3 臂 × 3 重复、15 个历史夹具 × 3 臂、16 项健壮性探针、独立见证与独立路径复核、守卫回退等价核对 | `metrics/report.{json,md}`、`metrics/analysis.json`、`metrics/history_regression.json`、`metrics/protection_check.json`、`metrics/witness_eligibility.json`、`metrics/robustness_probes.json`、`metrics/guard_fallback.json`、`metrics/candidate_accounting.json` |
| `20261126-ground-multichannel-guide-strength-202323-8894` | 同一 48 布局 × 7 臂 × 3 重复，带强度保护门、选中路径单独复核与 `main_27` 专项 | [正式分析](20261126-ground-multichannel-guide-strength-202323-8894/metrics/analysis_rep0.json)、[复验命令](20261126-ground-multichannel-guide-strength-202323-8894/config/README.md)、[证据清单](20261126-ground-multichannel-guide-strength-202323-8894/config/evidence_manifest.json) |
| `20261126-ground-multichannel-clearance-212913-eeee` | 同一 48 布局 × 4 臂 × 3 重复，搜索固定为 `(1.5, 0.6)`，构造回退与净空择优做配对消融 | [正式分析](20261126-ground-multichannel-clearance-212913-eeee/metrics/analysis_rep0.json)、[专项原始记录](20261126-ground-multichannel-clearance-212913-eeee/metrics/special_main23.json)、[复验命令](20261126-ground-multichannel-clearance-212913-eeee/config/README.md) |

## 结论（带数字）

### 1. 两条完整见证不是 `baseline` 找到的，是 `guided` 组带门引导的两次搜索各自找到的（2026-11-25 run B，3 次重复逐值一致）

| 组 | 状态 | 总耗时中位数 | 扩展数中位数 | 完整路径 | 过门 |
|---|---|---|---|---|---|
| baseline | `partial` ×3 | 2.568 s | 60000 | 0/3 | 门 1 |
| unguided-split | `partial` ×3 | 2.592 s | 60000 | 0/6 | 无 |
| guided | `candidate` ×3 | **0.031 s** | **210** | 6/6 | 门 1 与门 0 |

### 2. 两条路径都过独立复核，且各走各的门

| 路径 | 门号（引导→实际穿越） | 位姿数 | 扩展 | 长度 | 最大曲率 | 最小净空 | 目标偏差 | 独立复核 |
|---|---|---|---|---|---|---|---|---|
| guided/attempt0 | 1 → 1 | 214 | 112 | 48.96 m | 1.047 /m | 0.25 m | 0.000 m | `valid=true` |
| guided/attempt1 | 0 → 0 | 205 | 98 | 46.71 m | 1.042 /m | 0.25 m | 0.000 m | `valid=true` |

穿越点：门 1 在行 50.3（世界 y ≈ 25.2 m），门 0 在行 9.5（世界 y ≈ 4.8 m）。曲率落在 `kappa_max = 1.0` 的离散化容差 1.0625 内。净空 0.25 m 是足迹外缘到阻挡格的第一圈距离。

### 3. 第三步首批等预算消融（2026-11-26 run D，正式跑批）

**主验收：证据不足。** 48 个预登记布局、每实例首个正式三臂配对：

| 对照 | n | 基准独胜 | 处理独胜 | 双双成功 | 均未成功 | 处理成功率 | 基准成功率 | 差值 | 95% 差值区间 |
|---|---|---|---|---|---|---|---|---|---|
| B vs A | 48 | 1 | 8 | 39 | 0 | 97.9% | 83.3% | +14.6 pp | [−5.98, 32.17] pp |

- 门槛 1（+5 pp 且区间下界 > 0）：**未满足**——点估计 +14.6 pp 达标，但保守 Clopper–Pearson 差值区间下界 −5.98 pp。
- 门槛 2（区间下界 ≥ −1 pp 且 p95 降 ≥ 20% 或执行时长降幅中位 ≥ 10%）：**未满足**——时延侧大幅达标（p95 2.602 s → 0.054 s，降幅中位 97.9%，区间 [97.76, 98.11]），但成功率区间下界低于 −1 pp。
- 因此本批**不通过**，按预登记判为证据不足；不得据此进入节点提交与整链验证。

| 臂 | 完整到达 | 部分 | 超时 | 无路径 | 扩展中位 | p50 | p95 | 最大 |
|---|---|---|---|---|---|---|---|---|
| A | 40/48 | 7 | 0 | 1 | 49908 | 2.161 s | 2.602 s | 2.609 s |
| B | 47/48 | 0 | 0 | 1 | 304 | 0.041 s | 0.054 s | 0.058 s |
| S | 0/48 | 46 | 0 | 2 | 60000 | 2.612 s | 2.666 s | 2.709 s |

**同切分对照支持通道机制的增量。** B/S 成功率差 +97.9 pp，95% 区间 [78.70, 99.97] pp，p95 降幅中位 98.0%，区间 [97.81%, 98.16%]。同为双槽并采用相同的槽内重试触发类别，B 有 27 个请求的 32 个槽触发重试，S 有 2 个请求的 4 个槽因剩余预算不足跳过重试。B 的通道机制包括 OPEN 优先级偏置、指定门复核及其触发的重试。S 的 48 个实例均耗尽 60,000 次累计扩展，46 个产出部分路径，2 个因复核失败无路径。

**成功子集质量**。双方完整成功的 39 个配对中，A/B 路径长度中位为 43.495 m / 44.790 m，最大曲率中位为 0.308 /m / 0.909 /m，最小净空中位为 0.750 m / 0.250 m，预计执行时长中位为 30.659 s / 39.074 s。逐对预计执行时长的相对增幅中位为 27.7%，95% 区间为 [16.10%, 46.33%]。B 唯一的完整路径失败例在两个门的槽内重试后均因曲率超限被拒，见 [失败原始记录](20261126-ground-dual-channel-search-194420-5164/metrics/raw/main_27_w52_lo15_up50_s1725_g1325__B__rep0.json)。

### 4. 历史回归、负控与健壮性（run D）

- 15 个历史夹具三臂全部保持预期语义：`double_channel` 的 B 交付两条分别过门（0 与 1）的完整路径；`blocked_goal`/`closed_box`/`closed_wall`/`narrow_channel_blocked`/`dense_map` 三臂均拒绝或只给安全部分路径；`rotate_start`、`open_direct`、`short_path`、`single_channel`、`narrow_channel_ok`、`dense_map_local`、`unknown_goal` 三臂均符合预期。
- 16 项健壮性探针全部通过：已知空引导历史崩溃输入 `grid_pose_fail*.txt` 三臂均无段错误；空图拒绝（rc=2）；非法预算（0 / −1 / 61）拒绝；0.05 s / 0.2 s 预算耗尽给出显式非候选状态；单门夹具 `admitted=false` + `fallback_to_baseline=true`。
- **守卫回退等价核对**（`metrics/guard_fallback.json`）：单独构造「两门可检出但其中一门引导路线为空」的栅格，B 的 `admission_detail = "guide 0 has empty route"`，回退后状态、扩展数（58741）与逐位姿同 A 完全一致，且引导准备的 17 ms 计入请求总时长（2.612 s vs 2.603 s）。
- 独立复核：140 条被选中路径（三臂、48 实例）独立 `--validate-path` 全部 `valid=true`，过门与声明门号无一处不符，无一条超出 3.6 s。
- 稳定性：重复 0/1/2 的成功数逐轮一致（A 40、B 47、S 0）。

### 5. 本批未验证的边界

- 只做**离线回放**：未进节点提交、未做 GUI 取证、未验证规划期间地图/目标变化、车辆偏离、起步证据等待、部分路径接续与旧路径过期。计划要求「通过离线收益门才安排节点提交与整链验证」，本批未过门，故这些一项都未开。
- 栅格覆盖单列截面与两门，包含门宽不同的 `(5,7)` 和 `(7,5)` 分层。多墙列、门部分遮挡和真实感知噪声下的截面选择仍待验证。
- 正式回放分别记录地图预处理和通道准备耗时，另记录候选时段及端到端总耗时。候选时段合计了搜索、后处理和复核。
- 引导的净空偏好未与 `clearance_target_m = 1.2 m` 对齐：B 的 0.25 m 是「过复核」而非「质量达标」，本批只记录事实。
- 主验收未过的直接原因不是 `false` 结论而是**置信区间宽度**：48 个样本里 A 独败 8 例、B 独败 1 例，差值点估计 14.6 pp，但两项各 97.5% 的 Clopper–Pearson 区间下界仍是负值。要达到下界 > 0，需要更大分母或更高一致性。
- 三次跑批的关系：`…184947-80e5` 作废（A 仍带槽内重试、A/S 的 `path_gate` 恒 −1，不符冻结口径）；`…191900-66cd` 口径已对但构建类型是 `RelWithDebInfo`（触发 `check_build_type_consistency` 失败、与全仓 `Release` 不一致），只作过渡证据；`…194420-5164` 是 `Release` 正式跑批，本页数字以它为准。三次的分母、配对与结论方向一致，仅时延绝对值随构建优化不同。

<a id="guide-strength-results"></a>
### 搜索引导强度筛选

同一 48 个布局上，现行单次搜索 A 和现行多通道 B 的首个正式配对，与首批封存记录的结果语义、扩展数、过门和位姿一致。搜索保护门为 p95 不高于 0.309 s、扩展中位数不高于 5,264.9，并保留 B 的 47 个完整成功布局。配对质量以 B 为参照。

| OPEN 系数 / 门中线系数 | 完整路径 | p95 | 扩展中位数 | 搜索保护 | 预计执行时长配对降幅中位 |
|---|---:|---:|---:|---|---:|
| 3.0 / 0.6（B） | 47/48 | 53.8 ms | 304.5 | 参照 | — |
| 1.5 / 0.6 | 48/48 | 54.6 ms | 348.5 | 通过 | 3.0% |
| 0.75 / 0.6 | 48/48 | 915.9 ms | 6,441.0 | 代价超限 | 12.0% |
| 3.0 / 0.3 | 47/48 | 53.2 ms | 301.5 | 丢失 `main_15` | −6.0% |
| 1.5 / 0.3 | 48/48 | 58.8 ms | 380.5 | 通过 | −2.5% |
| 0.75 / 0.3 | 48/48 | 896.4 ms | 8,092.5 | 代价超限 | 13.1% |

五种设置的配对最小净空增量中位数均为 0 m，全部未达 0.25 m 门槛。OPEN 系数 0.75 在两个门中线惩罚档均出现代价超限。0.75 的两臂预计执行时长降幅区间分别为 [9.04%, 21.13%] 与 [7.97%, 20.68%]。无一臂通过全部筛选门。

`main_27` 的栅格门区间为下门 `[12,19)`、上门 `[48,53)`。现行 B 的逐门诊断中，四次搜索都得到完整回溯。两门首次默认构造的角加速度分别为 2.02958、2.06627 rad/s²，重试的最大曲率分别为 1.30403、1.26066 m⁻¹，各级回退也未通过。补充诊断复现封存的 202 / 283 扩展，峰值位于门外路径。五种新设置均在原预算内从下门通过最终复核。只降低 OPEN 系数也能救回，现有对照支持两种降权方式均可改变这一例的构造结果。见 [逐阶段诊断](20261126-ground-multichannel-guide-strength-202323-8894/metrics/special_baseline_audit.txt)。

正式跑批的 OPEN 传参已修复并核对生效，分析采用修复后的 1,008 条记录。独立复核覆盖 978 条完整路径及补查的 21 条部分路径，全部通过。固定臂顺序见 [实际配对顺序](20261126-ground-multichannel-guide-strength-202323-8894/config/observed_pairing.json)。这是已用布局上的离线筛选，沿用首批的主验收结论。

<a id="clearance-results"></a>
### 净空改进对照

专项 `main_23` 中，旧强度的上门重试回溯以 1.25 m 净空直接通过原始折线回退。强度降到 `(1.5, 0.6)` 后，上门首次和重试回溯的净空分别为 0.75 m 和 0.50 m。各自构造后净空保持，首次默认构造受 2.074 rad/s² 角加速度约束拒绝，重试默认构造受 1.191 m⁻¹ 曲率约束拒绝。下门从回溯到入选保持 0.50 m，基线择优只剩下门。构造回退在同一上门首次回溯上恢复了 0.75 m 的合法候选，构造回退臂和组合臂均选中它，预计执行时长由 47.62 s 降至 44.34 s。

| 臂 | 完整路径 | 端到端 p95 | 净空改善布局 | 净空增量中位数 |
|---|---:|---:|---:|---:|
| 基线 | 48/48 | 55.7 ms | — | — |
| 构造回退 | 48/48 | 60.8 ms | 1/48 | 0.00 m |
| 净空择优 | 48/48 | 56.0 ms | 4/48 | 0.00 m |
| 构造回退加净空择优 | 48/48 | 60.3 ms | 5/48 | 0.00 m |

基线有 40 个布局的两门候选均通过标准复核。单独净空择优在其中 4 个布局换了路径。单独构造回退执行 8 次，通过 2 次，最终改善的是 `main_23`。组合臂改善的是两类布局的并集。所有处理臂通过搜索保护门，扩展数中位为 348.5，预计执行时长的配对相对增幅中位均为 0%。净空增量的描述性 95% 区间均为 [0, 0] m，三种设置均未通过整批质量门。

正式记录来自修正次槽剩余预算后的重跑。576 条选中路径均通过独立复核，搜索回溯对拍一致。逐试核对中，端到端最大耗时为 65.6 ms，将候选准备和完整救回耗时计入优化预算的最大保守用量为 9.14 ms。归档的实际 SHA-256 为 `bcc62a7032eb60817ca5d85431557003f75929b8592e1c53d30dd4e2b17ad72b`，包含清单在内的 2,401 个文件核验一致。见 [证据清单](20261126-ground-multichannel-clearance-212913-eeee/config/evidence_manifest.json) 与 [取回校验](../_archive/ground-dual-channel-search/20261126-ground-multichannel-clearance-212913-eeee.tar.retrieval.json)。

<a id="adaptation-completion"></a>
## 等预算验收收口

**本批生产准入结论为证据不足。** 现行单次 Hybrid A* 是生产默认链。多通道引导及构造回退保留为可复验的实验实现。固定参考项在单候选配对中未显示增量。多通道的在线证据覆盖固定双门夹具的正向跟踪和请求失败回退，正式节点提交和整链验收仍待独立收益与安全证据。见 [ADR-0048 的生产准入裁定](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#multichannel-admission)、[固定参考配对](../ground-path-guidance/README.md#top)、[固定夹具 GUI 证据](../double-channel-gui-tracking/README.md#top)。

### 固定 48 例的准入上限

强度消融的现行链每次重复都完成 40/48。`(1.5, 0.6)` 已完成 48/48，端到端 p95 为 54.6 ms，现行链为 2.605 s。在同一组布局和固定的现行链结果下，最佳可能的配对为 8 个多通道独胜、0 个现行链独胜、40 个共同成功。其成功率差为 +16.67 个百分点，按冻结口径所得 95% 差值区间为 **[−2.14, 32.19] 个百分点**。下界低于改善分支的 0 和非劣分支的 −1 个百分点。在这 48 例上继续调参或重复回放，无法让成功率证据达到这两条门槛。见 [首批冻结判据](20261126-ground-dual-channel-search-194420-5164/config/frozen_criteria.md) 与 [强度消融逐试记录](20261126-ground-multichannel-guide-strength-202323-8894/metrics/main_trials.json)。

复算取强度消融 `repetition=0` 的 `A` 与 `G1`，配对键为 `instance`。用两项各 97.5% 的 Clopper–Pearson 区间相减。从 8/48 得独胜比例下界 0.065875，从 0/48 得独败比例上界 0.087249，相减为 −0.021374。两臂共同成功的 40 对中，最小净空中位从 0.75 m 降至 0.25 m，预计执行时长逐对相对增幅中位为 30.2%。

### 已生成候选的净空上限

以净空对照 `repetition=0` 的 `BASE` 入选净空为参照，对每个布局取组合臂 `candidates` 内 `complete=true` 的最大 `clearance_m`。保留 10% 时长容差时，最多 5/48 个布局可改善至少 0.25 m。放开时长限制作反事实上界，最多也只有 **10/48**，净空提升中位仍为 **0 m**。因此现有候选集中，重排不足以达到整体净空门。统计上限与已测路径质量共同限制了生产准入。见 [候选与质量逐试记录](20261126-ground-multichannel-clearance-212913-eeee/metrics/main_trials.json)。

## 保留理由

第 1 条（问题可复用：判定「完整见证是否由现有 SE(2) 搜索实际找到」、以及第三步首批等预算消融的收益与归因）、第 2 条（被 [ADR-0048](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top) 与 [ADR-0057](../../docs/adr/0057-ground-replan-budget-and-lifetime.md#top) 引用）、第 3 条（入口命令 + `config/` 快照 + 证据 manifest + 本地不可变归档与取回校验）、第 4 条（本页带数字结论）、第 5 条（结构化指标 + 原始 JSON）。
