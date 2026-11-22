<a id="top"></a>
# ground-planning-baseline

## 问题

固定路点 + 静态障碍下，Hybrid A* 的规划基线是什么？改前（`0ee0385`）与工作树在**同输入**下结果是否一致？失败到底来自「输入拒绝」「几何不可通行」「预算耗尽」还是「不可解释的波动」？

## 相关决策

[ADR-0060](../../docs/adr/0060-static-navigation-performance-metrics.md#planning)（`planning_metrics_v1` 的口径与分母）、[ADR-0048](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top)（Hybrid A* 本体）、[ADR-0041](../../docs/adr/0041-geometry-metadata-instances-and-risk-map.md#top)（风险分档）。

## 运行

```
python3 scripts/tools/planner_replay_grid.py --map yard --out /tmp/agc-bench/yard.txt
install/agc_ground/lib/agc_ground/planner_replay /tmp/agc-bench/yard.txt --benchmark-json /tmp/a.json --budget 30
install/agc_ground/lib/agc_ground/planner_replay /tmp/agc-bench/yard.txt --validate-path /tmp/cand.txt
python3 scripts/tools/planning_metrics_report.py /tmp/agc-bench/benchmark.json --out report.json
```

批量矩阵台架源码随 run 归档在 `20261120-fixed-waypoint-ab/config/planning_bench.py`。

基线源码可从 Git 的 `0ee0385` 导出 `src/agc_ground`，用与 `build/agc_ground/CMakeFiles/planner_replay.dir/flags.make` 一致的编译器和选项重建 `planner_replay`。本机重建产物位于 `build/planner-baselines/0ee0385/`，同目录保存版本和编译器指纹。新 A/B 仍要记录实际构建条件和固定输入。

## run 表

| run_id | 矩阵 | 结论指向 |
|---|---|---|
| `20261120-fixed-waypoint-ab` | 3 图 × {spawn, lethal_goal} × {3 s, 30 s} × 3 次 | `metrics/planning_metrics_v1.json` |
| `20261120-stop-reason-recheck` | 同矩阵，单构建，走 `--benchmark-json` 取 `status`/`search_outcome`/`failure_reason` | `metrics/stop_reason.json`、`metrics/attribution.json` |
| `20261120-reproducibility-recheck` | 同一固定路点矩阵重建两套构建，核对路径与负例连通性 | `metrics/summary.json`、`metrics/ab_reproducibility.json` |
| `20261120-sparse-survey-static-ab` | `sparse_map` × 6 固定路点对 × {3 s, 12 s} × 2 构建 × 3 次 | `metrics/ab.json`、`report_ab.json`、`validation_latency.json`、`report_resources.json` |
| `20261120-planner-phase-profile` | `sparse_map` × 6 固定路点对 × {3 s, 12 s, 1 s 截断} × {默认, `-O2`} × {未插桩, 插桩} × 5 次 + 输入拒绝 + 外部复核 | `metrics/planner_phases.json`、`planner_phase_strata.json`、`gprof-*.txt`、`report.md` |
| `20261120-sparse-survey-fixed-waypoint-replay-build-ab` | `sparse_map` × 6 固定路点对 × {3 s, 12 s} × 2 构建（CMake 默认 `-O2` 前后）× 5 次，另加放宽预算档 {30 s, 60 s}、1 s 截断、输入拒绝与外部复核 | `metrics/ab.json`、`gprof_summary.json`、`report.md` |
| `20261121-sparse-survey-fixed-waypoint-replay-geometry-ab` | `sparse_map` × 6 固定路点对 × {3 s, 12 s} × 2 臂（`corridorClearance`/`sweepCollides` 采样复用前后，两臂同 `-O2`）× 5 次，另加放宽预算档 {30 s, 60 s}、1 s 截断、输入拒绝与两臂交叉复核 | `metrics/ab.json`、`gprof_merged.json`、`report.md` |

## 结论

- 两构建的状态计数相同，分别为 `valid_solution` 6、`invalid_solution` 12、`no_path` 18。原预登记正例组的墙钟 p50 为 3018.6 / 3019.7 ms，展开节点中位数为 5713 / 5493（工作树 / 基线）。
- 两组内部搜索预算为 3 / 30 s，外部报告预算为 12 / 60 s。3 s 带中途路径的 9 个试次被端点容差拒绝。`yard` 与 `sparse_map` 的 30 s 组均抵达目标，两个地图在两档预算合计 6/12 通过复核。三张图的 `lethal_goal` 均无路径。
- 原矩阵将 `dense_map` 生成路点计入正例，0.333 是这份原矩阵的描述性结果。复验矩阵按 [ADR-0049](../../docs/adr/0049-sparse-map-and-dense-map-negative-control.md#top) 将该路点对列入负例，并归档实际起终点，避免回放工具调整路点后沿用旧标签。
- 截断栅格被拒绝（exit 2 + `bad grid data`），换回合法图后恢复规划。
- `20261120-stop-reason-recheck` 的 12 个 `partial` 全部因 `search_timeout` 归 `timeout`。`dense_map` 生成路点在当前栅格与保守圆形车体模型下不连通，半径 0.8573 m 时目标连通块为 395 格，半径 0.60–1.00 m 的采样档均不连通。30 s 组的 32.13 m 端点误差记录为求解观测，负例标签依据独立连通性核验。
- `20261120-reproducibility-recheck` 的两构建在 36/36 个试次的状态、路径哈希和复核结果上一致。展开节点数有 12 处差异，均对应预算耗尽的试次。半径 0.9326 m 的圆盘核验再次确认该 `dense_map` 路点对在所用栅格下不连通。高密度场景 `sparse_survey` 的选用见 [ADR-0049](../../docs/adr/0049-sparse-map-and-dense-map-negative-control.md#scenarios)。本矩阵的证据范围是固定路点回放。
- `20261120-sparse-survey-static-ab` 在 `sparse_map` 的 36 对试次中，分类字段与 candidate 路径及复核结果逐值相同。6 对 partial 是 3 s 预算截断，路径尾部随墙钟变化（同构建重复亦然）。27 次外部复核在两档预算的 p50 分别为 0.46 ms 和 0.35 ms，最大 0.86 ms。复核耗时与路径点数相关 0.994、与求解预算相关 0.030。报告生成 p50 为 0.03 s，峰值 RSS 约 15 MB。
- 同一矩阵的改后构建有 27 次进入路径优化，`log/stdout/` 记录的优化耗时中位数为 0.2 ms、最大 0.3 ms（日志精度 0.1 ms）。这 27 次的求解调用耗时中位数约为 2.68 s。现有记录将建场、搜索和求解器内部复核合计在求解调用中，尚无各自的耗时占比。

- `20261120-planner-phase-profile` 的 `-O2` 插桩组中，搜索段占求解墙钟 p50 的 **99.6%（35 个 `candidate`）**及 **99.7%（13 个 `partial`）**，搜索中位数分别为 1418.3 ms 和 3002.2 ms。四个固定路点的 `gprof` 样本里，走廊净空与扫掠碰撞检查的 self time 合计为 **92.9%–94.8%**。外部复核 p50 1.09 ms、p95 2.14 ms。`-O2` 插桩与未插桩结果 65/65 一致。
- `-O2` 插桩组的 15 次原始 `no_path` 包含 10 次 `goal_not_free`（搜索 p50 0.005 ms）和 5 次 `dynamics_infeasible`（搜索 p50 3221.119 ms）。三个 1 s 截断试次均为 `partial`，截断输入单列为拒绝。按原始失败原因归类后，两类 `no_path` 的成本应分别报告。
- 无优化构建与 `-O2` 的 `candidate` 数分别为 5 和 35，跨构建的候选组中位数来自不同样本。在两构建均返回候选的同一路点、同一 12 s 预算的 5 对试次上，两边均展开 19,170 个节点。搜索 p50 从无优化的 10.159 s 降至 `-O2` 的 1.092 s。该对照对应归档的单一路点输入。
- `20261120-sparse-survey-fixed-waypoint-replay-build-ab` 只比较离线 `planner_replay` 的默认构建选项。主矩阵的 5 对共同收敛试次路径哈希与展开数一致，墙钟 p50 从 10509.6 ms 降至 1102.7 ms（9.53×）。放宽预算档四组共同收敛样本的加速比为 9.25×–9.30×。放宽档 18 对中，15 对状态、路径与展开数一致，其中 12 对为 `candidate`，3 对为 `no_path`。4 条同哈希路径的共同复核判定与净空逐值一致。
- 主矩阵 30 对状态变化中，25 对从预算截断的 `partial` 变为 `candidate`，另 5 对改前是在 3 s 预算附近因内部动力学复核失败而返回 `no_path`，改后得到候选。保留这 5 对的原始 `dynamics_infeasible` 原因。1 s 截断对照均为 `partial`，路径尾部随展开进度变化。
- 构建归档确认默认优化只应用于 `planner_replay`，且显式 Debug、`-O0`、Release 均保留对应标志。`-O2` 的两个 `gprof` 样本中，走廊净空与扫掠碰撞检查合计占采样 self time 的 94.6%–95.9%。
- `20261121-sparse-survey-fixed-waypoint-replay-geometry-ab` 两臂均以 `-O2` 构建。主矩阵 35 对共同产出候选的试次均返回相同的状态、`search_outcome`、`failure_reason`、展开数与路径哈希。放宽预算档 15/15 对语义一致。18/18 组交叉复核的有效性和净空字段一致，含净空缺测。
- 主矩阵 7 组共同产出候选的试次，零插桩墙钟 p50 加速 **1.42×–1.47×**。两个剖面路点的走廊净空单节点成本加速 1.50×–1.69×，扫掠检查加速 1.64×–1.76×。其中 `spawn_to_goal` 的两处热点合计从 47.9 降至 27.9 µs/节点。私有宏只在 `planner_replay` 启用。[对照报告](20261121-sparse-survey-fixed-waypoint-replay-geometry-ab/metrics/report.md)
- 原始试次表含 196 行，其中 30 行为放宽预算档、36 行为独立复核。主矩阵基线有 10 次 `partial / search_timeout`，1 s 截断档两臂各有 3 次。按失败原因均计入搜索超时。外层进程预算为 600 s，各组触发次数为 0。

## 保留理由

保留固定输入、复核器与原始试次，用于重放规划基线和复核 ADR-0060 草案。
