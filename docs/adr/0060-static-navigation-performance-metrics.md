<a id="top"></a>
# 静态导航性能指标按可用性、质量、稳定性和资源分别报告

> **结论**：感知用证据层三态统计，规划用固定路点与共同复核器比较，安全层并报决策正确性与开销。报告保留分母、样本数、缺失和失败原因。

## Status

proposed（2026-11-19）

## 背景

感知的规划层包含膨胀代价，拿它直接评价几何会混入风险策略。二值占据分数还会把障碍误清为空闲与障碍没有得到结论混在一起。路径规划的搜索时间、ROS 提交时间、可行路径质量及不可达场景需各有适用范围，才能比较不同算法。

## 决策

<a id="classification"></a>
### 分类

| 类别 | 感知与建图 | 固定路点规划 | 避碰安全层 |
|---|---|---|---|
| 可用性与正确性 | 有效帧数、空间支持来源、未知率、障碍误清率 | 预登记试次、共同复核的成功率、超时、无路径、无效输出、缺测 | 决策状态、漏停、误停、碰撞、输入失效时的停车 |
| 输出质量 | 证据层精确率、召回率、IoU、双向占据格距离 | 路径长度、直线比、折线转角、最小净空、轨迹时长 | 停车净空、干预幅度、制动过程中最小间距 |
| 时间与稳定性 | 边界抖动、实例位移、帧时间戳及接收间隔 | 固定输入重复试次的成功率、时延分布和失败原因 | 干预时延、切换次数、停止状态稳定性 |
| 计算与资源 | 构图和发布耗时、CPU、峰值内存 | 请求至规划器返回的墙钟时间、CPU、峰值内存、内部展开数 | 整拍执行耗时、预算超限、扫掠格数与位姿数 |

完整场景结果、模块执行时间和离线复核时间分别记录。保留任务评估要求的 `shield_infeasible_rate` 和 `reset_failure_rate`，由现行整链协议负责。

安全层的基准试次使用相同输入序列和独立标注。漏停率以参考要求停车的有效拍为分母，误停率以参考允许当前命令的有效拍为分母。输入无效与数据缺测单独计数。碰撞以回合计数，并报告实际停车净空。制动请求至零速输出用单一时钟测量，整拍 CPU 开销、单调墙钟开销和物理停车时间分开报告。

<a id="perception"></a>
### 感知报告 `performance_v1`

- `data_support` 报告分析帧数、证据层分辨率与支持来源。无相机数据时，完整工作区记为 `full_map`。由相机位置与高度近似得到的画幅并集记为 `camera_union_approximate`，含遮挡和姿态误差。跨算法比较须固定支持来源、真值栅格化、坐标和窗口。稳态窗口沿用既有前两帧处理规则。
- `spatial_accuracy` 对证据层累加格帧计数。真值行分别为占据和空闲，观测列分别为占据（≥100）、空闲（0）、未知（其余）。精确率的分母是预测占据，召回率的分母是真值占据，IoU 的分母是两者的并集。`occupied_as_free_rate` 和 `occupied_unknown_rate` 均除以真值占据格帧。`known_coverage` 为预测占据或空闲除以支持范围内所有格帧。方向距离使用同一支持范围内的占据格，单位米。无证据层时整项 `null`，分母为零时对应指标 `null`。
- `temporal_stability` 保留实例 ID 与聚类来源，可用样本随原评估单独记录。`planning_usability` 使用规划层风险图，记录漏危险、误阻塞与净空，不与证据层精度混算。`runtime` 分层记录消息头流速和接收端单调墙钟流速。只在相邻时间戳严格递增时报告 `n / Σ间隔` 和帧间隔 p95/p99。两种时钟各自计算，缺测时为 `null`。构图和发布分别从 `map_adapter` 的 DEBUG 计时取得，计时区间不含传输时延。按 `distance_field_rebuilt`、`occupied_added` 和 `occupied_removed` 拆分距离场开销，按 `risk_initialized` 标记冷启动，`changed` 只表示规划图内容变化。
- `--map-timing-log` 接收单次运行的 DEBUG 日志，输出到 `performance_v1.runtime.map_adapter_timing`。以日志文件为计时窗口，保留各状态的样本数与 `rebuild_ms`、`publish_ms` 的 p50/p95/p99/max。栅格指标仍使用 NPZ 帧窗口。旧日志缺少距离场标记时归 `legacy_unclassified`。
- 运行剖析单列回调墙钟、同一回调线程的 CPU 和同窗进程 CPU。整窗进程 CPU 除以拍数仅作归一化总量。线程或回调对账的剩余量保留未分项状态。消息头到接收回调的延迟需注明打戳位置，打戳后的构建计入该延迟。
- 报告与 [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)、[ADR-0022](0022-research-propositions-and-decision-rule.md#stability-p50) (n) 现行回归判据并行。收集可复现数据后才讨论新门限。NPZ 离线回放支持规划层和证据层，逐格实例 ID 仍由在线元数据提供。

<a id="planning"></a>
### 通用规划报告 `planning_metrics_v1`

- 试次键为 `planner × case_id × seed × repetition`，`repetition` 从 0 开始。输入在同一张表登记算法、静态地图版本、机器人约束、起终点、端点容差、墙钟预算和相同运行环境。`feasible`、`infeasible`、`unknown` 来自预先登记的案例属性，分别汇总。求解器返回无路径只计 `no_path`。
- 成功要求在预算内返回候选，端点落在容差内，且候选通过所有算法共用的复核器。复核器须使用同一份参考地图、机器人几何、连续路径插值或采样规则和适用的运动约束。记录 `validator_id` 及其版本。内置 `agc_se2_sampled_grid_v1` 适用于现有 SE(2) 栅格回放，结论受栅格和采样规则限制。
- 显式中途路径的上报状态为 `partial`。内部 `search_timeout` 或外部墙钟超限归入 `timeout`，其他中途路径归入 `partial_solution`。逐试次保留 `reported_status`、`reported_failure_reason`、`search_outcome` 与 `wall_budget_exceeded`，分类或复核产生的原因写入 `failure_reason`。缺少原始停止原因的旧记录按其上报状态解释，端点容差按试次配置执行。
- `validated_solution_rate` 以该算法、该可行性分层的**全部预登记试次**为分母。缺测、基建失败、超时和未复核候选均保留。已知不可行组报告其状态分布，出现通过复核的候选时核查基线标签和复核器。报告 `complete` 表示各预登记格次均有记录。
- 路径质量以已复核且预算内的路径为样本。累计相邻点的欧氏距离得到长度，除以起终点直线距离得到直线比。重复位置不贡献转角，折线相邻非零段夹角绝对值累计与最大值以弧度报告。转角比较采用共同重采样间距。轨迹时长与最小净空是复核器可选输出。直线距离为零以及可选值缺失时不补零。
- 内置复核器导出 `clearance_scan_limit_m`。采样在扫描范围内发现阻挡时记 `measured`，未检出记 `not_detected_within_scan`，历史记录缺该字段和数值时记 `unreported`。净空分位数只汇总有数值的样本，状态另行计数。
- `elapsed_ms` 从规划器调用开始到返回，包含算法自己的准备、搜索和提交前复核。外部共同复核的墙钟时间来自 `validation.elapsed_ms`，单列为 `validation_elapsed_ms`，按复核器身份汇总，不计入求解预算。失败候选的共同复核耗时也保留。时间和资源按 nearest-rank 汇总并保留样本数。`expanded_nodes` 保留全部报告样本以兼容旧读者。`expanded_nodes_by_status` 按最终状态汇总。同算法求解成本比较使用相同案例、预算和停止条件下的 `valid_solution`，`timeout` 组仅用于诊断预算内完成的搜索量。跨算法成本比较优先使用同机墙钟、CPU 和内存。插件复用热缓存或冷启动、构建类型和样本调度应随证据归档。

汇总命令 `python3 scripts/tools/planning_metrics_report.py <benchmark.json> --out <report.json>`。最小输入例：

```json
{
  "planners": ["hybrid_astar"], "seeds": [0], "repetitions": 1,
  "validator_id": "agc_se2_sampled_grid_v1",
  "cases": [{"id": "fixed_waypoint", "start": [0, 0], "goal": [2, 0],
             "endpoint_tolerance_m": 0.1, "budget_ms": 1000, "feasibility": "feasible"}],
  "attempts": [{"planner": "hybrid_astar", "case_id": "fixed_waypoint", "seed": 0,
                "repetition": 0, "status": "candidate", "elapsed_ms": 22.5,
                "path": [[0, 0], [2, 0]],
                "validation": {"validator_id": "agc_se2_sampled_grid_v1", "valid": true}}]
}
```

`planner_replay <grid.txt> --benchmark-json <attempt.json>` 导出 Hybrid A* 的试次字段，实验调用方补齐试次键。`planner_replay <grid.txt> --validate-path <candidate.txt>` 单独复核其他算法的 SE(2) 路径，每行读入 `x y yaw`，输出 `validation` 对象。两条入口使用相同配置和复核器。

单配置、无显式构建类型和优化标志时，GNU/Clang 的离线 `planner_replay` 使用 `-O2`。对照归档包含有效编译标志，同一构建的预算内解与截断结果分别汇总。

<a id="online-deadlines"></a>
### 在线周期截止与规划预算

- 为地图发布、消费端收到地图、只读判定输出和规划请求终点各自登记应答身份、截止起点与观察窗口。用完整消息时间戳或请求号关联同一事件，时延用同域单调时钟计算。相邻输出间隔用于描述节拍。发布时刻、应答身份或观察窗口缺失时，相关截止指标记缺测。
- 每个截止已知的应答槽归为按期、迟到完成或窗口结束仍无终点。时延等于截止时间归按期。截止未达率为迟到完成与最终缺报之和除以全部应答槽数，并报两项原始计数。预登记停发槽单独计数。实际到达后未进入规划与未观察到节点接收各自留痕。
- 规划报告同时记录节点实际生效的总预算、搜索预算以及试次文件里的评估预算。按终点类型报告路径交付和明确拒绝的 p95/p99、样本数与缺报，预算内完成还须满足路径复核。A/B 比较固定配置、后端和发送负载，并按实际采用的地图与规划入口结果核对工况覆盖。观察到的 500 ms 截止用于对照预登记的 2 Hz 周期。
- 对快于观测周期的只读输出，可额外报告每个观测窗内至少有一次输出的比例。用真实生产周期身份评估该输出自身的逐槽截止。地图发布时标注明在发布调用前或返回后打点，按相位估计的周期覆盖另列窗口首尾缺口。

## Consequences

- 可区分数据不足、误清理、输出错误和计算超时。真实延迟、资源与安全表现需要固定输入复验后报告数值。暂不合成总分，不把路径质量缺失当作零，也不复用展示程序退出码当作规划成功标志。
- 验证使用合成的障碍误清与未知、空分母、重复时戳、超时、无复核与遗漏试次。性能对照固定输入并逐值核对输出，再比较分位耗时。安全层对照保持同样的制动扫掠、状态和命令输出。

## 代码位置

- 感知指标与回放在 `scripts/lib/perception_quality.py` 的 `evaluate()` 及 CLI。
- 通用规划指标在 `scripts/lib/planning_metrics.py`。汇总入口为 `scripts/tools/planning_metrics_report.py`，Hybrid A* 输出适配在 `src/agc_ground/test/planner_replay.cpp` 的 `--benchmark-json`。
- 地面避碰现有状态、预算与扫掠规模观测在 `src/agc_ground/src/ground_safety_filter.cpp` 以及 `src/agc_ground/include/agc_ground/safety_policy.hpp`。

## 参考

- [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)、[ADR-0022](0022-research-propositions-and-decision-rule.md#stability-p50) (n)、[ADR-0045](0045-ground-safety-layer-self-owned.md#top)、[ADR-0057](0057-ground-replan-budget-and-lifetime.md#top)。
- [OMPL Benchmark](https://ompl.kavrakilab.org/benchmark.html)、[OctoMap](https://www.arminhornung.de/Research/pub/hornung13auro.pdf)。
