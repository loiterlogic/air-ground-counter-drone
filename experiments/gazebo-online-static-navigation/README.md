<a id="top"></a>
# gazebo-online-static-navigation

## 问题

在 Gazebo 加载 `sparse_survey → sparse_map` 的**静态**场景、跑**隔离的在线 ROS 2 静态导航链**时，
同配置同负载的两臂（归档缓冲复用 A/B 建图 + 归档制动扫掠合并 A/B 避碰）在固定路点、
固定仿真位姿与观测输入下的端到端 p95/p99、预算内完成率、掉拍、CPU/RSS/PSS 是多少？
**单列**的 500 ms 周期超期率是多少？据此可给出什么验收阈值候选？

与 `static-chain-latency` 的关键区别：那一轮的被测段是**离线消费端**（进程内调 `plan()`）。
本轮规划与避碰都是**真实在线节点**，输入经 Gazebo → `gt_bypass` → `ground_odom_adapter`
与探针足迹 → `map_adapter` → `/agc/map` 进入，请求经产品 `replan_request` 入口触发。
**严禁把离线 `plan()` 冒充在线节点**；`AGC_GROUND_STATIC_REPLAY_GEOMETRY` 是
`planner_replay` 私有选项，在线两臂规划节点用**同一构建**（不使用该宏）。

## 相关决策

- [静态导航性能指标口径（ADR-0060）](../../docs/adr/0060-static-navigation-performance-metrics.md#top)
- [`sparse_survey` 与 `sparse_map`（ADR-0049）](../../docs/adr/0049-sparse-map-and-dense-map-negative-control.md#scenarios)
- [规划器与路径复核（ADR-0048）](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top)
- [安全层输入契约与判定（ADR-0045）](../../docs/adr/0045-ground-safety-layer-self-owned.md#top)
- [GUI / headless 等价（ADR-0021）](../../docs/adr/0021-gui-headless-equivalence.md#top)、
  [验收与覆盖矩阵（ADR-0018）](../../docs/adr/0018-acceptance-and-coverage-matrix.md#top)

## 台架（只读、无执行输出）

一个 Gazebo 世界 + 六个进程，全部 `ROS_DOMAIN_ID=97`、独立 `GZ_PARTITION`：

| 进程 | 角色 |
|---|---|
| `gz sim`（派生 `sparse_map` 世界，150 障碍） | 静态几何；**参与方式**见下 |
| `ros_gz_bridge` | `/clock` → ROS 仿真时间 |
| `gt_bypass` | gz `/world/agc_world/dynamic_pose/info` → `/agc/gt/agc_car`（固定位姿） |
| `ground_odom_adapter` | 真值 → `/agc/ground/odom` + `odom_valid` |
| `map_adapter_<arm>[_trace]` | 被测建图库（归档二进制，2 Hz 定时器发布 `/agc/map`） |
| `planner_shared` | **两臂同一构建**的在线规划节点（订阅 `/agc/map` + 定时器 5 Hz + `replan_request`） |
| `safety_<arm>` | 被测安全层（20 Hz 定时器；只读，输出落 `/agc/ground/cmd_vel` 观察） |
| probe | 按预登记 2 Hz 计划发足迹/位姿/目标/任务态/零速命令；写登记表与到达时刻 |

**只读边界**：`ground_drive_relay` 不起 ⇒ `/agc/ground/cmd_vel` 不被转发到 gz；
无目标机运动、无追踪、无任务链、无执行。车体位姿由探针经 `set_pose` 服务写入**预登记固定值**。

## 入口

### 本目录的第二个 run：在线门槛补测（发布侧可测）

```bash
run=experiments/gazebo-online-static-navigation/20261121-sparse-survey-online-matched-threshold-203534-546f0e96
python3 "$run/config/recheck_matched.py" --run "$run" \
  --runs base-1 head-1 base-2 head-2 base-3 head-3 \
  --json-out "$run/metrics/matched_layers.json"
python3 "$run/config/analyze_threshold.py" --run "$run" \
  --json-out "$run/metrics/threshold_candidates.json"
```

该 run 与下面这轮的二进制**逐字节相同**，只把归档 `map_adapter_*_trace` 内建的
`AGC_MAP_TRACE` 锚点接上，因此首次取得**地图发布侧**时刻。详见
[README](./20261121-sparse-survey-online-matched-threshold-203534-546f0e96/README.md#top)。

### 归档轮（发布侧缺测的那一轮）

```bash
run=experiments/gazebo-online-static-navigation/20261121-sparse-survey-gazebo-online-170936-ad7e
output=$(mktemp -d /tmp/agc-online-ab.XXXXXX)
python3 "$run/config/analyze_online.py" --plan "$run/inputs/plan.json" \
  --cases "$run/inputs/cases.json" --log "$run/log" \
  --runs base-1 head-1 base-2 head-2 base-3 head-3 \
  --recheck "$run/metrics/recheck_all.json" \
  --json-out "$output/online_ab.json" --summary-out "$output/summary.json"
```

## 结论

- 计划发送到路径发布或明确拒绝的在线延迟，三次中位数 p50 为 **336.4 → 286.3 ms**，p95 为 **3441.7 → 3439.1 ms**，p99 为 **3453.7 → 3451.0 ms**。分位样本限有终点的请求。多数运行由 `t4_static_1s` 的约 3 s 搜索决定长尾，该用例实际使用在线节点配置的预算。
- 按 `registry-*.jsonl` 的 `t_plan` 和 `trace-*.csv` 的请求身份重新计算 500 ms 交付。每次有 136 个应答槽。原分析器只把最终缺报计入 `missed_500`，复核结果将最终缺报和已完成迟到一并计入。[逐槽原件样例](20261121-sparse-survey-gazebo-online-170936-ad7e/log/trace-base-1.csv)

  | 运行 | 按期 | 迟到完成 | 最终缺报 | 500 ms 未达 |
  |---|---:|---:|---:|---:|
  | base-1 | 42 | 31 | 63 | 94/136 |
  | head-1 | 42 | 32 | 62 | 94/136 |
  | base-2 | 47 | 31 | 58 | 89/136 |
  | head-2 | 69 | 31 | 36 | 67/136 |
  | base-3 | 42 | 31 | 63 | 94/136 |
  | head-3 | 42 | 32 | 62 | 94/136 |

- 每次预登记 48 个可行槽，扣除 3 个停发槽后有 45 个应答槽。按档案的预算内独立复核口径，基线三次为 **12/45、14/45、12/45**，改后三次为 **12/45、20/45、12/45**。82 条已发布路径均通过复核，仅看路径交付，合并三次的 p95/p99 为 **600.7/706.3 → 614.2/645.0 ms**，样本数为 38 → 44。约 3.44 s 的长尾来自明确拒绝。
- 在线规划统一使用 **3.6 s 总预算、3.0 s 搜索预算**，试次标签的 1/3/12 s 用于结果评估。`c3_budget12` 的 90 个应答槽中，47 个因实际使用的地图起点未知被拒，含每次首个槽的出生位瞬态共 6 个，其余 43 个无终点。`t4_static_1s` 的约 3 s 搜索样本数基线为 **5/4/5**，改后为 **5/0/5**。`head-2` 的该用例均在入口被拒，尾延迟可比性受工况差异限制。[预算与逐槽更正](20261121-sparse-survey-gazebo-online-170936-ad7e/metrics/deadline_corrections.md)
- 各次有 36–41 个请求记录了节点接收但无规划尝试，另有 0–22 个没有节点接收记录。`head-2` 仍有 36 个已接收未尝试，较短尾延迟与其他运行覆盖不同。定量地图掉拍需按周期和地图身份对账。
- 实时倍率为 0.9926–0.9929。GUI 与 headless 的 78 个共同槽地图库身份和结果分类相符，另有 2 个槽只在 GUI 出现。GUI 的 Gazebo 资源数据缺测。被测链各进程峰值 RSS 约 68–70、38–39、36 MB。[原始汇总](20261121-sparse-survey-gazebo-online-170936-ad7e/metrics/summary.json)

六次运行按规划应答槽计算的 500 ms 未达率为 **49.3%–69.1%**。独立探针收到地图的相邻间隔中位数约 500 ms，规划节点的地图回调另有缺口。只读判定输出的最大相邻间隔为 74.2 ms。周期地图发布与只读判定的逐槽截止率待按计划身份和时刻核对。[周期分层复算](20261121-sparse-survey-gazebo-online-170936-ad7e/metrics/deadline_layers.json)

## 在线门槛补测

- 十二次运行的 1716 个应答窗中，地图发布记录覆盖 **1703 窗**，探针地图到达覆盖 **1716 窗**，规划回调覆盖 **960 窗**，只读判定输出覆盖 **1716 窗**。已采用地图的整数时间戳均能追溯到规划回调与发布记录。最差运行的发布窗口覆盖 126/128，相位覆盖 129/132，长于 550 ms 的相邻发布间隔为 0。发布侧 1.3% 未达率的候选值待核对窗口边界后确定。
- 只读判定的台架候选线为每个 500 ms 应答窗至少有一次输出，可结合内部耗时 p99 不高于 0.20 ms、最大值不高于 25 ms 作回归参照。这些观察来自插桩的静态负载。
- `t4_static_1s` 入口拒绝与所用地图的起点未知对应。地图有固定位置出现周期性未知，建图内部成因仍待定位。新压力用例 `p5_matched` 两臂各 36 个请求从自由起点进入搜索，均以 `validation_failed` 结束。两臂各自合并样本的求解 p50/p95 为 **2531.4/2575.7 → 2562.9/2648.5 ms**。
- 主矩阵可行组预算内通过 **56/159 → 54/159**，发布路径的 p95/p99 为 **622.5/726.2 → 608.1/618.5 ms**。补测矩阵通过 **34/135 → 34/135**，发布路径 p95/p99 为 **356.7/356.7 → 348.9/350.4 ms**。178 条已发布路径全部通过独立复核。应答未达率的配对变化在主矩阵方向不一致。

[原始记录复核](./20261121-sparse-survey-online-matched-threshold-203534-546f0e96/metrics/verification.md) · [实验报告](./20261121-sparse-survey-online-matched-threshold-203534-546f0e96/README.md#top)

## 保留理由

回答"在线链（不是离线消费端）在同配置同负载下的端到端与周期超期"，为 ADR-0060 的
规划/安全性能门限提供在线实测基线；在线拓扑、固定位姿、请求身份关联与 GUI/headless
核验方法可复用。原始数据及分析器由运行归档保留。
