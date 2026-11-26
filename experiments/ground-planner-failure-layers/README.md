<a id="top"></a>
# ground-planner-failure-layers

## 问题

生产地面规划引擎（Hybrid A* on SE(2)，[ADR-0048](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top)）在**当前离线基线**下是什么结果？失败到底落在输入/语义拒绝、搜索、后处理（重采样·平滑·优化）、最终复核、节点输入还是提交？哪些样例的可通行性可以用独立几何证据定性？

本实验冻结适配研究的基线与失败归因，为后续的等预算搜索对照提供固定输入与负例。见 [等预算验收收口](../ground-dual-channel-search/README.md#adaptation-completion)。

## 相关决策

[ADR-0048](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top)（引擎本体·复核顺序·失败语义）、[ADR-0057](../../docs/adr/0057-ground-replan-budget-and-lifetime.md#top)（端到端预算·提交门·锚点拼接）、[ADR-0035](../../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top)（栅格语义 0/1–98/99/100/未知）、[ADR-0037](../../docs/adr/0037-dense-map-random-layout-and-plain-ground.md#top)（`dense_map` 压力图定位）、[ADR-0060](../../docs/adr/0060-static-navigation-performance-metrics.md#top)（指标口径）、[ADR-0063](../../docs/adr/0063-ground-start-self-occlusion.md#top)（起步自车遮挡与证据等待）、[ADR-0059](../../docs/adr/0059-codex-dsh-handoff.md#top)（交接）。

## 场景与参数范围

- 15 个样例 × 搜索时限 {3.0 s, 30.0 s} × 3 次重复 = 90 个试次。**逐值确定**：同一 (样例, 时限) 的三次重复在状态、outcome、失败原因、扩展数、路径上完全相同。
- 样例：空旷直达、单通道、双通道、窄通道（可通过/不可通过）、起步航向不利需原地旋转、2 m 短路径、未知目标、阻挡目标、封闭盒、整墙封闭、`yard`、`sparse_map`、`dense_map`（产品起终点对）、`dense_map_local`（同一图内 5 m 短程对，用来把「连不连通」与「搜索代价」分开）。
- 生产参数：二进制用 `PlannerParams` 的 C++ 默认值，与 `src/agc_ground/config/ground.yaml` 段 54 个字段**逐值相同**（见 `metrics/param_diff.md`）。回放只能注入 `--budget`（搜索时限）等 6 个开关，`max_expanded_nodes` 固定 60000 不可注入。
- 实验运行离线回放和合成输入的规划节点用例，安全层关闭。结果覆盖路径构造和本页列出的节点判据。
- **栅格逐字复用**：最近一轮 run 用 `--grids-from <上一轮>/config/grids` 直接抄写栅格字节，不重新生成；哈希写在 `config/matrix_prereg.json` 的 `cases.*.grid_sha256` 里，跑测后校验不变。

## 入口

```
RUN=experiments/ground-planner-failure-layers/<run_id>
OLD=experiments/ground-planner-failure-layers/20261125-ground-planner-failure-layers-195654-19bd
python3 $RUN/config/planning_bench.py --out $RUN --grids-from $OLD/config/grids --reps 3 --budgets 3.0,30.0
python3 $RUN/config/geometry_evidence.py $RUN          # 独立几何证据（圆盘瓶颈半径，不含规划器代码）
python3 $RUN/config/geometry_lower_bound.py $RUN/config/grids/dense_map.txt > $RUN/metrics/geometry_lower_bound.json
python3 $RUN/config/param_diff.py $RUN                 # 生产 YAML vs replay 实际参数
python3 $RUN/config/ablation.py $RUN --reps 3          # --no-corridor / --no-optimization 消融
python3 $RUN/config/report_tables.py $RUN $OLD         # 逐场景表 + 与上一轮对拍
g++ -O2 -std=c++17 -I src/agc_ground/include -o $RUN/config/validate_probe $RUN/config/validate_probe.cpp
$RUN/config/validate_probe $RUN/config/grids/double_channel.txt $RUN/config/witnesses/double_channel_gate_a.txt
```

单次回放（最小复验）：

```
install/agc_ground/lib/agc_ground/planner_replay $RUN/config/grids/double_channel.txt \
  --budget 0.2 --benchmark-json /tmp/a.json          # 期望 status=timeout / path=[]
install/agc_ground/lib/agc_ground/planner_replay $RUN/config/grids/double_channel.txt \
  --validate-path $RUN/config/witnesses/double_channel_gate_b.txt   # 期望 valid=true
```

规划节点用例由 pytest 将 ROS 日志写入各用例的临时目录。

```
python3 -m pytest \
  src/agc_ground/test/test_start_snapshot_wait.py -v
```

## run 表

| run_id | 矩阵 | 结论指向 |
|---|---|---|
| `20261125-ground-planner-failure-layers-195503-749f` | 15 样例 × {3 s} × 1 次（首轮试跑，无消融、无见证） | `metrics/trials_summary.json`（仅留档） |
| `20261125-ground-planner-failure-layers-195654-19bd` | 15 样例 × {3 s, 30 s} × 3 次；4 条直线见证 + 逐图圆盘瓶颈半径二分 | `metrics/case_table.md`、`metrics/trials_summary.json`、`metrics/geometry_evidence.json`、`metrics/param_diff.md` |
| `20261125-ground-planner-failure-layers-201458-c9d2` | 同上矩阵（栅格逐字复用）+ 双通道两条 SE(2) 见证 + 距离下界 + 3 次重复消融 + 超时路径探针 + 节点用例 | `metrics/comparison.md`、`metrics/witnesses.json`、`metrics/geometry_lower_bound.json`、`metrics/ablation.jsonl`、`metrics/timeout_probe.json`、`metrics/node_tests.json` |

## 结论

### 全矩阵统计（90 试次，逐档相同）

| 档 | 完整候选 | 部分路径（`best_approach`） | 无路径 | `search_timeout` |
|---|---|---|---|---|
| 3 s | 24/45（8 样例 × 3） | 15/45（5 样例 × 3） | 6/45（2 样例 × 3） | **0/45** |
| 30 s | 24/45 | 15/45 | 6/45 | **0/45** |

- 引擎吞吐稳定在 **23.0–23.8 k 扩展开/秒（≈43 µs/扩展）**，`max_expanded_nodes=60000` 在 **≈2.5 s** 就耗尽，早于 3 s 时限。放宽到 30 s 时 15/15 逐值不变——**当前配置下时限不是约束，扩展上限才是**。
- `dense_map` 固定长程起终点对几何不可达。足迹内接圆半径 0.63905 m，大于 0.5 m 栅格边长，因此可剔除阻挡格 99∪100 及其四邻接格。剩余格允许任意角接触，所得连通图覆盖连续中心路径。按可达方格边界和实际目标坐标计算的最近距离为 **10.63 m**，超过 `goal_position_tolerance_m=0.4 m`。归档脚本记录的 **11.01 m** 是格中心距离。引擎耗尽 60000 次扩展，返回 6.07 m 的合格部分路径。同图 5 m 短程对得到合格完整路径。
- 三个封闭反例（`blocked_goal`、`closed_box`、`closed_wall`）在任意半径下都不连通（r_max=0）；其中两个返回**复核通过的部分路径**（`best_approach`），一个在输入层被拒（`goal_not_free`，0 扩展）。可见「拒绝」在这套引擎里默认落成「部分路径」，只有目标格本身不可通行才是硬拒绝。
- 复核层真实拦截存在：`narrow_channel_blocked`（门 2.0 m，通行带 1.0 m）搜索经 `direct_link` 兜底产出路径，最终复核以 `footprint collision` 拒绝（同一路径的平滑/降窗/原始折线三种回退全被拒）。

### 双通道拓扑进入证据（`double_channel`，原双通道栅格）

- 两条完整 SE(2) 见证都通过 `planner_replay --validate-path`。门 A（世界 y=4.25）211 点，门 B（世界 y=25.75）207 点。两条路径均由切线连续的直线和半径 5.5 m 的圆弧拼接，采样间距 0.25 m，最大离散曲率 **0.1819 /m**，最小净空 **0.75 m**。
- 独立核对（`config/witness_check.py`，只读栅格与路径文本）：首末点与栅格起终点**逐字重合**（偏差 0.0 m），穿越墙列 x=25 m 时分别落在 y=4.25 / y=25.75，各自只穿**一道**门；整条路径的中心格无一个非自由格。
- 因此「两条绕行侧不同的可通行通道」是**已证事实**，不再只是几何推测；引擎在该样例上返回 `best_approach` 属**搜索能力**问题（60000 扩展耗尽），不是几何不可通。
- 见证按生产 `resample_spacing_m=0.25` 复核。相同几何以 0.1 m 采样时，离散角加速度升至 2.0039 rad/s²，超过 2.0 rad/s² 限值并触发 `dynamics_infeasible`。本结论以已经通过复核的生产采样见证为准。

### 后处理（重采样·平滑·优化）贡献

- 13 个产生路径的样例中有 3 个采用优化输出。优化后 `open_direct` 缩短 0.039 m，`rotate_start` 缩短 0.096 m、少 12 点，`yard` 缩短 0.074 m。关闭优化的试次见 `metrics/ablation.jsonl`。
- 优化真正跑满 200 次迭代的只有 `open_direct`、`rotate_start`、`yard` 三个样例（1.6–1.9 ms）；其余「优化起跑但被放弃」，其中 6 个在第 0 次迭代就以 `no_improvement` 退出、3 个 `input_too_short`、1 个 `collision_guard`。
- 因此后处理**不是零贡献**，但贡献集中在三个无障碍/低障碍样例、量级为**厘米级长度与十余个点**；对通道类样例无贡献。这是「优化在当前代价与预算下几乎不改变几何」，不是「优化没有被调用」。
- 关闭走廊判据同时影响搜索与复核。该消融改变了 `closed_box` 的结果类别、`dense_map` 和 `double_channel` 的部分路径，多个较长试次的墙钟耗时显著缩短。该数据记录整条回放链的变化。

### 失败分层（离线可见 / 不可见）

- **离线可见且已覆盖**：输入/参数校验（`param_invalid`/`no_map`/`frame_mismatch`）、目标语义（`goal_not_free`、未知目标前沿）、搜索（`search_exhausted`、`search_timeout`）、后处理回退、最终复核（footprint / 走廊 / 曲率 / 时间参数化）。
- **离线不可见（回放不含节点）**：提交门（新鲜度、航向容差、预算余量）、锚点拼接的提交期截断、消费侧过期、地图铺开压缩、安全层。这些**不是「零失败」，而是没有测到**——本 campaign 的任何数字都不得用来主张这些层的行为。

### 节点层（真实规划节点）

- `test_start_snapshot_wait.py` 7/7 通过：起步证据等待 4 个场景 + 搜索超时 3 个场景（`first` / `replan` / `anchor`），超时场景重复 3 次全通过（9/9 参数化通过）。
- 超时场景断言的正是本轮修复的语义：搜索墙钟耗尽时 `failure=search_timeout`、`detail` 逐字为 `search wall-clock budget exhausted`、`expanded_nodes > 2`（确实扩展过）、`path_revision` 不变、**已发布路径的 `header.stamp` 逐点不变**（不刷新旧路径戳），`anchor` 场景还要求 `anchor_reject=suffix_search_timeout`。
- 修复前后对照（对照二进制 = HEAD 版 `kinodynamic_search.hpp` + 当前工作树其余源）：`double_channel --budget 0.2` 旧行为是 `partial` + `search_timeout` + **149 点部分路径**（三次重复一致），新行为是 `timeout` + `search_timeout` + **0 点**；3 s 档两者都是 `partial` + `search_exhausted` + 162 点，说明修复只改变「超时之后做什么」，不改变正常结束的搜索。
- 其余节点条件（地图铺开压缩、目标位移触发、车偏离触发、路径寿命、提交门、锚点截断）**仍无任何自动化测试引用对应参数**——只报告证据状态：未覆盖。

### 参数层

- `hybrid_astar_se2_planner` 的 54 个 `PlannerParams` 字段在生产 YAML 与 C++ 默认值上**逐值相同**（3 个「差异」是列表格式化假阳性，见 `metrics/param_diff.md`）；差异是**结构性**的——节点还有 46 个引擎不认识的键（预算切分、起步证据等待、重规划判据、锚点、提交门、路径寿命、地图铺开压缩、目标投影/到位容差），回放无法注入其中任何一个。

## 保留理由

服务地面规划基线与失败归因的冻结对照（实验产物规范第 6 节「问题可复用」「有引用」「可复现」「有结论」「有完整 run」全部满足）：保留固定输入（栅格字节哈希、起终点、预算、种子口径）、原始逐次结果、独立几何证据、可复验脚本与两条 SE(2) 见证，供后续拓扑多候选/引导优化对照臂复用与复核（[ADR-0059](../../docs/adr/0059-codex-dsh-handoff.md#top)）。
