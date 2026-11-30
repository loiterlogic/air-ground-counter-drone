<a id="top"></a>
# experiments/ — 研究 campaign 索引

> 命名与收录标准见 [实验产物规范](../docs/conventions/实验产物规范.md#naming)；run 落盘、证据与 `_archive/` 见 [实验产物规范](../docs/conventions/实验产物规范.md#top)。
> 本目录只保留满足收录标准的 campaign；`_archive/` 是本地不可变证据归档，**不入 git**。

## 收录标准（摘要）

五条全满足才保留：**问题可复用**（服务决策/基线/回归/论文主张/能力边界）、**有引用**（accepted ADR/规范/README/基线）、**可复现**（入口 + `config/` 快照 + 证据 manifest）、**有结论**（带数字，写在 ADR 或 campaign README）、**有完整 run**（至少一个 run 有结构化指标）。

缺任一条：把需要的数字移入 ADR/README 后删除 campaign。`_archive/` 里的 tar 不构成保留理由。完整判据与命名规则见 [实验产物规范](../docs/conventions/实验产物规范.md#naming)。

## campaign 索引

| campaign | 问题 | 状态 | ADR | 入口 |
|---|---|---|---|---|
| [air-tracking-metrics](air-tracking-metrics/README.md#top) | 空中跟踪误差怎么度量、判据怎么定 | closed | [ADR-0009](../docs/adr/0009-perception-truth-derived-and-vision-path.md#top) | [README](air-tracking-metrics/README.md#top) |
| [architecture-baseline](architecture-baseline/README.md#top) | 提供可重建、可对照的 AGC 源码与运行拓扑基线 | closed | [ADR-0029](../docs/adr/0029-continuous-validation-layers.md#three-layers) | [复验入口](architecture-baseline/README.md#top) |
| [bridge-fault-domains](bridge-fault-domains/README.md#top) | 感知进程退出后，控制时钟、里程计与安全归零是否可独立观察 | closed | [ADR-0020](../docs/adr/0020-package-boundaries-and-runtime-topology.md#multi-worker) | [README](bridge-fault-domains/README.md#top) |
| [camera-ownership](camera-ownership/README.md#top) | 相机话题归属与「话题存在 ≠ 有帧」 | closed | [ADR-0035](../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top) | [README](camera-ownership/README.md#top) |
| [cooperative-air-tracking](cooperative-air-tracking/README.md#top) | P1 地面抵近侧提示：两臂可比性、提示实效、限幅诊断与 σ 预实验 | active | [ADR-0022](../docs/adr/0022-research-propositions-and-decision-rule.md#air-tracking-dv) | [README](cooperative-air-tracking/README.md#top) |
| [double-channel-gui-tracking](double-channel-gui-tracking/README.md#top) | GUI 整链在双通道夹具上卡在哪一层（场景派生 / 规划 / 跟踪） | active | [ADR-0048](../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top) | [README](double-channel-gui-tracking/README.md#top) |
| [ground-dual-channel-search](ground-dual-channel-search/README.md#top) | 双通道引导在等预算下的搜索收益、路径质量与生产准入 | closed | [ADR-0048](../docs/adr/0048-ground-hybrid-astar-se2-planner.md#multichannel-admission) | [验收收口](ground-dual-channel-search/README.md#adaptation-completion) |
| [ground-path-guidance](ground-path-guidance/README.md#top) | 单候选构造失败能否由二阶差分平滑救回，固定路径引导是否带来增量 | active | [ADR-0048](../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top) | [README](ground-path-guidance/README.md#top) |
| [ground-planner-failure-layers](ground-planner-failure-layers/README.md#top) | 生产地面规划引擎的离线基线，以及失败落在输入/搜索/后处理/复核哪一层 | active | [ADR-0048](../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top) | [README](ground-planner-failure-layers/README.md#top) |
| [ground-planning-baseline](ground-planning-baseline/README.md#top) | 固定路点规划的基线与失败归因 | active | [ADR-0060](../docs/adr/0060-static-navigation-performance-metrics.md#planning) |
| [dual-source-ground-acceptance](dual-source-ground-acceptance/README.md#top) | 双源地面感知正式验收：阶段四长断流/大前倾降级、场景矩阵与噪声标定 | active | [ADR-0064](../docs/adr/0064-dual-source-ground-obstacle-perception.md#top) | [README](dual-source-ground-acceptance/README.md#top) |
| [dual-source-degrade-preflight](dual-source-degrade-preflight/README.md#top) | 双源地面障碍感知在 GUI yard 上能否先 FULL 起步、再仅切相机由激光承接并恢复 | active | [ADR-0064](../docs/adr/0064-dual-source-ground-obstacle-perception.md#top) | [README](dual-source-degrade-preflight/README.md#top) |
| [ground-nav-safety](ground-nav-safety/README.md#top) | 地面导航安全层分级与失联/超龄处置 | closed | [ADR-0010](../docs/adr/0010-safety-thresholds-and-failsafe.md#top) | [README](ground-nav-safety/README.md#top) |
| [gazebo-online-static-navigation](gazebo-online-static-navigation/README.md#top) | 在 Gazebo 静态场景里跑**在线** ROS 2 静态导航链的端到端/周期超期/资源基线 | active | [ADR-0060](../docs/adr/0060-static-navigation-performance-metrics.md#planning) | [README](gazebo-online-static-navigation/README.md#top) |
| [gui-camera-pose-calibration](gui-camera-pose-calibration/README.md#top) | GUI 视图相机位姿回读判据、视场标定与静态场景像素变化归因 | active | [ADR-0029](../docs/adr/0029-continuous-validation-layers.md#gui) | [README](gui-camera-pose-calibration/README.md#top) |
| [gui-headless-determinism](gui-headless-determinism/README.md#top) | 固定 seed 下 GUI/headless 是否确定 | closed | [ADR-0021](../docs/adr/0021-gui-headless-equivalence.md#top) | [README](gui-headless-determinism/README.md#top) |
| [gui-headless-parity](gui-headless-parity/README.md#top) | GUI/headless 等价与 GPU-GUI 影响 | closed | [ADR-0021](../docs/adr/0021-gui-headless-equivalence.md#top) | [README](gui-headless-parity/README.md#top) |
| [mission-eval](mission-eval/README.md#top) | 任务级验收、覆盖矩阵与场景核查 | closed | [ADR-0018](../docs/adr/0018-acceptance-and-coverage-matrix.md#top) | [README](mission-eval/README.md#top) |
| [nadir-camera](nadir-camera/README.md#top) | 下视相机臂 A/B 的出图能力 | closed | [ADR-0035](../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top) | [README](nadir-camera/README.md#top) |
| [rl-training](rl-training/README.md#top) | RL 训练与协同/非协同臂对照 | closed | [ADR-0022](../docs/adr/0022-research-propositions-and-decision-rule.md#top) | [README](rl-training/README.md#top) |
| [perception-map-eval](perception-map-eval/README.md#top) | 离线感知评估的指标口径与成本 | active | [ADR-0060](../docs/adr/0060-static-navigation-performance-metrics.md#top) |
| [perception-grid-footprint](perception-grid-footprint/README.md#top) | 在线栅格的自车排除坐标与构图时延 | active | [ADR-0058](../docs/adr/0058-perception-map-self-filter.md#top) |
| [sparse-map-start-cell-root-cause](sparse-map-start-cell-root-cause/README.md#top) | 稀疏障碍图起步失败的逐格与时效归因 | active | [ADR-0063](../docs/adr/0063-ground-start-self-occlusion.md#top) | [README](sparse-map-start-cell-root-cause/README.md#top) |
| [static-chain-latency](static-chain-latency/README.md#top) | 感知→地图快照→固定路点求解→只读避障判定的整链尾延迟与掉拍 | active | [ADR-0060](../docs/adr/0060-static-navigation-performance-metrics.md#top) |
| [target-speed-regime](target-speed-regime/README.md#top) | 目标运动速度区间与驻留包络 | closed | [ADR-0031](../docs/adr/0031-target-motion-and-speed-regime.md#top) | [README](target-speed-regime/README.md#top) |
| [demo](demo/) | 演示产物池（非研究 campaign） | active | — | [`run_demo.sh`](../run_demo.sh#top) |
| [`_archive/`](_archive/) | 本地不可变证据归档（tar + sha256，不入 git） | local | [实验产物规范](../docs/conventions/实验产物规范.md#top) | — |

## 命名

- 格式：`^[a-z][a-z0-9]*(-[a-z0-9]+)*$`，长度 2–32，全小写 ASCII 与连字符。
- 名字回答**研究问题**，不是阶段：禁止 `n1`/`n3`/`w6`/`p1`/`s07`/`m0`/`f1`/`g2`/`h0`/`round-` 等阶段/轮次前缀。
- 禁止泛词 `campaign`/`test`/`tmp`/`new`/`final`/`misc`，禁止 `-v2`/`-b` 版本后缀。
- 一个 campaign 只回答一个问题；换问题就新开目录。同题重跑用不同 run；确需并存才加 `-YYYYMMDD`。

## run 布局

```
experiments/<campaign>/
├── README.md            # 问题、入口、run 表、带数字结论、保留理由
├── <run_id>/            # 一次运行一个目录，格式见 实验产物规范
│   ├── config/          # 参数快照、git/工具链指纹（本机保留，不入 git）
│   ├── metrics/         # 结构化指标（本机保留，不入 git）
│   ├── log/ bag/ figures/  # 按 实验产物规范 与 .gitignore 处理
└── preregistration/     # 预登记（若该 campaign 有）
```

## 批次执行与恢复

用 [批量入口](../scripts/tools/batch_campaign.py) 声明 `campaign`、`scenes`、`arms`、`seeds` 和可选 `defaults`；建议用 JSON。`python3 scripts/tools/batch_campaign.py GRID.json --run-id RUN_ID` 初始化并由单 worker 执行；中断后用 `--campaign NAME --resume RUN_ID`，不重新提交已结束回合。独立隔离消费者用 `--init-only` 一次初始化，再在各 worker 中用 `--worker-only --campaign NAME --resume RUN_ID --worker-id ID` 消费；宿主并行授权仍受 [隔离准入](../docs/adr/0020-package-boundaries-and-runtime-topology.md#multi-worker) 约束。

`queue/` 记录任务所有权及结果，`metrics/report.{json,md}` 分列任务超时、基础设施故障和缺失，不将续跑当作普通重试。每条任务冷启动、使用独立 `run_id`；无法证明原执行者已退出时不抢占。`--archive` 在批次完成后归档。批次吞吐回归可用 [性能入口](../scripts/tools/perf_baseline.py) 的 `--batch-run`。

## 新增/迁移 campaign

1. 先确认问题能过五条收录标准；过不了就不要建目录。
2. 按命名规则建 `experiments/<name>/`，run 落盘按 实验产物规范。
3. 写 `README.md`（问题/假设、场景与参数范围、入口、run 表、带数字结论、ADR 链接、保留理由）。
4. 更新本文件的索引表；跑 `python3 scripts/checks/check_experiments_layout.py` 核对命名、README、空目录与索引。
