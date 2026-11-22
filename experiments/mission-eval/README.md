<a id="top"></a>
# mission-eval

## 问题

任务级验收怎么判、整链覆盖矩阵怎么建、哪些轴其实没有执行。

## 相关决策

[ADR-0018](../../docs/adr/0018-acceptance-and-coverage-matrix.md#top)（验收判定与整链覆盖矩阵）、[ADR-0063](../../docs/adr/0063-ground-start-self-occlusion.md#top)（自车遮挡）及[实验产物规范](../../docs/conventions/实验产物规范.md#top)。

## 运行

1702 个 episode run（含 `config/episode_id.txt`），其中 1643 个含 `metrics/summary.json`。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261016-w6-r025-0` | 五问同 run 探针 | `coverage_matrix.md` / `same_run.json` |
| `20261016-w6-r026-0` | 场景轴载体核查 | `metrics/r026.json` |
| `20261016-w6-r031-0` | 三层判定与 ABI | `metrics/r031.json` |
| `20261016-c9-resetfail-0` | 复位失败 | 失败判据 |
| [`20261122-custom-0-101700-4829`](20261122-custom-0-101700-4829/metrics/summary.json) | `yard` 三实体 GUI 起步与接触验收 | [正式入口记录](../demo/20261122-101700/result.md) |
| [`20261122-custom-0-104416-5149`](20261122-custom-0-104416-5149/metrics/summary.json) | `yard` 三实体 GUI 起步复验 | [正式入口记录](../demo/20261122-104416/result.md) |
| [`20261122-custom-0-103011-0937`](20261122-custom-0-103011-0937/metrics/summary.json) | 同构建 `yard` 起点被拒绝的样本 | [正式入口记录](../demo/20261122-103011/result.md) |
| [`20261122-sparse_survey-0-102013-4385`](20261122-sparse_survey-0-102013-4385/metrics/summary.json) | `sparse_survey` 三实体 GUI，自滤开启 | [正式入口记录](../demo/20261122-102013/result.md) |
| [`20261122-sparse_survey-0-102515-4070`](20261122-sparse_survey-0-102515-4070/metrics/summary.json) | `sparse_survey` 三实体 GUI，自滤关闭 | [正式入口记录](../demo/20261122-102515/result.md) |

场景、种子与参数范围见各 run 的 `config/`（含 `scene_manifest.json`、`workspace_fingerprint.json`）。

## 入口

- 批量跑：`python3 scripts/episode_runner.py`（按 `config/episode_id.txt` 与场景 manifest 复跑）。
- 覆盖矩阵：`<run>/coverage_matrix.md`；静态核验 `check_coverage_matrix.py`。

## 结论

- 覆盖矩阵按 `backend / mode × 各轴` 逐格标 `covered / uncovered / not_applicable` + 证据出处；**未执行轴一律标 uncovered**，不以命名推定已覆盖。
- 「名义 12 场景」可能只是少量配置变种：`dynamic` 无障碍驱动、`s06/s07` 无 drop/fov 参数等问题已如实登记。
- r025 在同一 run 回答全部 5 问；r031 验证三层判定、缺 summary、空集合、报告三层全过与 9 消息 ABI。
- 判据与边界见 [ADR-0018](../../docs/adr/0018-acceptance-and-coverage-matrix.md#top)。

### 地面起步与自滤对照

默认 `yard` 三实体 GUI 中，地面车行驶 29.038 m，原始碰撞 0 次，复位无失败，终态为 `TRACKING_SUCCESS / tracking_milestone`。起步验收依据是实际位移和零碰撞。

同构建、同配置的补验行驶 27.746 m，进入 `GROUND_APPROACH` 后 2.82 s 起步，记录到零碰撞与零接触消息，终态为 `TRACKING_SUCCESS`。对运行窗口中的 348 拍按位姿复算，odom 为 27.692 m，GT 为 27.691 m。该窗口自车观测龄中位数为 0.396 s，72.1% 的采样不超过 0.5 s。原始探针包含仿真时钟停止后的重复采样，整段统计会偏重末帧。GUI 截图用于确认显示状态，位移由 GT 和 odom 取证。 [运行窗口原始采样](../demo/20261122-104416/evidence/probe_run_window.jsonl)

同一构建另有一轮 30 次 `start_not_free`、零位移并超时，日志中的起点格落在 `lethal` 或 `inscribed` 带。成功起步仍有运行间差异。补验的接触桥已在线，本构建下的 `yard` 取证样本尚无已知接触的正例验证。 [整轮拒绝日志](../demo/20261122-103011/launch.log) [补验指标](20261122-custom-0-104416-5149/metrics/summary.json)

`sparse_survey` 两臂使用同一 Release、三实体 GUI、seed 0 和同组参数。核对运行配置差异后确认仅切换 `self_filter_enabled`。

| 指标 | 开启 | 关闭 |
|---|---:|---:|
| 行驶距离（m） | 13.525 | 3.636 |
| 原始碰撞 | 0 | 1 |
| `start_collision` | 24 | 6 |
| `start_not_free` | 17 | 47 |
| 规划失败合计 | 55 | 57 |
| `shield_infeasible_rate` | 0.0012918 | 0.825351 |
| 终态 | `MISSION_FAILED / TIMEOUT` | `MISSION_FAILED / TIMEOUT` |

关闭臂在仿真 88.22 s 接触 `crate_104`。两臂仍出现起点拒绝。该对照仅覆盖 seed 0，保留开启作为当前配置。源文件及安装 symlink 的配置 SHA256 都已恢复为 `9e6f429d190d2e1ac1bc310473c5b83072702ba49bcd76ea8b96ce7ad1d0211d`。各臂均有 Gazebo GUI 记录。起步验收与补验、整轮拒绝以及自滤开关对照均有只读归档，归档的 SHA256 和跨路径取回复核均通过。

## 保留理由

满足 五条收录标准：被 accepted ADR-0018 引用；有覆盖矩阵与结构化 metrics；结论可复核；run 数量大但按问题归档。
