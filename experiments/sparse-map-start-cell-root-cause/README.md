<a id="top"></a>
# sparse-map-start-cell-root-cause

## 问题

`sparse_map` 上地面车从固定起点 `(-34, -6)` 起步时，地面规划连续以 `start_not_free` 和 `start_collision` 拒绝。这次独占复跑使用原运行的 headless、full、custom、seed 0、静止目标、三个实体、Hybrid A*、onboard 和自滤开启配置。 [ADR-0063](../../docs/adr/0063-ground-start-self-occlusion.md#top) [正式入口记录](../demo/20261122-111638/result.md)

## 结论

全程 28 次规划失败，其中 21 次是 `start_collision`，1 次是 `start_not_free`，1 次是 `goal_not_free`，4 次是 `validation_failed`，1 次是 `dynamics_infeasible`。车始终未动，真实碰撞计数为 0，最终 `MISSION_FAILED / TIMEOUT`。采集覆盖约 120 仿真秒的 `GROUND_APPROACH`，达到任务时限后结束。与原运行等长的前 30 仿真秒共有 8 次失败，其中 7 次为 `start_collision`，1 次为 `goal_not_free`。 [复跑指标](../mission-eval/20261122-custom-0-111638-8782/metrics/summary.json)

21 次 `start_collision` 都命中车体外扩矩形内的未知粗格 `(列 32, 行 87)`，索引 `17432`，格心 `(-33.75, -6.25)`。关键细格 `(64, 175)` 的格心在 `(-33.875, -6.125)`，272 帧证据层均为 `-1`。导致拒绝的是未知值 `-1`，最近的真实静态障碍 `crate_104` 距车心 4.656 m。 [逐次栅格与快照复算](20261122-custom-0-capture/metrics/tick_verify.json)

- 12 次 `start_collision` 的配对投影帧有自车点，但关键细格内的自车点为 0，粗格缺少可用掩码。其中 8 次快照仍新鲜，4 次同时超龄。配对投影记录的深度与标签时间差均为 0。
- 另外 9 次 `start_collision` 的配对快照含粗格 `17432` 的有效位图数据，但证据年龄超过 `0.5 s`，规划回退到原图。唯一一次 `start_not_free` 中，车心格 `(31, 88)` 同样因观测年龄为 `0.528 s` 回退到原值 `-1`。这些是按规划开始时刻基于消息时间和地图签名重建的结果。
- 粗格 `17432` 在 301 帧快照中有 159 帧带掩码。规划成功通过起点检查的后续失败还包括制动视界内未知、路径足迹复核和角加速度上限。 [原始失败记录](20261122-custom-0-capture/metrics/failure_analysis.json)

## 复跑（起步等待验证）

新版独占复跑 `20261122-custom-0-recheck` 使用同一场景配置。首次路径约在仿真 60.17 s 提交，车行驶 8.112 m，原始碰撞 0 次，终态为 `MISSION_FAILED / TIMEOUT`。30 条规划状态含 3 次成功和 27 次失败，`start_snapshot_wait_ms` 均为 0。起步等待已通过台架，实跑未触发。 [正式入口记录](../demo/20261122-121412/result.md) [原始规划状态](20261122-custom-0-recheck/log/planner_status.jsonl)

- 采集器首启因输出目录预先存在而退出。重启后的主包从仿真 60.068 s 开始，图像原始包从 72.9 s 开始。首 6 次 `start_collision` 缺少配对地图和快照记录，因此无法判断当时为何未触发等待。可复算的后续拒绝均发生于首次提交路径之后，其中 14 次候选快照的观测超龄，3 次候选掩码未覆盖阻挡格，另有 3 次外部复算看似可通过，但缺少规划器实际收到的快照身份。 [逐拍复算](20261122-custom-0-recheck/metrics/probe_replay.json)
- 已录制的证据层 188 帧中，旧阻挡细格 `(64,175)` 恒为 `30`。此前持续未知的现象未在这一窗口重现。按标签时间截取进入 `GROUND_APPROACH` 至首次规划成功的 297 帧投影诊断，251 帧有点落进该细格。134 帧同时包含通过像素和因深度边缘被筛掉的试投像素。其余 46 帧在该格内没有可定位的输出或试投像素；这段缺少同帧原始标签和深度，仍无法确认漏点原因。 [逐帧投影诊断](20261122-custom-0-recheck/log/self_diag.jsonl) [证据层统计](20261122-custom-0-recheck/metrics/evidence_cell_check.json)

## GUI 整链验收（路线恢复）

独占 GUI 整链 `20261122-custom-0-gui-recovery` 用正式入口 `./run_demo.sh --gui --backend full --scene custom --map sparse_map --entities all --target-motion static --planner hybrid_astar --trajectory-tracker onboard` 跑一轮。起点缺陷已消失：`start_collision` 与 `start_not_free` 均为 0 次，61 次成功提交，车实际行驶 27.670 m，于仿真 78.404 s 越过旧停车点 `(-26.267, -5.274)`，最近距离 0.873 m，原始碰撞 0 次。终态 `MISSION_FAILED / TIMEOUT`，停在 `(-10.274, 2.192)`，距目标 `(-2.5, 0)` 8.077 m，**未**出现 `TRACKING_SUCCESS`。 [正式入口记录](../demo/20261122-160210/result.md) [规划状态](20261122-custom-0-gui-recovery/log/planner_status.jsonl)

- 75 条规划状态含 61 次成功和 14 次失败（13 `validation_failed`、1 `dynamics_infeasible`），`plan_wall_ms` p95 1276 ms、最大 1482 ms，未触 3.6 s 总预算。自车证据年龄 0.072–1.644 s，59/75 在 0.5 s 内；`planning_self_used` 为 true 的 60 次中快照掩码都带有效位图。同一 raw stamp 下快照可更新：289 个地图戳里 273 个对应多条快照，256 组观测戳逐条推进。平滑回退未观察到。 [逐次统计](20261122-custom-0-gui-recovery/metrics/planner_stats.json)
- 车辆约在仿真 120.8 s 停在 `(-10.274, 2.192)`，规划此后仍每 0.4–0.5 s 提交通向目标的约 8.3 m 路径。实际航向 `0.452 rad`，路径起始切向 `0.016 rad`。跟踪器的带速转向请求约为 `(1.146 m/s, -0.732 rad/s)`。以生产判定重放同图及有效自车掩码，车头方向的 `99` 风险格净空为 `1.644 m`，小于 `2.0 m` 停车阈值。重算期间原始命令降为零，静止档按各向同性净空 `0.932 m` 报紧急停车。仿真 129.25 s 后原始命令也保持为零。 [采样时序](20261122-custom-0-gui-recovery/metrics/final_metrics.json) [净空分布](20261122-custom-0-gui-recovery/metrics/corridor_cell.json)

### 静止重接路径台架

用仿真 `121.872 s` 发布的路径与 `124.0 s` 观测配套的风险图复现。跟踪器以 `0.35 rad` 为静止重接的航向误差上限，先请求原地转向。在 20 Hz 台架上注入对应的小幅航向变化后，首条前进命令在航向 `0.361 rad` 时通过原有安全判定。移除自车证据，或将对应车心格替换为真实占据，相关命令仍被拦截。验证覆盖离线录包和台架。 [跟踪决策](../../docs/adr/0056-ground-path-tracking-feedforward-feedback.md#top) [生产安全判定回归](../../src/agc_ground/test/test_ground_map_snapshot.cpp)
- 首条路径仿真 69.344 s 提交（151 点 / 34.496 m）。此前 20.5–65.1 s 有 12 次 `unknown within braking horizon` 拒绝，期间自车证据年龄 0.93–1.60 s 超过 0.5 s，快照未被采用。 [对齐时间线](20261122-custom-0-gui-recovery/metrics/timeline_aligned.json)

## 产物

原始 bag 含 26 个话题、85229 条消息，覆盖 150.9 s。归档包含逐次分析、运行配置、日志和证据清单。 [原始 bag](20261122-custom-0-capture/bag/run/run_0.mcap) [证据清单](20261122-custom-0-capture/config/evidence_manifest.json) [归档取回复核](../_archive/sparse-map-start-cell-root-cause/20261122-custom-0-capture.tar.retrieval.json)

复跑归档：[逐拍复算](20261122-custom-0-recheck/metrics/probe_replay.json) [关键格分布](20261122-custom-0-recheck/metrics/evidence_cell_check.json) [快照配对](20261122-custom-0-recheck/metrics/snapshot_pairing_actual.json) [取回复核](../_archive/sparse-map-start-cell-root-cause/20261122-custom-0-recheck.tar.retrieval.json)

GUI 验收归档包含 27 个话题、约 3.4 GB，含 `/agc/map/ground_snapshot`、`/agc/ground/planner_status`、`/agc/gt/agc_car` 与 `/agc/ground/contact`。接触话题桥已建立且全程无接触消息，正式指标记录 `collision_count=0` 与 `collision_events=[]`。 [取回复核](../_archive/sparse-map-start-cell-root-cause/20261122-custom-0-gui-recovery.tar.retrieval.json) [验收指标](20261122-custom-0-gui-recovery/metrics/final_metrics.json)

## 保留理由

逐次规划状态、原始风险图、遮挡位图和投影足迹可关联，可用来复核起步失败及验证快照调度改动。
