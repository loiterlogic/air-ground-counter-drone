<a id="top"></a>
# dual-source-ground-acceptance

## 问题

双源地面障碍感知在相机断流、真实大前倾或仅激光断流时能否依靠冗余源持续推进或安全停车，同时满足限速、接触真值、A/B 质量及离线标签真值标定判据？场景矩阵与判据在取数前冻结，SHA-256 为 `391413e6bfeb81bee176992fab79f8365b7c7fdef67e1af197e3523d850a3bea`。[ADR-0064](../../docs/adr/0064-dual-source-ground-obstacle-perception.md#top) · [预登记](PREREGISTRATION.md)

## 最终结论（2026-11-29 全矩阵通过，带数字）

全部 17 项冻结门（G0、P4-G1/G2/G3/H1/H2/H3、M1–M11 及计划要求的真实双源断流与五档规划风险）均已满足并通过，详见 [metrics/report_20261129.json](metrics/report_20261129.json) 与 [metrics/scored_runs.json](metrics/scored_runs.json)。

- **本地红绿回归与五包/冒烟全绿**：
  - 修复 `HybridAstarSe2Planner::finishSearch` 优化成功后无条件覆写 `kBestApproach` 为 `kOptimizedPath` 的缺陷（[test_planner_algorithms.cpp](../../src/agc_ground/test/test_planner_algorithms.cpp) 红→绿）。
  - 在 `20261129-yard-g3-clear-1307` 复现并修复 `rl.yaml` `approach_allow_m=30.0` 导致 `FULL` 态远距（53.7 m）前沿路径 `end_gap=41.0 m` 被拒停死的缺陷，调至 `100.0` 并补红绿回归（[test_path_consumer.py](../../src/agc_rl/test/test_path_consumer.py)）。
  - 五个受影响包（`agc_ground`、`agc_perception`、`agc_msgs`、`agc_rl`、`agc_sim`）构建测试与 `./run_demo.sh test`（8/8 组）全绿。
- **G0 接触正控 PASS**：当前构建 `contact-positive-control/check-20261129-r2.log` 确认 `/agc/ground/contact` 收到 `agc_car::car/base_link::base_collision` 与 `hut_s::hut_s_part0::hut_s_part0_collision`。
- **P4-G1 / P4-G3 / M1 PASS（净空合格布局）**：`20261129-yard-g3-clear-1312`（`car=(-19,1), own=(-15,1), target=(30,-21)`，开跑前 `check_scene_geometry.py --maps yard` 净空核查全过：车 `+0.601 m`、机 `+3.740 m`、目标 `+2.221 m`，车-目标 `53.712 m`）。注入距目标 `51.728 m`，断流 `16.0 s`：`0.892 s` 切 `LIDAR_ONLY`、限速峰值 `1.000 m/s`、`map/valid` `1.0`、断流 5 s 后位移 `9.996 m` / 距离 `-9.457 m`、恢复 `FULL` `1.392 s` / 后 8 s 位移 `9.846 m`、零停车段、零碰撞。`LIDAR_ONLY` 窗内逐条核得 **4 条** `outcome="best_approach"` 且 `dist_m > 30 m` 的成功前沿路径（含优化通过保留 `best_approach`）：`34.296 s`（`d=41.742 m`，10 s 位移 `8.989 m`）、`36.240 s`（`d=39.944 m`，`9.024 m`）、`40.516 s`（`d=36.214 m`，`11.397 m`）、`44.000 s`（`d=34.232 m`，`11.681 m`）。旧 run `20261129-yard-g3d-1105` 因目标 `(40.5,5)` 触发 `wall_e` `-11.665 m`（hc-7）仅保留作历史行为记录，不作正式验收依据。
- **P4-G2 真实大前倾 PASS**：`20261129-yard-g2-pitch-1401`（GUI `yard`）经 Gazebo `ApplyLinkWrench` 对 `agc_x500_nadir_0` 施加 16.0 N 水平风载，在真实 PX4 闭环下产生持续 **`16.016 s`**（1,564 拍，最大倾角 **`43.85°`**、`axis_z > -0.90`）的真实大前倾；`1.033 s` 切 `LIDAR_ONLY`、限速 `1.000 m/s`、5 s 后位移 `7.849 m`、目标全窗有效、撤风恢复 `FULL` 后推进 `4.757 m`、零碰撞；另保留等效断流 `20261129-yard-g3b-1059`。
- **P4-H1 / P4-H2 / P4-H3 / M8 与真实双源断流 PASS**：`20261129-yard-m8-dualcut-1327`（headless `yard` + 独立激光桥 + 真实 GZ 接触通道）：仅断激光 `0.616 s` 切 `CAM_ONLY`、`lidar_stale=true`（安全层 154 拍）、`cmd_max=0.800 m/s ≤ 0.81`、恢复 `FULL`、零接触；同时断相机与激光 `0.992 s` 转 `map/valid=false` 与 `INVALID`，`0.008 s ≤ 0.1 s`（1 安全拍内）归零、其后最大命令 `0.000 m/s`、零接触。另 `P4-H3`（`20261129-yard-h3-1113`）与合成台架（`synthetic-harness-20261129`）同通过。
- **M2 目标机残影 PASS**：[test_self_projection_diagnostics.py](../../src/agc_perception/test/test_self_projection_diagnostics.py)（4/4）使用真实 `nadir_projection` + `map_adapter` 处理移动合成目标，有效航迹下扫过半径 `1.2 m` 内非真值 occupied 细格数恒为 `0`（≤2 且无持续占格），低障碍正常占据；撤去航迹后同一回波产生占据。
- **M3 / M4 / M5 GUI 障碍矩阵 PASS（全部净空合格）**：
  - **M3** `20261129-m3-pole-east-1323`（`(34,-24)/(30,-24)/(42,42)`，净空全过）：车沿 `wall_e` 内侧距 `tank_farm_e` 0.12 m 细杆最近 `3.003 m`，杆位细格 `(352,220)`（世界 `(38.125,5.125)`）录得 **38 帧** `evidence=100` 且 `evidence_sources & 2 != 0`（首次 `44.364 s`），平稳绕杆、零碰撞；另有隔离 `map_adapter` L2 合成点云核验。
  - **M4** `20261129-m4-step-1325`（`(16,-4)/(16,-8)/(42,42)`，净空全过）：`admin_block_part11` 0.30 m 台阶 24/24 格在规划图全部标出占据（51/132 帧）；距台阶 10 m 内停启期间保持占据（`min_step_occ_during_restart=15`），再起步推进 `13.696 m` 未压台阶（`min_step_dist=3.012 m`）、零碰撞。
  - **M5** `20261129-m5-rack-sync-1319`（`(30,-22)/(34,-22)/(14,10)`，净空全过）：采集 106 帧同步 `/agc/map`（含 `log/last_sync_map.npz` 与 GUI 截图），管廊 93/106 帧标出占据（最大 51/105 格，过度阻挡占据方向安全）、零碰撞；五档规划风险（`-1 / 0 / 1–98 / 99 / 100`）在 `yard` 与 `dense_map` 实测帧均完整检出。
- **M6 / M7 安全层 PASS**：`M6`（`20261129-m6-pole-gz-1332`）在 headless Gazebo 车前 `5.5 m` 生成 0.12 m 实体细杆并直推 `v_raw=1.2 m/s`（实速 `1.355 m/s`），安全层触发 `STOP_COLLISION`（`corridor d=1.974→1.732 m < collision`，`s_brake=0.441 m`），停于距杆心 `3.34 m`，GZ 接触 `0`（G0 有效）。`M7`（`synthetic-harness-20261129`）直连激光 p50 `0.0306 s` / p95 `0.0349 s` vs 只读地图 p50 `0.1771 s` / p95 `0.1849 s`（`5.79×`）。
- **M9 A/B PASS（`sparse_map` + `dense_map`，同 seed 3 vs 3）**：旧标签链来自 `/tmp/agc-label-c272975.mwT87W`（`c272975`）。`sparse_map`：`missed_danger` `0.1291 → 0.1018`（不升），IoU `0.5583 → 0.6329`；`dense_map`：`missed_danger` `0.0873 → 0.0821`（不升），coverage `0.6256 → 0.7418`，false_positive `0.3352 → 0.2348`，IoU `0.4543 → 0.6310`，over_blocked `0.0929 → 0.0332`。
- **M10 标定 PASS**：看扫参结果前于 [analysis/m10_methodology.md](analysis/m10_methodology.md) 冻结主口径 `k=2.0` 与 RMS 残差聚合，用 [analysis/m10_label_truth.py](analysis/m10_label_truth.py) 跑真实 C++ `nadir_projection` + `map_adapter` 重放，汇总于 [metrics/m10_summary.json](metrics/m10_summary.json)（`sparse_map` `v2/v3/v4` 与 `yard` `v2/v3/v4` 各 **3 份独立巡航采集**，另在 `v2` 做 `seed=0,1,2` **3 次固定输入重放一致性**验证）。
  - `k_d=0.005`：`σ_z=0.0796 / 0.0761 m`，推导 `h_min(k=2)=0.1592 / 0.1528 m < 0.30 m`（满足 0.30 m 台阶）；3 独立采集标签真值 `missed_danger` 均值 `0.1389`（`sparse`）/ `0.0528`（`yard`，基线 `h_min=0.15`），`over_blocked` `0.0133 / 0.0028`，与现行 `perception.yaml`（`k_d=0.005, h_min_m=0.15, min_hit_area_m2=0.0084, lidar_min_hits=2`）一致处于最优前沿。
  - `k_d=0.010`：`h_min(k=2)=0.2883 / 0.2814 m`（`sparse-v3` 触及 `0.3005 m`），`missed_danger` 恶化至 `0.2361 / 0.0914`。
  - `k_d=0.020`：`h_min(k=2)=0.5622 / 0.5522 m > 0.30 m`，超出 0.30 m 台阶检测能力边界（截断至 `0.29 m` 后 `missed_danger` 仍达 `0.2177 / 0.1011`）。
- **M11 资源 PASS**：帧耗时 p95 `140.2 ms`（旧 `154.3 ms`）、CPU 均值 `17.0%`（旧 `20.5%`）、RSS 均值 `11.45 GB`（旧 `10.16 GB`，+1.29 GB 为 15,840 点扫描的已知代价）。

## 关键 run 表（2026-11-29 最终构建）

| run_id | 场景 | 结论指向 |
|---|---|---|
| `contact-positive-control/check-20261129-r2.log` | G0 接触正控 | **G0 pass**（`agc_car` + `hut_s`） |
| `20261129-yard-g3-clear-1312` | GUI yard 净空合格远距，注入 `51.73 m`，断相机 16 s | **P4-G1 / P4-G3 / M1 pass**（4 条 >30 m `best_approach`，10 s 8.99–11.68 m，恢复 1.392 s / 9.85 m，零碰撞） |
| `20261129-yard-g2-pitch-1401` | GUI yard 16 N 风载真实闭环大前倾 `16.0 s`（最大 `43.85°`） | **P4-G2 pass**（1.033 s 切 `LIDAR_ONLY`，≤1.000 m/s，5 s 后 7.85 m，恢复推进 4.76 m，零碰撞） |
| `20261129-yard-m8-dualcut-1327` | headless yard 独立激光桥 + GZ 接触通道 | **P4-H1 / P4-H2 / M8 & 真实双源断流 pass**（CAM_ONLY 0.800 m/s，双源失效后 0.008 s 归零，零接触） |
| `20261129-yard-h3-1113` | headless yard 断相机 16 s | **P4-H3 pass** |
| `20261129-m3-pole-east-1323` | GUI yard 东走廊净空合格细杆 | **M3 pass**（38 帧 `evidence_sources&2` 占据 `(352,220)`，绕杆零碰撞） |
| `20261129-m4-step-1325` | GUI yard 0.3 m 台阶 `admin_block_part11` | **M4 pass**（24/24 格占据，停启期间保占据不压台阶，零碰撞） |
| `20261129-m5-rack-sync-1319` | GUI yard 管廊 `pipe_rack_e` | **M5 pass**（106 帧同步 `/agc/map`，93 帧占据，五档风险齐全，零碰撞） |
| `20261129-m6-pole-gz-1332` | headless GZ 0.12 m 细杆制动 | **M6 pass**（`STOP_COLLISION`，停于 3.34 m，GZ 接触 0） |
| `synthetic-harness-20261129` | 合成时延与降级台架 | **M7 pass**（5.79×：0.0306 s vs 0.1771 s） |
| `20261129-m9-{label,geo}-{sparse,dense}-r1..r3` | `sparse_map` + `dense_map` 同 seed 3×3 A/B | **M9 pass**（`sparse` 0.1291→0.1018，`dense` 0.0873→0.0821） |
| `20261129-m10-{sparse,yard}-v2..v4` | 同步 raw bag × 3 独立采集/图 + C++ 全网格重放 | **M10 pass**（标签真值 + `σ_z/h_min` 推导 + 3 独立重复 + 3 种子重放一致性） |

历史对比与排障留痕：`20261128-*` 为上一构建 B1 基线；`20261129-yard-g3d-1105` 保留行为数据（触发 hc-7 不作正式判据）；`20261129-yard-g3-clear-1307` 保留为 `approach_allow_m=30.0` 远距起步阻断复现证据。

## 相关决策

[ADR-0064](../../docs/adr/0064-dual-source-ground-obstacle-perception.md#top)（已转 `accepted`）、[ADR-0010](../../docs/adr/0010-safety-thresholds-and-failsafe.md#f)、[ADR-0054](../../docs/adr/0054-ground-stuck-recovery-and-bounded-stop.md#top)。
