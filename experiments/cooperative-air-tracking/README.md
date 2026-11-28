# cooperative-air-tracking

## 问题

P1「地面抵近侧提示」对照检验两臂的空中跟踪参考误差 RMSE，以及提示能否达到 0.02 m 的最小有意义收益。先导数据用于核对提示实效、测量可比性和步长限幅。[正式确证结果](#p1-cooperation-confirmatory)

## 相关决策

[ADR-0022](../../docs/adr/0022-research-propositions-and-decision-rule.md#air-tracking-dv)（P1 primary DV、MME=0.02 m、[地面抵近侧提示](../../docs/adr/0022-research-propositions-and-decision-rule.md#ground-approach-cue)、[(g) 样本量](../../docs/adr/0022-research-propositions-and-decision-rule.md#g)）、[ADR-0020](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints)（硬约束）、[ADR-0021](../../docs/adr/0021-gui-headless-equivalence.md#top)（GUI/headless）、[ADR-0059](../../docs/adr/0059-codex-dsh-handoff.md#flow)（交接）、[实验产物规范](../../docs/conventions/实验产物规范.md#top)。

## 运行

正式入口使用 `custom`、带障碍的 `yard`、`irregular`、`full`、headless 和 60 s 主窗。两臂均跟踪，仅切换地面抵近侧提示。[冻结命令、参数与种子](20261128-p1-cooperation-confirmatory/config/preregistration.json)

### 无障碍先导诊断

- 基线 `84894cec165035e140f9d502d9a13dc023473af0`；`colcon build --symlink-install -DCMAKE_BUILD_TYPE=Release` 9 包成功。
- 入口（两臂同参，仅 `--research-arm` 不同）：
  ```bash
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 scripts/tools/episode_runner.py --scenes irregular_track --backend full --mode gui \
    --obs-horizon-s 60 --campaign cooperative-air-tracking \
    --research-arm coop|noncoop --seeds <SEED> \
    --timeout 420 --wall-watchdog-s 900 --ready-timeout-s 180 --start-timeout-s 180
  ```
- 37 个 episode run 全部 `TRACKING_SUCCESS`（0 超时、0 infra、0 缺测）；34 个进入配对分析，3 个是探针脚本调试期重跑（[`attempts.json`](20261127-cooperative-air-tracking-093900-2765/metrics/attempts.json) 逐条列出）。
- 原始 run 落在各自的 logger 目录 `experiments/mission-eval/<run_id>/`（未搬迁）；逐对 `run_id` 见 [`pairs.csv`](20261127-cooperative-air-tracking-093900-2765/metrics/pairs.csv)。
- 关键 run 目录：[`20261127-cooperative-air-tracking-093900-2765`](20261127-cooperative-air-tracking-093900-2765/)（诊断与汇总产物、脚本副本、参数快照）。

## 结论

**正式 P1 判为 `falsified`**。9 个完整配对的 95% CI 上限为 +0.001196 m，低于 0.02 m。[确证与范围](#p1-cooperation-confirmatory)

### 1. 可比性门：通过

5 对 gate 种子（101–105）与 12 对独立 pilot 种子（201–212）全部满足：两臂 `TRACKING_SUCCESS`、
`obs_horizon_reached=true`、`air_tracking_dv.applicable=true`、`ref_source=gt_adapter`、
窗口 60 s、窗内样本 4646–4875、`hold.events=0`、可见率 0.9967–1.0000、`shield_infeasible_rate=0`。
126 817 条 `tracking_status` 里 `source` 只有 `tracking`（104 696）与 `no_permit`（22 121），**`base` 出现 0 次**；
`frozen` 为真 0 拍（无 hold，故「必要时 hold」本 pilot 未触发，能力由既有回归覆盖）。
参数差异只有 `standoff_follower.ground_approach_cue_enabled`（见 [`air_param_diff_210.txt`](20261127-cooperative-air-tracking-093900-2765/metrics/air_param_diff_210.txt)：
`diff` 只有该行，`true` → `false`）；`scene_manifest` 的 nodes / geometry / spawn / assertions / seed_protocol 两臂逐值相同。

### 2. 提示实效：可重建信号，成立

用 `ref.vel / rate_hz` 与 `ref.pos − ref.vel/rate` 精确反解每拍机体位置与步长（不依赖时间戳配对），
再按 ADR-0022 的 `τ = 0.5·proj_tangent` 算期望切向修正：

- 提示可用拍（`r > safe_max` 且 `/agc/ground/odom` 年龄 < 0.5 s）两臂各 ≈7 650 拍；
- 在 `|τ| ≥ 0.10` 的方向可分拍上（coop 57 / noncoop 71），实测切向修正 / 期望切向修正
  **coop 中位数 1.000（各 run 均 ≥ 0.5）**，**noncoop 中位数 0.000**——两臂在方向可分的拍上完全分开；
- 逐拍径向分量中位数两臂均为 1.0（保留向内分量），与 ADR 的 `atan(0.5)` 上限一致：
  实测最大转向 23.75°（coop）/ 26.46°（noncoop 的同口径期望值，说明机会本身存在）。

可复核判据：coop 的切向修正比在各 run 均 ≥0.5，noncoop 在各 run 均 ≤0.05 —— 两臂在同一批方向可分拍上
直接分层，而不是靠"没看到差异"反推。这证明**提示确实作用到了参考**。

### 3. 限幅诊断：RMSE 由限幅层支配，但配对差不是

两套分层（口径见 [`p1_layers.py`](20261127-cooperative-air-tracking-093900-2765/config/p1_layers.py)）：

| 层 | 口径 | 样本占比 coop/noncoop | 平方误差贡献 coop/noncoop | 层内 RMSE coop/noncoop |
|---|---|---|---|---|
| design_clip（**可重建**） | `\|clamp(r,8,11.2)−r\| > 0.1`，由站距律+限幅常量判定 | 0.1615 / 0.1593 | **0.889 / 0.883** | 0.0916 / 0.0911 |
| design_other | 其余 | 0.8385 / 0.8407 | 0.111 / 0.117 | 0.0141 / 0.0143 |
| near_limit（**近限幅代理**） | 输出步长 ≥ 0.0995 m（= 1.99 m/s） | 0.1599 / 0.1586 | 0.959 / 0.956 | 0.0956 / 0.0950 |
| near_limit_other | 其余 | 0.8401 / 0.8414 | 0.041 / 0.044 | 0.0085 / 0.0088 |

- **可重建结论**：限幅层占窗内约 16% 的拍、近 89% 的平方误差；**两臂的限幅占比与层内 RMSE 无实质差别**
  （配对差 +0.0023 share，sd 0.0076）。剔除限幅层后两臂 RMSE 都降到 ≈0.014 m，
  配对差均值 +0.0003 m——**配对差不是限幅造成的组间差**。
  逐对 `corr(delta, Δ限幅占比)` = −0.42（可重建口径）/−0.40（代理口径），弱到中等；两臂占比本身几乎相同
  （0.1615 vs 0.1593），故不把该相关当作处理效应，它更可能来自两臂共享的目标相位。
- **只是代理**：`near_limit` 只看输出贴近 2 m/s，无法区分「按设计必须限幅」与「正常抵近恰好取满」；
  两者对 3921/163200 拍（2.4%）分类不同。凡引用"限幅率"的地方须标明用的是哪一套。

### 4. 配对差与 σ（pilot）

12 对独立 pilot 种子：`delta = RMSE(noncoop) − RMSE(coop)`，单位 m。

- 均值 **+0.000086 m**，样本标准差 **σ = 0.002648 m**（95% CI `[0.001876, 0.004495]`），
  范围 `[−0.004689, +0.005016]`。gate 5 对：均值 −0.001517、sd 0.001566。
- 全部 17 对合起来 sd 0.002449；剔除限幅层重算 sd 0.001814——σ 的量级在两种口径下稳定在 mm 级。
- **N 规划曲线**（[ADR-0022 (g)](../../docs/adr/0022-research-propositions-and-decision-rule.md#g)，α=0.05、power=0.80、
  `z=2.801585`、MME 固定 0.02 m、`n = ⌈(z·σ/(Δ_true−MME))²⌉`）：

| σ 来源 | σ (m) | 余量 0.005（Δ_true=0.025） | 余量 0.01（Δ_true=0.03） | 余量 0.02（Δ_true=0.04） |
|---|---|---|---|---|
| pilot 点估计 | 0.002648 | 3 | 1 | 1 |
| pilot CI 下限 | 0.001876 | 2 | 1 | 1 |
| pilot CI 上限 | 0.004495 | 7 | 2 | 1 |

  N 全在个位数：以 mm 级 σ 计，只要真实效应真的超过 0.02 m，几十对都用不上。**这个 N 只有在
  「独立设计效应已锁定、且两臂差值的方差结构就是这个量级」时才成立**——见下节的可比性保留。

### 5. 未解决的可比性保留（需 Codex 裁定）

**固定窗起点两臂不同步**。ADR-0022 定义窗口自**各臂首个 active 拍**起 60 s；实测两臂该拍相差

- 平均 3.59 s、最大 10.46 s（17 对）；窗内目标相位因此系统性错位。

配套诊断（[`window_curve.json`](20261127-cooperative-air-tracking-093900-2765/metrics/window_curve.json)、
[`phase_match.json`](20261127-cooperative-air-tracking-093900-2765/metrics/phase_match.json)）：

- 两臂**同步**平移窗口 ±10 s，每对 `delta` 的变动范围中位数 0.00223 m、sd 0.00058 m——
  与观测到的 `|delta|` 中位数 0.00153 m 同量级；
- 单 run 内滑窗 RMSE 的 sd 中位数 0.00702 m（远大于配对差本身），说明 60 s 窗对目标相位的采样
  噪声是主方差来源，而不是臂间差；
- 按目标相位对齐后重算，`delta` 的 sd 升到 0.01168 m（17 对），已不再支持"mm 级 σ"的结论。

⇒ **σ=0.002648 m 是"各臂自有窗"口径下的数**；换成按目标相位对齐的口径，σ 升到 0.01168 m（约 4.4 倍）。
是否接受现行 per-arm 窗口作为确证口径，属于口径裁定，不由本 pilot 自定。
凡在此之前给出的 N 都只能当"若沿用现行窗口口径"的规划量。

### 6. 不可重建的部分

- 提示的**收益**（是否改善跟随误差）不可从本 pilot 判定：效应点估计 +0.0001 m，绝对值远小于
  窗口放置带来的不确定度，且未做确证。本报告只给"提示生效"与"限幅不主导配对差"两条。
- GUI 渲染后端 37 次 episode 中 3 个记为 `ambiguous`（`gui_renderer_status`），其余 34 个为 `ok`
  （NVIDIA RTX 4060 / llvmpipe 各 1）；3 个 ambiguous 全在 coop 侧（种子 203/204/205）。GUI/headless 等价未在本 campaign 重做，沿用 ADR-0021 的既有结论。


### 7. 已用种子（确证隔离用）

gate 101–105（口径/可比性核验）、pilot 201–212（σ 估计），共 17 个种子、37 次 episode。
清单与逐条 run 见 [`used_seeds.json`](20261127-cooperative-air-tracking-093900-2765/metrics/used_seeds.json)；
下一个未用种子 213。确证预注册**不得**复用上述任何种子（[ADR-0022 (h)](../../docs/adr/0022-research-propositions-and-decision-rule.md#h) 种子隔离）。

## 带障碍 yard 复核（基线 `67de0851`，2026-11-27）

上一节是无障碍批次的结论，本节是带静态障碍 `yard` 上的独立复核；两者数值**不可逐值对照**。

- 入口：`--scenes custom --world-map yard --target-motion irregular --backend full --safety-enforce off --obs-horizon-s 60 --campaign cooperative-air-tracking --research-arm coop|noncoop --mode headless|gui --seeds <213-220>`。
- 产物：[`20261127-cooperative-air-tracking-analysis/`](20261127-cooperative-air-tracking-analysis/)（`config/pairs_spec.json` 16 对配对、`config/scripts/` 探针与分析脚本、`metrics/` 汇总；已归档）。
- 通过项：`world_obstacles=static`（42 个障碍 ID 与 `yard.yaml` 逐值同序）、`ground_safety_enforce=false` 且运行期 `enforce/enforced` 全 false、`v_raw==v_out` 55 928/55 928、恢复 `safety_enforce=false`、空中 `shield_enforced=true`；两臂 `TRACKING_SUCCESS`、`ref_source=gt_adapter`、窗内样本 4586–4877、`base` 0 次；提示切向比 coop 中位 1.000 / noncoop 0.000；限幅层占 16.1% 拍、贡献 79.6% 平方误差。
- **未通过项：GUI/headless 模式等价。** 8 对同 seed 的 `delta_gui − delta_headless` 均值 +0.00710 m、95% CI [−0.01280, +0.02699]，未落入 ±0.005 m 界限（单点 seed 216 的 GUI noncoop 有 31 次 hold 冻结，主导该结果；事后剔除后 CI [−0.004913, +0.002491]，但不得当作等价证据）。⇒ headless 规模批跑不授权，σ 与确证 N 未锁定。
- 相位锚点：DV 窗起点相对同钟 `episode t=0` 偏移 −0.62…−2.33 s（27/32 run 有锚点，5 个缺测）；起步闸门超时 0 次。平移敏感性只在两臂都有完整 60 s 原始覆盖的 7 对上成立，`delta_k` sd 0.00690 m，与 |delta| 同量级——窗口放置口径仍须预注册前裁定。
- 种子：213–220 已用于本批复核，下一阶段从 **221** 起；历史 101–105、201–212 仍隔离。

### seed 216 的交付延迟诊断

- 旧 GUI noncoop 记录中，探针全部话题最长同时空档为 0.3355 s（31.6273–31.9628 s）。空中里程计随后集中到达，20 ms 内的 48 条样本跨越 0.683 s 源时间。首个目标超龄 hold 簇附近贡献了约 85–86% 的平方误差，取决于诊断配对方向。单拍参考失效约占 0.5%。具体的交付阻塞位置未定位。[原始时间线](20261127-cooperative-air-tracking-162711-8822/probes/noncoop_216.jsonl) · [诊断指标](20261127-cooperative-air-tracking-162711-8822/metrics/findings.json)
- 串行诊断的 3 次 GUI 和 2 次 headless 均成功且无 hold，未形成完整的两臂模式对照。另有 2 次并发 GUI 尝试共用 Gazebo 分区并发生串场，均为基础设施事故，原始产物已在交接前删除。此次共已知 7 次尝试。继续保留原先的 seed 216 异常配对，模式等价仍未通过。[串行试次](20261127-cooperative-air-tracking-162711-8822/metrics/trials.json)
- 跨进程取证使用基线 `600018a`。LTTng UST 与探针同轴后逐进程标定残差 ≤72 µs，暂停消费者 0.6 s 的正对照仍见 12 次源发布、0 次回调。4 次串行 GUI（216/217 × coop/noncoop）全部 `TRACKING_SUCCESS`，窗口内 hold 和负参考年龄均为 0，最大接收空档 0.019–0.054 s，旧交付异常 0/4 复现。[诊断](hold216-delivery-trace/metrics/diagnosis.md) · [逐试次](hold216-delivery-trace/metrics/trace/trials.json)
- 旧 216 的 14 拍目标超龄与里程计集中交付、连续 5 条空目标数组同期。另有 30 个参考失效单拍，参考源戳相对同刻里程计源戳相差 −1.2 至 +8.1 ms。旧记录缺跟踪器本地时钟，参考负年龄仍是待核实的解释。交付停顿的具体阻塞层待定位，该诊断没有占用 221 起的正式种子。
- 1 次 headless 启动失败单列为基础设施尝试。Fast DDS 无法初始化共享内存段，目标驱动和空中 lifecycle manager 随后退出。任务未启动，runner 等至墙钟看门狗超时。另有会话中断和探针覆盖事故，已保留残件及可恢复的 trace。[启动日志](hold216-delivery-trace/log/ep_custom_216.log) · [runner 报告](hold216-delivery-trace/metrics/runner_report_headless_attempt5.json) · [覆盖记录](hold216-delivery-trace/probes/recovered-171205/DAMAGE_NOTE.md)

## 串行私有 shm 正式等价（基线 `e1061ea`，2026-11-27）

- 入口：每回合 `unshare -Urm --propagation private` + ns 内空 `tmpfs /dev/shm`，其余同 yard 复核；预注册 `experiments/cooperative-air-tracking/20261127-cooperative-air-tracking-serial-equiv-185434/config/preregistration.json`（sha256 `25e22e7b…16ac`，提交 `2ec933e`，早于正式首跑）。
- 产物：[`20261127-cooperative-air-tracking-serial-equiv-185434/`](20261127-cooperative-air-tracking-serial-equiv-185434/)（预注册、48 次尝试 ledger、逐 run SHM 取证、逐 seed 四元组、`metrics/verdict.json`；已归档）。
- 9 个完整四元组提供描述性主量。换成 ADR 符号 `delta_headless − delta_gui` 后，均值 **−0.000247 m**，95% CI **[−0.003096, +0.002603] m**。冻结值为 12 个 seed。221 在冻结前有一次误启，中止于任务开始前。事后移除 221 的 8 个四元组给出 CI **[−0.003171, +0.003165] m**，作为敏感性记录。
- 率类在四元组子集中使用了 Bonett–Price 及零 discord 精确上界，冻结文本指定 Newcombe method 10。按臂核对能获得 coop 10 对、noncoop 11 对的有效任务。两臂均零 discord，95% 精确上界分别为 25.9 pp 和 23.8 pp。零 discord 时 59 对才可低于 5 pp，即每模式 118 次有效回合。每模式 40 次只能提供每臂至多 20 对，同法上界仍为 13.9 pp。
- GUI infra 3/24（12.5%），headless 0/24。223 和 228 的 Gazebo GUI 日志没有世界加载，`/world/agc_world/create` 一直不可用。229 的任务明确报 `clock_not_progressing`，Agent 退出在收尾信号之后。冻结文本声明 infra 率超 10% 时立即停报，整批实际执行了 48 次。保留全部尝试，gate 为 `not_evaluable_as_specified`，headless 规模统计暂停。
- 221–232 已用，下一批新统计种子从 **233** 起。48 次私有 `/dev/shm` 起始均为空。

<a id="yard-gui-startup-check"></a>
## 带障碍 yard 的 Gazebo 启动探针

- 基线 `d786b8c`，入口 `ros2 launch agc_sim world_bringup.launch.py world_map:=yard`，源码与安装文件哈希一致，使用私有空 `/dev/shm`，未传 seed。
- 服务端直接加载派生 SDF。创建门报告就绪后启动独立 GUI，该客户端订阅 `/world/agc_world/stats`。场景包含 `agc_car`、`target_uav` 和全部 42 个障碍。OGRE 显卡记录先于 GUI 进程，GUI 接入与渲染由客户端日志、Gazebo 窗口截图及相机回读验证。证据于 30.7 s 齐全，进程组正常退出。
- 范围限于世界、实体创建与 GUI 接入。两台实体的首次创建请求均未在期限内应答，重试时名称已存在，最终按场景服务查验实体。证据已归档，跨路径取回复核 10 个文件、0 差异。[`20261127-yard-gui-startup-check/`](20261127-yard-gui-startup-check/)

<a id="shortchain-229"></a>
## seed 229 短整链核验（基线 `4ba00bb`，2026-11-27）

- 范围：已曝光 seed 229 的单 seed 四组合（GUI coop → GUI noncoop → headless coop → headless noncoop），每组合一次尝试、独立 `run_id`、严格串行、每回合私有空 `/dev/shm`、LTTng 关闭。只验取数与完整性，**不是**等价检验，样本不进入正式统计。
- 结果：四次尝试全部 `mission_terminal / TRACKING_SUCCESS`；`obs_horizon_reached=true` 且 logger `sim_end_s ≥ window_start_s + window_s`（余量 +0.012…+0.036 s）；`air_tracking_dv.applicable=true`、`ref_source=gt_adapter`、60 s 窗、样本 4740–4856；`hold.events=0`、`ticks_triggered=0`、`shield_infeasible_rate=0`、`reset_failed=false`。
- 旧失败复核：GUI coop 在旧基线 `2ec933e` 上于 `clock_not_progressing` 处 infra 失败；本轮同组合首次尝试即通过时钟门（`reset_done=11.352 now=11.392`），`gz sim -s` 先起、`scene_spawn_gate READY(ok)` 后才接入 `gz sim -g`，GUI 窗口与逐 run renderer 均有证据。
- 两臂唯一差异仍是 `standoff_follower.ground_approach_cue_enabled`（coop `true` / noncoop `false`）；同模式两臂 air 参数快照其余逐字节相同，GUI 与 headless 的 coop 快照 `diff` 为空。地面安全层 observe-only（`shield_layer_enabled=false`、`safety_enforce_observed=false`），空中自避障保持执行。
- 单 seed 自检数字：`delta = RMSE(noncoop) − RMSE(coop)`，GUI −0.001687 m、headless +0.000933 m，`delta_headless − delta_gui = +0.002621 m`。n=1，无 CI，**不**可读作等价结论。
- 墙钟 85.9–90.5 s/次；四回合均无 infra、身份、窗口、硬约束或清场问题，无首次确定阻塞。产物：[`20261127-shortchain-229-probe/`](20261127-shortchain-229-probe/)（计划、air 参数快照、`metrics/attempts.json`、`metrics/window-check.json`、`metrics/isolation.json`、报告），回合目录与 episode 目录均已归档并跨路径取回验证。

<a id="p1-rmse-mode-equivalence"></a>
## P1 专用 RMSE 模式等价（基线 `fd1af69`）

- [冻结预注册](20261127-p1-rmse-mode-equivalence/config/preregistration.json) SHA256 `730d42d6…88b1b0`，早于首跑。seed 233–242 各预排四组合，按序尝试 40 次，GUI 与 headless 各 20 次。未替换失败或补抽。证据归档跨路径取回复核 199 个文件，0 差异。
- **`equivalent`**。从逐回合 summary 复算，9 个完整四元组的 `delta_headless − delta_gui` 均值 −0.000442 m，SD 0.003704 m，95% 配对 t 区间 [−0.003289, +0.002404] m，完全位于 ±0.005 m 内。单侧 p 分别为 0.003057 和 0.001131。[逐种子差值与判定](20261127-p1-rmse-mode-equivalence/metrics/verdict.json)
- 39 次任务尝试均完成 60 s 主窗。240 headless coop 的 `scene_spawn_gate` 创建请求未收到应答，启动失败且无主窗。该回合属 infra，GUI 0/20、headless 1/20。236 headless noncoop 为一次任务超时，主窗及 RMSE 有效，保留在主量和任务分母。逐臂成功率为 coop GUI 10/10、headless 9/9，noncoop GUI 10/10、headless 9/10。其余三组超时均为 0，headless noncoop 为 1/10。
- 首回合采集脚本将查询进度的 shell 计为残留，按 runner 的进程组回收证据和私有共享内存记录更正 `cleanup_ok` 与 `hard_failure`。保留原行、两行规范化哈希与初次停跑输出。档案报告中「40 次均达到观测时长」以原始账本为准，实际为 39 次。P1 授权范围见 [ADR-0021](../../docs/adr/0021-gui-headless-equivalence.md#p1-mode-equivalence)。233–242 与后续 σ、确证种子隔离。

<a id="p1-headless-sigma"></a>
## P1 headless σ 预实验（基线 `9984548`，2026-11-28）

- [冻结预注册](20261127-p1-headless-sigma/config/preregistration.json) SHA256 `5b78cb59…2f17fd`，提交 `9984548` 早于首跑。只用未曝光的 seed 243–252，每 seed 两臂（coop/noncoop）各一次 headless，共 20 次尝试；单 worker 串行、每回合独占 run_id、私有挂载命名空间内空 `/dev/shm`、LTTng off。
- 结论：20/20 任务成功、0 infra、0 超时，10 个完整配对。`delta = RMSE(noncoop) − RMSE(coop)` 的样本 SD **0.00124598 m**，χ² 双侧 95% CI **[0.00085703, 0.00227467] m**，单侧 95% 上界 **0.00204988 m**（上界/SD 1.645 ≤ 1.8）。仅估计 σ 与候选 N，未选定最终 N。
- 主窗 20/20 完整（最小余量 +0.008 s），`ref_source=gt_adapter`、42 障碍、两臂生效值与隔离清场逐回合核对。宿主 `/dev/shm` 的两次瞬时变化分别归属 DSH Electron/Chromium 与 Sunlogin 远程桌面，非回合进程；原账本与更正留档。
- 233–242 与本次及确证隔离；243–252 不进入确证，下一未用 seed **253**。[报告与候选 N](20261127-p1-headless-sigma/metrics/report.md)

<a id="p1-cooperation-confirmatory"></a>
## P1 地面抵近提示确证（基线 `fd4d248`，2026-11-28）

- [冻结预注册](20261128-p1-cooperation-confirmatory/config/preregistration.json) SHA256 `49217559…9d76746`，提交 `fd4d248` 早于首跑。只用未曝光的 seed 253–261，每 seed 两臂（coop/noncoop）各一次 headless，最多 18 次尝试；单 worker 串行、独占 run_id、私有挂载命名空间内空 `/dev/shm`、LTTng off。
- 结论：**falsified**。18/18 任务成功、0 infra、0 超时，9 个完整配对。`delta = RMSE(noncoop) − RMSE(coop)` 均值 **−0.000582 m**、样本 SD **0.002313 m**，双侧 95% 配对 t 区间 **[−0.002360, +0.001196] m**，上限严格小于 MME 0.02 m。单侧 p：支持 0.999999998、证伪 2.087e-09。不适用 `followup_planning`（非 inconclusive）。
- 主窗 18/18 完整（`sim_end_s − (window_start_s + 60)` 余量 +0.008…+0.024 s，容差 1e-6 s），`ref_source=gt_adapter`、42 障碍、两臂生效值与身份逐回合核对；`min_clearance_m` 18/18 有有限值（3.652–12.479 m）。墙钟合计 1 684.2 s、批次单调 1 686.5 s。
- 两臂固定窗可见率的逐回合均值为 99.759%（coop）和 99.796%（noncoop），active 窗逐回合均值为 99.679% 和 99.885%。保留原始分母与 18 个回合的终态。
- 相位对齐敏感性**不可用**，本批留存聚合指标。复核 `air_tracking_dv.window_start_s` 和 `episode_windows[0].enter_s` 后，两臂首个 active 拍的最大差值更正为 10.684 s（seed 254）。判定使用各臂自身的预注册固定窗。
- 233–242 模式等价、243–252 σ 预实验、本批 253–261 互不重叠，下一未用 seed **262**。[报告](20261128-p1-cooperation-confirmatory/metrics/report.md) · 归档 `experiments/_archive/cooperative-air-tracking/20261128-p1-cooperation-confirmatory.tar`（跨路径取回复核 86 个文件、0 差异）与 18 个 episode 归档。

## 保留理由

满足五条收录标准：服务于 ADR-0022 P1（问题可复用）；被该 ADR 与本报告引用；入口命令 + `config/`
参数快照 + 37 个真实 run_id 可复现；结论带数字；`metrics/summary_stats.json` + `pairs.csv` + 逐 run
`summary.json` 为结构化指标。
