<a id="top"></a>
# double-channel-gui-tracking

## 问题

在 Gazebo **GUI** 里用固定 `double_channel` 夹具的真车（`agc_car` 物理）跑完整在线链时，
两条腿（门 0 / 门 1）各自能否从原始起终点出发、被地面跟踪消费者真实跟车、并越门到达？
规划器在**在线预算**下的提交行为与离线对拍是否一致？——即：这条 GUI 整链在哪一层卡住。

## 结论

- 派生世界为 50×30 m，墙列位于 x∈[25.0,25.5]，两门物理净宽各 3.5 m，出生净空余量 19.42 m。三个墙模型的碰撞与渲染几何逐值相同。GUI 烟测的无引导基线 12 拍全部搜索超时，零次路径发布。
- 门引导实验节点的四次实跑中，门 0 到位 1/2，门 1 到位 2/2，接触记录 0 次。两扇门首发路径的位置与离线结果逐点一致。门 0 成功腿为 59.5 s，横向误差最大 0.340 m、p95 0.229 m。门 1 重跑为 52.3 s，横向误差最大 0.657 m、p95 0.345 m，最大误差出现在换路后。4 次结果见 `metrics/leg_metrics.json`。
- 两门重跑分别提交 11/15 和 11/13 拍，均包含 10 次周期重规划。门 0 首跑在 revision 3 后连续 35 拍失败，包含 2 次动力学拒绝和 33 次足迹拒绝。旧路径戳保持在仿真时刻 8.616 s，约 17.87 s 过期停车，150 s 截止计超时失败。
- 门 0 停车位姿 `(20.70973, 11.07664, -1.30055 rad)` 在原始栅格离线复放，0 m/s 起速下以相同 85 次扩展复现足迹拒绝。原始候选首个碰撞位姿位于门内约 `(25.36593, 4.77527, 0.36653 rad)`，外扩足迹探针落入第 50 列、第 11 行的 `99` 格。相同起点给门 1 的引导候选通过完整复核。固定门号的实验节点因此仍可能在车辆移动后卡在同门的不可执行候选上。
- 仿真约 30 s 发布了路径外的 16 格合成阻挡。两次成功重跑的后续提交都采用了变更后的地图签名，诊断原因仍为 `periodic`。这份证据覆盖更新地图上的提交，独立的地图变化触发没有在本 run 中得到验证。
- **门 0 停车位姿在修复后离线恢复**：同一栅格只把起点换成停车实测
  `(20.709730037293767, 11.076637676783577, -1.3005498356114489)` / 0 m/s，`guided` 给出
  `guide_gate=0` / `path_gate=0` / 135 点 / 31.171 m 的完整候选，独立 `--validate-path`
  `valid=true`、离障 0.25 m。仍走门 0。见 run `…-232000-8a61`。该停姿的在线复核见下文 run `…-094944-fded`。
- 同一 run 的普通模式 benchmark 原始结果有 `validation.valid=true`。该 run 另一次普通模式独立复核的输入由二维坐标保留六位小数并补零航向构成，记录的是转换后路径的复核结果。门 0 的判据使用完整精度的原始 SE(2) 位姿。
- GUI 复验将实验节点的周期设为 20 s。仿真钟 1.232 s 在路径外把 16 格
  `0→100`，第一条重规划诊断原因为 `map_blocked_changed`，新路径提交戳为 1.460 s，距注入 228 ms。
  用注入后地图（`planning_map_stamp_ns=1320000000` 晚于注入后地图戳 `1236000000`）成功提交
  `path_revision=2`、Path `header.stamp=1.460`，签名 `f63466497d52fd04 → 3270f438bce13354`。
  全程无周期重规划、无恢复请求、无复位/时钟跳变；预算 70.9 ms ≪ 3600 ms。
  锚点拼接因曲率超限被拒，随后从当前位姿重算并成功提交。详情见该 run 的 `metrics/map_trigger_evidence.json`。
- **门 0 从原停车位姿首发并到位**（run `…-091508-fd5c`）：以实测停姿
  `(20.709730037293767, 11.076637676783577, -1.3005498356114489)` 作为**合规出生位**，
  首帧真值与规格位姿逐值相同、0 m/s；首次提交 `first_goal` / rev 1 / 135 点 / 31.171 m，
  与离线 guided 候选同点数同长度，独立 `--validate-path` `valid=true`、离障 0.25 m；
  真值在墙列处 y∈[4.498,4.675]（门 0 带），到位，接触 0。
- **路径过期后在线重规划**：同一会话（停姿出生 + 实验节点周期 20 s）
  在 0.368 s 给出 `first_goal`，随后 9.424 / 19.024 / 28.208 s 三次 `path_age` 重规划
  （rev 1→2→3→4，`/agc/ground/path` stamp 递增），前两次提交前真值均速
  0.086 / 0.070 m/s、里程计 max|v| 0.076 m/s（真实近静止），第三次为减速滑行末端
  （提交瞬间 odom v=0.011 m/s，如实记录不当静止样本）。相邻提交间隔 9.06/9.60/9.18 s
  与 `max_path_age_s=9` 吻合。第一次 `path_age` 时车已离原停姿 6.76 m。
  该会话 4/4 提交成功、自行越门 0（y∈[4.771,5.002]）、到位、接触 0。
- **同一停车位姿上的在线重规划并继续执行**（run `…-094944-fded`）：消费者（`path.enabled:=true`，
  QoS VOLATILE）推迟到 rev1 落地后才启动，因此收不到 rev1；规划节点在**原停姿**上于 4.540 s
  以 `periodic` 提交 rev2（rev 2、Path stamp 4.536 > rev1 的 0.368、135 点 / 30.922 m），
  提交瞬间真值与停姿差 8.0e-9 m / 1.3e-15 rad、里程计 v=0，前 2 s 窗口真值位移 3.5e-11 m。
  消费者首条 G2 通过恰在 rev2 提交时刻，4.552 s 才首次发出非零命令（原地对准），8.98 s 开始位移；
  rev 2 的锚点拼接被接受。真值在墙列处 y∈[4.795,4.901]（门 0 带），35.8 s 触发 `goal_reached`、接触 0，9/9 提交成功。
  到位按探针实时真值的 0.30 m 判据判断，最后一个持久化采样的终点距离为 0.380 m。
  同 run 的周期 20 s 会话在**同一停姿**取到 `path_age` 版本（9.544 s / rev2 / 135 点），
  但驶离后 7 次 `search_exhausted`（`GUI fixture cannot guide the requested gate`）150 s 超时，
  原样保留为失败样本。独立复放定位到停姿 `(24.16527, 5.09253, -0.27435 rad)` 落在第 48 列、第 10 行，
  二维引导用该格中心的零航向足迹建掩码，起始格被标为关闭。两扇门的引导均在起始格检查返回，未进入 SE(2) 搜索。
  此停姿是 run `…-115610-8632` 的停姿 A。起始格修复后，在线 rev 2 提交门 0（104 点 / 24.532 m），真值越门 0 带并到位。
  主会话判据 17/17 PASS。
- **另一停车位姿触发动力学拒绝**：原始出生、周期 20 s 的会话在 9.396 s 提交 rev 2，
  18.6 s 滑行时首次 `dynamics_infeasible`，停在 `(20.97816, 13.21006, -0.52934 rad)` 后
  6 次重试均以 176 次扩展得到相同拒绝。rev 2 保持原戳，消费端因过期保持零速，150 s 超时。
  同栅格的独立回放中，两次门 0 搜索都产生了穿门候选。第一次常规平滑后角加速度
  2.08747 rad/s² 超限。第二次原始候选近目标处 `(42.97, 12.01)` 的曲率峰值为 3.70324 m⁻¹，
  常规平滑改为在起步附近 `(21.46, 12.63)` 以 1.33249 m⁻¹ 超限，缩窗后角加速度仍为
  2.06145 rad/s²。候选在优化和提交前被拦截。同位姿的门 1 路径长 36.945 m，独立复核通过。
  固定门号实验只尝试指定门。见该 run 的 `metrics/replay_stall_B_guided.json` 和失败腿原始日志。 **在线回退门 1 已 GUI 复核**（run `…-115610-8632`）：同一次请求门 0 `dynamics_infeasible`（曲率 1.33249，扩展 176）→ 门 1 提交（170 点 / 36.945 m，扩展 83，请求 259），真值越门 1 带（y∈[25.065,25.186]）并到位。
- 安全层采用 `enforce=false`，记录中的 `enforced` 恒为 0。地面观察臂的同拍线速度输出与输入在两次成功重跑均逐值一致。任务使用独立起世界和出生就绪门，`reset_failure_rate` 的服务复位试次分母为 0。`shield_infeasible_rate` 的正式 episode 统计在本地面实验中缺测。
- **重规划整次失败不发布、不刷新旧戳**（run `…-163838-721f`）：三条真实 GUI 会话各在成功提交之后（legF 0.348 s / legF2 0.372 s / legF3 4.808 s）由**受控目标切换**触发整次失败的重规划——F/F2 两门候选都在 braking-horizon 复核被拒（`validation_failed`，扩展 268/269），F3 首次门引导即 `search_exhausted`（`GUI fixture cannot guide gate 0`，守卫生效）。失败请求窗口内路径事件 0 新增（1/1、1/1、2/2），最终 `Path.header.stamp` 与基线逐值相同，规划节点 `path_revision` 恒为 1/1/2；安全层 `enforce=false`、`v_raw==v_out` 611/613/710 全等，接触 0。判据 15/15 全部 pass，见该 run 的 `metrics/gui_request_failure_summary.json`。legG（切换过早仍可解）与探针 `UnboundLocalError` 样本原样保留。
- **在线跨门回退 GUI 复核通过**（run `…-115610-8632`）：停姿 A/B 各一次真实 GUI 会话。两组都先 rev1，消费者在 rev1 落地 1 s 后启动（VOLATILE 收不到 rev1），并在停姿近零速时由 4 s 周期重规划提交 rev2；A 的 rev2 走门 0（rev 2，104 点 / 24.532 m），B 的 rev2 同一次请求内门 0 `dynamics_infeasible` → 门 1（rev 2，170 点 / 36.945 m，扩展 259）；真值分别在 5.44 s / 18.82 s 越门 0 / 门 1 带，22.84 s / 34.25 s 到位，接触 0。两腿请求与路径一一对应（6/6、9/9），安全层 `enforce=false` 且 `v_raw==v_out` 逐条 564/564、792/792。该 run 另发现并修复了 rev2 锚点落在 section 列格心时的空引导段错误，`channel_gui_planner` sha 由 `235ee24d…` 变为 `2d3970…`（离线 `planner_replay` 未变，重放数值与 `offline_regressions.json` 一致）；残余问题：门选择不锁存（同夹具 headless 预检曾在 rev3 改走门 0），见该 run 的 `metrics/rebuild_identity.json` 与 README。
## 保留理由

回答"GUI 整链在哪一层卡住"这一可复用问题：它把**场景派生正确性**（已通过）与
**算法能力缺口**（在线无引导搜不出双门路径）分开，避免把后者误记成"仿真跑不了"或
"GUI 不可用"；后续 `channel_gui_planner` 出现后，同一脚本可直接重跑两条腿做对照。

## 相关决策

[ADR-0048](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top)（规划引擎与失败语义）、
[ADR-0057](../../docs/adr/0057-ground-replan-budget-and-lifetime.md#top)（端到端预算与提交门）、
[ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#top)（`enforce=false` 观察臂）、
[ADR-0020](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#top)（GUI 取证与唯一执行口）、
[ADR-0052](../../docs/adr/0052-script-single-tree-and-base-lib.md#top)（脚本纪律）、
[ADR-0059](../../docs/adr/0059-codex-dsh-handoff.md#top)（交接）。

## run 表

| run_id | 内容 | 结论指向 |
|---|---|---|
| `20261125-double-channel-gui-tracking-212500-7d8f` | 世界派生 + 场景核查 + GUI 取证 + 整链实跑（leg 0，固定二进制） | `metrics/scene_check.json`、`metrics/online_chain.json`、`metrics/offline_compare.json`、`metrics/online_offline_parity.json`、`figures/scene.png` |
| `20261125-double-channel-gui-tracking-215543-8a60` | 门引导节点 `experiment.gate` 0/1 的四次独立 GUI 运行，保留门 0 超时的首跑 | `metrics/leg_metrics.json`、`metrics/timelines.json`、`metrics/offline_compare.json`、`figures/trajectory_leg0_rerun.png`、`figures/trajectory_leg1_rerun.png`、`figures/leg1_gate.png` |
| `20261125-double-channel-gui-tracking-232000-8a61` | 门 0 停车位姿**离线恢复复验** + 一项专门 GUI 用例（仅因新增地图阻挡触发 `map_blocked_changed` 并提交 rev 2） | `metrics/offline_gate0_recovery.json`、`metrics/map_trigger_evidence.json`、`metrics/recovery_and_trigger_metrics.json`、`figures/map_trigger_paths.png`、`figures/leg0_preinject.png`、`figures/leg0_mapcommit.png` |
| `20261126-double-channel-gui-tracking-091508-fd5c` | 门 0 停姿出生整链（生产周期 / 周期 20 s 两种）+ 原始出生生产配置对照 + 保留的停姿卡死失败样本 | `metrics/parked_replan_evidence.json`、`metrics/leg_metrics.json`、`metrics/replay_stall_B_guided.json`、`metrics/validate_parked_ref_gate0.json`、`figures/trajectory_leg0_parked_age.png` |
| `20261126-double-channel-gui-tracking-094944-fded` | 原停姿在线提交 rev 2 后跟踪越门到位，保留周期 20 s 的失败试次 | `metrics/parked_online_replan_evidence.json`、`log/leg0_parked/frames_gui/leg0_gate.png`、`figures/trajectory_leg0_parked.png` |
| `20261126-double-channel-gui-tracking-20261126-115610-8632` | 两组停姿 GUI 整链：A 在线重规划走门 0 到位；B 同一次请求门 0 动力学拒绝 → 门 1 提交并越门到位；含修前段错误与网络停滞失败样本 | `metrics/gui_gate_fallback_evidence.json`、`metrics/gui_evidence_legA.json` / `legB.json`、`metrics/rebuild_identity.json`、`figures/legA_gate.png`、`figures/legB_gate.png` |
| `20261126-double-channel-gui-tracking-20261126-163838-721f` | 三条真实 GUI 会话：先成功提交 (rev1，legF3 另有 rev2)，随后受控目标切换触发**整次失败**的重规划（两门候选均被拒 / 无门引导），失败请求 0 新增路径、旧 `Path.header.stamp` 与 `path_revision` 不刷新；保留 legG 与探针 bug 两个非验收样本 | `metrics/gui_request_failure_summary.json`、`metrics/gui_request_failure_evidence_legF.json` / `legF2` / `legF3`、`metrics/offline_replay_check.json`、`figures/legF3_leg0_goalswitch.png` |

## 入口

```bash
RUN=experiments/double-channel-gui-tracking/20261125-double-channel-gui-tracking-212500-7d8f
# 1) 派生临时地图与世界（只读固定栅格；不改生产地图/SDF）
source /opt/ros/jazzy/setup.bash && source install/local_setup.bash
python3 $RUN/config/derive_world.py $RUN/config/world
# 2) 场景核查（YAML 尺寸 / 门宽 / 出生净空 / collision=visual）
python3 $RUN/config/scene_check.py $RUN
# 3) GUI 取证（真实帧，取不到即失败）
bash $RUN/config/gui_evidence.sh $RUN scene
# 4) 离线对照（同栅格三组）
python3 $RUN/config/offline_compare.py $RUN
# 5) 整链单腿（固定二进制，无门引导——上一 run 的阻塞对照）
python3 $RUN/config/cleanup.py
bash $RUN/config/run_leg.sh $RUN $RUN/log/leg0 0 \
  /home/chen/AGC/install/agc_ground/lib/agc_ground/hybrid_astar_se2_planner
```

**正式两腿**（门引导节点，每腿一次独立 GUI 会话）：

```bash
RUN=experiments/double-channel-gui-tracking/20261125-double-channel-gui-tracking-215543-8a60
source /opt/ros/jazzy/setup.bash && source install/local_setup.bash
python3 $RUN/config/derive_world.py $RUN/config/world
python3 $RUN/config/scene_check.py $RUN
bash $RUN/config/run_leg.sh $RUN $RUN/log/leg0 0 build/agc_ground/channel_gui_planner
bash $RUN/config/run_leg.sh $RUN $RUN/log/leg1 1 build/agc_ground/channel_gui_planner
python3 $RUN/config/metrics.py $RUN leg0_rerun leg1_rerun
python3 $RUN/config/plot_legs.py $RUN leg0_rerun leg1_rerun
```

**门 0 离线恢复 + 地图触发 GUI 用例**（run `…-232000-8a61`，单次会话）：

```bash
RUN=experiments/double-channel-gui-tracking/20261125-double-channel-gui-tracking-232000-8a61
source /opt/ros/jazzy/setup.bash && source install/local_setup.bash
python3 $RUN/config/offline_gate0_recovery.py $RUN          # 停车位姿 guided + 独立复核
python3 $RUN/config/cleanup.py
bash $RUN/config/run_leg.sh $RUN $RUN/log/leg0_map 0 build/agc_ground/channel_gui_planner 20.0
python3 $RUN/config/metrics.py $RUN leg0_map
python3 $RUN/config/map_trigger_evidence.py $RUN leg0_map    # 17 项判据
python3 $RUN/config/plot_map_trigger.py $RUN leg0_map
python3 $RUN/config/identity.py $RUN && python3 $RUN/config/archive_verify.py $RUN
```

> 第 5 个参数是**只给实验节点**的 `replan_period_s`（本用例设 20 s 以隔离时序）；
> 其余生产契约（`max_path_age_s=9`、`plan_budget_s=3.6`、`rate_hz=5`）沿用。

**门 0 停姿在线恢复整链**（run `…-091508-fd5c`，四次独立 GUI 会话）：

```bash
RUN=experiments/double-channel-gui-tracking/20261126-double-channel-gui-tracking-091508-fd5c
source /opt/ros/jazzy/setup.bash && source install/local_setup.bash
python3 $RUN/config/scene_check.py $RUN && python3 $RUN/config/derive_world.py $RUN/config/world
python3 $RUN/config/cleanup.py
# 停姿出生 · 生产周期
bash $RUN/config/run_leg.sh $RUN $RUN/log/leg0_parked 0 build/agc_ground/channel_gui_planner "" config/legs_parked.json
# 停姿出生 · 周期 20 s（同会话内 first_goal + 3 次 path_age）—— 主证据
bash $RUN/config/run_leg.sh $RUN $RUN/log/leg0_parked_age 0 build/agc_ground/channel_gui_planner 20.0 config/legs_parked.json
# 原始出生 · 生产周期（对照）
bash $RUN/config/run_leg.sh $RUN $RUN/log/leg0_prod 0 build/agc_ground/channel_gui_planner "" config/legs_orig.json
python3 $RUN/config/metrics.py $RUN leg0_parked leg0_parked_age leg0_prod leg0_orig_age_run1
python3 $RUN/config/parked_replan_evidence.py $RUN
python3 $RUN/config/plot_legs.py $RUN leg0_parked leg0_parked_age leg0_prod leg0_orig_age_run1
python3 $RUN/config/make_manifest.py $RUN && python3 $RUN/config/archive_verify.py $RUN
```

> 第 5 个参数只改实验节点 `replan_period_s`；第 6 个参数选 legs 文件
> （停姿出生 `config/legs_parked.json` / 原始出生 `config/legs_orig.json`）。
> 其余生产契约沿用。失败样本 `log/leg0_orig_age_run1` 由第 4 个命令的
> `legs_orig.json` + 周期 20 s 复现。

> 前提（环境层，非算法）：`leg_driver.py` 已注入
> `__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json`
> 并改用生产 `config/bridge.yaml`。前者不注入则 `/agc/ground/scan` 无帧、车恒零速；
> 后者是上一轮扫描永不到达 ROS 的原因。

## 边界

- run `…-212500-7d8f` **未**取得越门到达证据（规划器零发布）；该缺口已由 run
  `…-215543-8a60` 补齐：两门各一条腿越门并到位。
- 正式运行得到门 0 的一次成功和一次超时，门 1 的两次成功。真值以 10 Hz 保存在 `leg.json`。成功判据来自探针在 0.30 m 内结束的事件，表内最后一个固定间隔样本可早于该事件。
- 输入栅格由实验侧按固定栅格文件**逐值原样**发布（不是感知重建），这一点是本 run 的输入身份。
- run `…-232000-8a61` 的 GUI 用例在提交后 3 s 收尾（`stop_reason=map_trigger_committed`），
  **未**跑到过门/到位；它只回答「地图变化能否独立触发一次重规划并提交新版本路径」。
- 该 run 的注入块位于 50×30 m 世界边缘（x∈[46,48], y∈[27,29]），默认 GUI 视角不显示该角，
  因此 GUI 帧看不到注入块；注入证据是规划器侧字段（新签名 + 新地图戳 + 16 格前后值）。
- 不推广到其它地图/场景；不做跨场景比较。
