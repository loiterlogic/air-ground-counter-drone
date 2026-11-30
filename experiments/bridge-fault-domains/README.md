<a id="top"></a>
# 感知容器故障域 A/B

## 问题和范围

杀掉完整 `main.launch.py` 的感知容器后，独立控制桥能否保住 ROS 仿真时钟和地面里程计？实际地面安全输出是否出现非零→零，首先归因于哪条门控？参照 [ADR-0020](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#top)、[地面安全层](../../docs/adr/0045-ground-safety-layer-self-owned.md#top)、[双源降级预检](../dual-source-degrade-preflight/README.md#top) 和 [性能基线](../perf-baseline/README.md#top)。本试验是 **full/PX4/Gazebo headless 诊断，不是 GUI 验收**；没有把 `lightweight`、假传感器或仅仅启动了进程算作 full。

## 冻结预设与运行

[预设](presets.json) 固定两臂 `full`、`entities=all`、`custom/yard`、seed 0、目标 static、`rl`、安全层执行、`eval_headless`。A 不传 split 参数，B 仅增 `split_control_bridge:=true`；运行身份、私有路径、隔离分区各自唯一。每臂冷启动、串行；探针只订阅，不发布控制命令。启动任务走既有 `/agc/task/start` 和 repo full-ready gates。

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 -B experiments/bridge-fault-domains/run.py full-headless baseline
python3 -B experiments/bridge-fault-domains/run.py full-headless split
# 只观察、停止前不注入：任一命令加 --no-fault
# 离线重算：python3 -B experiments/bridge-fault-domains/probe.py RUN/metrics --summarize
# 归档：python3 -B scripts/tools/evidence_archive.py --campaign bridge-fault-domains --run-id RUN_ID
```

须由使用者预先提供与源对应的安装产物；脚本不编译。Runner 使用 repo worker namespace 实现，确认仅有私网回环、独立 mount/private `/tmp` 和 DDS `/dev/shm`，采用私网 FastDDS Discovery Server、ROS domain 0 及唯一 `GZ_PARTITION`。PX4 使用私有运行根，进程私有挂载内 PX4 工具链目录和 install 设只读。注入时严格匹配本轮日志中唯一启动过的 `agc_perception_container` 可执行文件及节点重映射，核对直接 PPID、SID/PGID、启动时间、网络和挂载命名空间、运行随机令牌、DDS 域和 GZ 分区；取得并复验 pidfd 后只向该 PID 发送 SIGKILL。信号 syscall 时间、PID 退出、身份凭据均落盘；私有 launch session 清理与实验故障分开记账。

## 判据

- **前态门槛：**连续 8 秒探针判定健康，含 clock、raw odom、适配 odom、原子 odom state、scan、cloud、depth 的有效正戳递增，以及新鲜的有效导航图和执行态安全诊断。优先等真实安全 cmd 非零，250 秒截止时若链仍健康但无正前态，只做拓扑故障观测；若基本健康未达标，不打故障，不判通过。
- **正前态／归零：**故障前最后两条 `/agc/ground/cmd_vel` 在 500 ms 内真实非零、末条距故障 ≤150 ms；故障后要收到六轴有限且均在 `1e-4` 量级内的实际零 cmd，后续不能出现无效或非零。仅零诊断、cmd 不再发布、或启动以来始终为零，都不能证明「非零→零」。这是 ROS 安全层输出，不是 Gazebo 已物理停车；真实测量的速度字段另留在 odom 样本。
- **时钟与 odom：**初始正戳或有消息不够；故障后 10 秒末段 2 秒内至少三次正进展、末条距采集结束 ≤1 秒、无时间回退；适配 odom 校验 `agc_world` / `car/base_link`、有限位姿/速度及四元数，原子状态另核对 schema/epoch/valid；raw odom 只校验仿真桥输出自身的非空 frame 和数值，不当作适配器真值源。ROS `/clock` 停与 Gazebo `/world/agc_world/stats` 的模拟时间/迭代停分开判，后者通过独立 GZ Transport 订阅。
- **地图、scan 与更早门控：**跟踪导航图 valid 与时间戳、原始 2D scan 及独立 LiDAR cloud 是否停止递增，观察真实安全状态 `MAP_STALE`/`MAP_INVALID`/`MAP_MISSING`、`lidar_stale`、`lidar_or_source_status_missing`、`clock_progress_timeout` 和 `command_progress_timeout`。2D scan 断流不等于安全节点直接用了 scan；它用 cloud 和 navigation map。地图诊断晚于首条零 cmd、时钟停或更早门控时不把最初归零归因于地图；只有首条零 cmd 与地图诊断同 stamp 且在 100 ms 内成对观测时，才作为地图归零的强证据。
- **健康态指标：**相同采集器的健康前窗内按 topic 给 p50/p95/n：`latest(/clock) − header.stamp`（仿真时间、有量化和不同话题投递顺序误差，保留负值数）、探针回调单调墙钟到达间隔（含 DDS/执行器/负载，不是跨节点、感知端到端或传输绝对时延）。high-bandwidth 仅采 header/形状，不保存图像或点云载荷，但多一个 DDS 外部订阅者可能改负载；绝对指标不能与无订阅者档直接类比。单对 A/B 不求显著性，不声称「无性能回归」。

## 实测

| full/headless | A 默认共址 | B 独立控制桥 |
|---|---|---|
| 运行 / 判据结果 | [A 指标](20261130-baseline-203530-599c/metrics/summary.json) · [launch](20261130-baseline-203530-599c/log/launch.log#L807-L810) | [B 指标](20261130-split-203344-c765/metrics/summary.json) · [launch](20261130-split-203344-c765/log/launch.log#L842-L852) |
| 实验故障（不是清理） | 仅感知 PID `394753`，[归属凭据](20261130-baseline-203530-599c/config/fault_ownership.json) | 仅感知 PID `392232`，[归属凭据](20261130-split-203344-c765/config/fault_ownership.json) |
| 故障后约 10 s ROS 观测 | `/clock`、raw odom、适配 odom、原子 odom state 均 **0 条** | `/clock` **2506 条 / +10.020 sim s**；raw odom **278 条 / +9.972 sim s**；适配 odom、原子 odom state 各 **301 条 / +9.996 sim s**，均有效，`odom_valid` 301/301 真 |
| 同窗独立 GZ Transport | [32 条](20261130-baseline-203530-599c/metrics/gazebo.jsonl)，首末 **+9.584 sim s / +2396 迭代** | [32 条](20261130-split-203344-c765/metrics/gazebo.jsonl)，首末 **+9.576 sim s / +2394 迭代** |
| 导航图 / 2D scan / cloud / depth | 各 0 条；ROS 时钟停，未见 map stale 专门诊断 | 各 0 条；`lidar_stale` 最迟于 **+264.65 ms** 连同限速诊断可见；执行 `MAP_STALE` **+1864.94 ms**（地图 age 2.052 sim s；164 条） |
| 实际安全 cmd 由非零→零 | **已验证**：故障前末条 `v=1.26314, w=-0.07608`；**+314.65 ms** 六轴归零，与原始命令进展超时诊断同戳；**+364.93 ms** 才见 `CLOCK_ANOMALY/clock_progress_timeout` | **已验证**：故障前同样 `v=1.26314, w=-0.07608`；故障后先限到 `0.8 m/s`，**+312.48 ms** 六轴归零，与 `STOP_COLLISION/unknown ratio=1.000` 同戳；该拍 `lidar_stale=true`、raw `v=1.49894`、map age 0.5 sim s |

**结论：**A 停的是 ROS 桥接时钟，不是 Gazebo。B 隔离了 `/clock` 和两条 odom 数据路径，但并未保住地图和激光感知。B 的首个安全零输出不是 `MAP_STALE` 引起；证据也不支持把首个停车单独归因于 2D scan。两个臂只证明实际安全 cmd 的非零→零，不宣称物理车速已在同一时刻归零。

### 健康态同窗 p50/p95（ms）

取每臂故障前最后 **8 墙钟秒**，[A 同窗](20261130-baseline-203530-599c/metrics/healthy_last_8s.json) · [B 同窗](20261130-split-203344-c765/metrics/healthy_last_8s.json)。两臂样本数相同；每窗间隔分母为样本数减 1。

| Topic | 样本数/臂 | 仿真 stamp age A → B | 墙钟回调间隔 A → B |
|---|---:|---|---|
| raw odom | 222 | 0/0 → 0/0 | 36.01/38.31 → 35.99/37.08 |
| 适配 odom | 240 | 24/32 → 20/28 | 33.34/33.91 → 33.33/34.31 |
| 原子 odom state | 240 | 24/32 → 20/28 | 33.33/34.98 → 33.32/35.97 |
| 2D scan | 80 | 12/12 → 12/12 | 100.34/103.33 → 100.33/104.19 |
| LiDAR cloud | 80 | 12/12 → 12/12 | 100.67/104.14 → 100.83/105.14 |
| 下视 depth | 48 | 16/24 → 24/32 | 167.33/173.92 → 167.18/173.62 |

A raw odom 有 5 个负 age、B 为 0；`/clock` 回调间隔 p50/p95 A **4.00/4.22 ms**、B **4.00/4.28 ms**（每臂 2000 条时钟）。深度 age p50/p95 均多 8 ms，适配 odom 都少 4 ms，但差值只有约 1–2 个时钟量化步；窗口在任务中不同仿真时刻，单次观测不能定性能优劣。未做规模缩减消融或独立发送时钟配对；墙钟到达间隔可复算，不称端到端延迟。

### 复核与保留

- [A 生效参数](20261130-baseline-203530-599c/config/params_applied.yaml) 与 [B 生效参数](20261130-split-203344-c765/config/params_applied.yaml) 结构化比较仅 logger 验收标签不同；场景元数据另有预期拓扑标签和私有运行路径不同。两臂 runtime 库清单及所记录启动代码、仿真工具链和世界 SHA 相同；探针和预设哈希相同。两臂均起双 PX4、真实 LiDAR 与深度链、实际任务进入 `GROUND_APPROACH`。
- [初次排练](20261130-baseline-203137-ffd5/log/task_start.log) 的辅助脚本 import 失败，未注入，排除于 A/B。正式 B 数据采完后 launch 清理留下一个私网 discovery server；[另行核验并清理](20261130-split-203344-c765/metrics/cleanup_followup.json)，正式 A 使用修正后的回收扫描，[无幸存者](20261130-baseline-203530-599c/metrics/runner.json)。两次故障注入都只杀了各自的 perception pidfd。
- 本机不可变证据档：[A](../_archive/bridge-fault-domains/20261130-baseline-203530-599c.tar) · [B](../_archive/bridge-fault-domains/20261130-split-203344-c765.tar)。归档包括原始逐条采样、启动日志、哈希、参数和取证入口。全新工作树先取得 A 档及其 SHA-256 侧车，在临时目录解开，把其中 `RUN/config/entrypoint/` 的 `run.py`、`probe.py`、`presets.json` 三份文件复制到本 campaign 根目录，再执行上述命令。A 的入口是修正后的可重现版，B 的原始运行脚本哈希另见运行指纹（差异只影响观察结束后的清理）。保留理由：生产拓扑调整的直接故障域证据和未承诺 GUI/性能的边界。
