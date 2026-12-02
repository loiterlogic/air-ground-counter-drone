<a id="top"></a>
# uXRCE 启动可复现性：预热、错峰与种子协议

> **结论**：启动依赖由可观测事实承载：宿主作用域托管与按归属清场、就绪门驱动错峰、可选预热；种子协议可追溯但不等同整链确定性。

## Status

accepted（2026-11-02）

## 背景

整链 `backend:=full` 反复被同一类 infra 挡住：own PX4 报
`ERROR [uxrce_dds_client] create entities failed: participant: 255`，此后**无任何**
`created rt/fmu/out/... data writer` → 无 `/agc/air/odom` → 不 arm → `air_hover_timeout` →
`INFRA_FAILURE`。

根因分两层，且都在**环境 / 引擎侧**、不在本项目配置：

1. PX4 侧 `uxrce_dds_client.cpp` 用 `uxr_run_session_until_all_status(&session, 1000, ...)` 等
   participant 创建，预算**硬编码 1000 ms**，失败即 `return`（不建 pubs、不重试）。
2. agent 侧 `establish_session → participant created` 的耗时**随图负载长尾**：最小链 10 次冷启动中位数
   80.6 ms，10 个 ROS 节点 75 ms，**20 个节点复现 4.86 s**；失败整链实测 1.28–3.09 s。慢的是
   **agent 侧 DDS participant 创建**（`create_client → establish_session` 恒 < 0.05 s），不是 XRCE 会话；
   同一 agent 的**首个 participant 最慢**。

另有一层**环境残留**：上一批 run 被外部终止（网络中断 / 工具宿主只杀 leader）后逃逸的孤儿进程
（`ros_gz_bridge` / `parameter_bridge` / `set_pose_bridge` / `static_transform_publisher`）占 DDS 与
`/dev/shm`，实测 6 个孤儿存活 2.5–3.3 h。它们的本体在 `/opt/ros/jazzy/lib/...`、命令行**不含**
`install/agc_` 字样，早先的清场模式漏掉了它们。

另一条与启动相关的整链故障是**时间源分裂**：uXRCE-DDS 桥默认启用桥时间同步（`UXRCE_DDS_SYNCT` 缺省
1），与仿真 `/clock` 打架时把 PX4 时间戳映射到错误纪元，下游 `rclcpp::Time(stamp)` 构造即抛
`cannot store a negative time point`，节点崩溃。

## 决策

<a id="scope"></a>
### (a) 适用范围
本篇只覆盖**启动可复现性**：进程清场、PX4 启动错峰、可选 warmup、空中就绪门、seed 派生与注入。
它**不**改变估计 odom 契约、**不**替代正式测量门、**不**宣称整链确定性。per-instance seed 派生
只适用于full 组合；standalone `air_bringup.launch.py` 直传其单实例 seed，不经该协议；直接跑
PX4 而不设变量时用其文档化兜底。上述范围澄清**不**要求改 standalone 代码。

<a id="evidence"></a>
### (b) 证据版本归属：有材料才升档

种子协议的版本状态分四档，**缺材料不得强标**：`verified_pre_seed_protocol`（有源码 / 二进制快照能证明旧实现）、
`seed_protocol_not_attested`（只有历史叙述）、`seed_protocol_candidate_unvalidated`（当前工作区）、
`seed_protocol_v1_attested`（下列材料齐备且实测核对通过）。

升到 `seed_protocol_v1_attested` 须同时保存：主仓 HEAD + tracked diff + 相关 untracked 内容 / 哈希、配置与
安装后实际执行文件指纹、PX4 上游 HEAD / 子模块 / 完整 dirty 清单、补丁、源码及二进制哈希，且运行 manifest
与 own / target 的 GPS seed 日志一致。历史结论**保留原件、原 gate 与原 verdict**，只加版本归属、不回写历史
manifest。**种子噪声流可追溯 ≠ 整链确定性**：seed 内调度 / 执行重复仍是实验设计的一部分，不能删除重复后
称为完全复现。运行产物另记实装 dpkg 与 Python 依赖版本指纹；指纹匹配只证明版本清单一致，不替代实际二进制与 seed 日志核对。

<a id="process-ownership"></a>
### (c) 作用域托管与按归属清场

- 用轻量试运行确认 cgroup v2 用户 scope 可用；scope 在宿主侧建立，包住 `unshare` 及其后代，而不是在 user namespace 内请求宿主 systemd。演示与 episode runner 共用此边界；继承外层 scope 的子运行只回收自身已验证的进程组，整个 scope 由外层所有者回收。进程即使另建进程组仍留在该 scope。显式请求资源护栏时，不允许因 scope 不可用而无预算启动。
- 启动前若无可用 scope 且未请求资源护栏，则降级为登记的进程组，并按工作区、运行和 worker 核对归属；容器内另受 PID 命名空间约束。若本次已登记 scope，停止须核对该 scope 的身份；身份不明则报告回收未确认，不改用宽泛清场。批跑预清场跳过已托管在 AGC scope 内的进程；只处理工作区、worker 与网络命名空间均匹配的残留。进程名称、命令行子串、DDS 端口和共享内存段数均不是归属证明。正常停止先给进程退出和落盘的机会，再强制终止所属残留。
- 正常回收优先向通过归属核验的 `ros2 launch` 发送停止信号。Launch 在向飞控子进程分发信号前，通过原生 Gazebo Transport 请求暂停本世界，有界等待 `WorldStatistics.paused` 确认。暂停失败记入日志，进程回收仍继续。这样 Gazebo 的退出延迟时段不会继续演算已失去 PX4 控制的无人机。
- 不自动删除宿主 `/dev/shm/fastrtps_*`，不因子进程失效而在同次运行中重启 PX4、桥或整个 launch。另起一次、单独留证的基础设施重试不算原地重启。

### (d) PX4 错峰（已降级为可选下限）
两个 uXRCE participant 不得**并发创建**。现行手段是就绪门（[ADR-0038](0038-startup-readiness-gates.md#top)）：己方 PX4 等 `/agc/sim/entities_ready`，目标机 PX4 等己方 `/agc/air/odom` 新鲜。launch 参数 `own_px4_delay_s` / `target_px4_delay_s` 默认 **0**，设非零只为极端负载回退。

> **现行手段是就绪门，不是固定错峰**（[ADR-0038](0038-startup-readiness-gates.md#top)）：约束不变（两个 uXRCE
> 参与者不得并发创建），但「等前者真的开始发数据」比「错开 10 秒」准确——己方 PX4 等 `/agc/sim/entities_ready`，
> 目标机 PX4 等己方 `/agc/air/odom` 新鲜。两个延时参数默认值改为 **0**，降级为可选下限；`air_lifecycle_prewarm`
> 同样降级为可选优化，不再是 `lifecycle_manager` 的启动前提。

### (e) 可选 sacrificial SIH warmup（默认关闭）
`main.launch.py` 保留一个**不参与任务**的 SIH PX4 warmup（`-i 3`、`PX4_SIMULATOR=sihsim`、
`PX4_SIM_MODEL=none`、绑 `agent0_port`；t=5 s / `timeout 6.5`），但默认 `px4_warmup=false`。
A/B：warmup 组 own 640.7–752.1 ms / target 757.4–772.5 ms；no-warmup 组 own 694.0–703.5 ms /
target 742.1–750.4 ms ⇒ **25/35 错峰后 warmup 没有额外收益**，故不设为默认，保留给极端负载 / 回退。
warmup 自身允许 `create entities failed`，不计入 infra / mission。

### (f) 空中就绪门（必须）
own PX4 延后后，runner 若仍以地面门调用 start，`task_manager` 会在空中 lifecycle 就绪前调
`air/reset_phase` → `service unavailable` → 状态保持 IDLE。`episode_runner.wait_ready` 对
`backend=full` 增加 **`/agc/air/odom` 新鲜门**（`AIR_FRESH_S=1.0`）——**可观测就绪信号**，不是固定
sleep。

### (g) runner 级 infra 重试（二级保险，不再是主要手段）
判据唯一来源 = `agc_rl.termination.classify_episode_outcome` 的 `classification`：
`infra`（`INFRA_FAILURE` / 未达终态的墙钟截断）→ 按上限**重跑**该 (arm, seed)；`mission`
（含 `MISSION_FAILED(TIMEOUT)`，超时属**任务终态**）→ **一律不重试**。实现：
`episode_runner.run_episode_with_infra_retry`（`infra_retries=0` = 关闭、既有行为不变）+
`w7b_arms_runner --infra-retries`（缺省 3）。证据纪律：每次尝试**各留产物**—— 首试沿用原 `log_tag`，
第 k 次重试追加 `.r<k>` 后缀，逐次 `run_id` / 终态 / 原因记入 `infra_attempts`；上报结果 = **最后一次
尝试**。两臂施加**同一**协议 ⇒ 不构成自变量差异。预注册 `keep_all_failures_and_infra` 不变：重试耗尽
的 infra **仍计入分母**（primary DV 记失败），阈值 / 样本量 / 自变量均未改，infra 率与重试次数须在
报告中如实报出、**不得**被读作臂效应。

### (h) 种子协议（full-chain）
`seed` 是**实验主种子**。`composition.py` 以 `agc-px4-sim-seed-v1` 为每个 PX4 进程派生一个
uint32 seed：实例 0 = own、实例 1 = target、实例 3 = 可选 warmup；派生值经 `AGC_PX4_SIM_SEED` 传入
并记入 run manifest 的 `effective_params.seed_protocol`。`sensor_gps_sim` 改用模块私有 xorshift32 +
Box-Muller 流，**不用** libc 的进程全局 `rand`：变量未设 = 确定性 standalone 种子，值非法则**拒绝模块
启动**；GPS 噪声模型与其配置幅度不变。同一主种子经显式 `perception_bringup` launch 参数传给
`air_perception`，**只有** `air_perception` 收该参数（无关节点不得收到未声明参数）。
（`air_perception` 已退役，该 seed 通道不存在；主种子仍经 `scenario_reset.spawn_seed` / `run_logger.seed` 两个强类型 `int` 参数进入整链。）

### (i) 时间源加固：仿真唯一时间源 + 生产者侧校验
三层处置（**生产者修复为主，消费端只做纵深防御**）：

- **仿真唯一时间源**：`UXRCE_DDS_SYNCT: 0` 纳入 `src/agc_task/config/px4_failsafe_lock.yaml` **单一
  真源**，由 `scripts/tools/lock_px4_failsafe_params.sh` 注入 SITL 启动参数文件
  （`param set UXRCE_DDS_SYNCT 0`）；各 ROS 节点一律 `use_sim_time=true` 走 `/clock`。依据 PX4 官方
  文档「桥时间同步在仿真中应禁用」—— 仿真里时钟真源只能是 `/clock`，不能让桥再引入第二个。
- **生产者侧加固**：`Px4TimeMapper` 新增 `reset`；`observe` 中**偏移跳变 > 0.1 s 即重锚**（不再
  EMA 混合，避免旧偏移把新纪元拉回错误区间）。`px4_adapter.cpp` 对映射结果做合理性校验—— 须**非负**
  且与 `now` 偏差 ≤ `stamp_max_skew_s`（单一真源 `src/agc_air/config/air.yaml`，默认 **5.0 s**）；
  超界即**拒发该帧 + 一次性如实告警 + 重锚**，**不静默替换时间戳**。EKF `reset_counter` 变化同样触发
  重锚（局部原点 / 姿态跳变时世界坐标须重新标定）。
- **消费端不替代生产者**：消费侧对入站 `Header.stamp` 可加守卫（拒收 + 一次告警），只防崩溃、**不是根因
  修复**——时间戳正确性的责任仍在生产者侧。

**未决（如实登记）**：观测链仍间歇（`standoff_follower` 目标过期冻结），疑为机体固连前视偏航丢目标；该现象
属研究问题，见 [ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)。PX4 四元数字段序 `[w,x,y,z]`
见 [ADR-0038](0038-startup-readiness-gates.md#lifecycle-rebuild)，本篇不重复。

### (j) 保存与提交边界
主仓保存**小补丁**、`toolchain/README.md` 保存**唯一 pin 清单**、外部 PX4 工作树继续忽略。补丁必须
能从清单基准还原（不能只保存本机绝对路径）；校验须覆盖补丁 sha256、应用后源内容、全部意外
dirty/untracked 改动及子模块状态，**不放行**额外未登记改动（`toolchain_pin_check.py` 的
`local_patches` 项）。补丁基于显式 dirty 基线执行、无须先提交；**不自动** commit / push / merge / 切分已有补丁，同一文件跨组
改动需人工审阅后选择性提交。

## 不做什么（边界）
- **不**改 PX4 源码 / 子模块 SHA / agent 版本（放宽 1 s 预算命中 pin 红线；若要做须另立 ADR +
  patch + 构建脚本 + pin 更新）。
- **不**把 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 设为默认（只作诊断 / 备选：长尾压到 ~0.55 s，但图刚起
  时首跑仍失败，且改变 transport 语义与吞吐）。
- **不**用 watchdog 原地重启进程（尤其是 own PX4：被终止后模型可能已失稳，重挂不能恢复先前的 arm / 起飞状态）。
- **不**重试至成功、**不**把 infra 记为成功（改写终态语义，违反与 infra 单列原则）。
- **不**由 runner 自动清 `/dev/shm`；**不**以清场替代多 worker 隔离；**不**宣称「种子流可追溯」等于整链确定性。

**被否方案**：

- **只放宽 PX4 1 s 预算** —— 根治且近 100% 成功，但命中 pin 红线，需独立 ADR / patch / 构建 / pin 更新。
- **只依赖 runner 重试** —— 被否：持续偏高时 4/4 全失败（own 1.47 / 1.79 / 2.14 / 2.53 s），重试解决
  的是**间歇**尖峰而非持续污染。
- **只调 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`** —— 不采纳为默认（见边界）。
- **只错峰 12/25、不加 warmup** —— 不足：12 s 时 own 仍是首个 participant，实测 1.28–3.09 s。
- **warmup + 25/25 同时启动** —— 被否：实测 own+target 双双超时。
- **清场扫整条命令行子串** —— 被否：会误杀仅提及这些字符串的 shell。

## Consequences
- **正面**：整链在连续冷启动下可复现地进入 1 s 内（own 694–704 ms、target 737–751 ms，`create entities
  failed` 0、infra 0）；间歇 infra 由「整轮作废 / 人工重跑」降级为自动恢复且逐次可审计；无需改 PX4 pin。
- **代价 / 限制**：启动墙钟增加约 13 s（own 12→25）/ 10 s（target 25→35），单 episode 约 110–130 s，
  `w7b_arms_runner --timeout` 默认提高到 240 s；单 episode 最坏墙钟 ×(K+1)（K=3），报出的成功率含
  「重试后成功」⇒ **infra 率与重试分布必须随报告一并报出**；本篇**不**消除根因。若显式开启 warmup，
  每回合多一个 SIH 进程（约 6.5 s）并短暂产生 `/px4_3/fmu/out/*` 话题。
- **进程回收判据**：[离线替身测试](../../scripts/checks/self/test_systemd_scope.py)覆盖 scope 不可用降级与禁止跨归属回收，不替代原生 systemd 和整链验证。
- **种子协议离线验证**：覆盖同 seed 重启一致、异 seed 区分、实例 0/1/3 私有、`seed=0` 映射
  `0x6D2B79F5`、unset=1、非法值拒绝、uint32 边界接受；pin 校验覆盖补丁 sha256 与子模块状态。
- **未决**：多 worker 的 warmup / 错峰和资源准入仍按 [ADR-0020](0020-package-boundaries-and-runtime-topology.md#multi-worker) 独立验证；按归属清场不等于通过并行压测。运行生效核验（manifest `seed_protocol`、own/target GPS seed 日志）未完成前，种子协议仍是 `seed_protocol_candidate_unvalidated`。
## 代码位置

- 作用域与归属：[`runtime_envelope.py`](../../scripts/tools/runtime_envelope.py)、[`common.py`](../../scripts/demo/common.py)、[`stop.py`](../../scripts/demo/stop.py)、[`episode_runner.py`](../../scripts/tools/episode_runner.py)。
- 错峰 / warmup / 就绪门：`src/agc_task/launch/main.launch.py`（`own_px4_delay_s` / `target_px4_delay_s` / `px4_warmup`）
- 种子协议：`src/agc_task/agc_task/composition.py`（`agc-px4-sim-seed-v1`）
- 时间源：`src/agc_task/config/px4_failsafe_lock.yaml`、`scripts/tools/lock_px4_failsafe_params.sh`、`src/agc_air/src/px4_adapter.cpp`（`Px4TimeMapper`）
- 补丁 pin：`toolchain/README.md`、`scripts/tools/toolchain_pin_check.py`

## 参考
- [ADR-0005](0005-px4-toolchain-and-link.md#top)（PX4 工具链与 uXRCE-DDS 链路）
- [实验产物规范](../conventions/实验产物规范.md#top)（产物与证据纪律）
- [ADR-0018](0018-acceptance-and-coverage-matrix.md#top)（验收判定与三层闸门）
- [ADR-0021](0021-gui-headless-equivalence.md#top)（测量门与 P3 待办）
- [ADR-0022](0022-research-propositions-and-decision-rule.md#top)（出口闭合）
- [ADR-0020](0020-package-boundaries-and-runtime-topology.md#multi-worker)（多 worker 隔离与扩容准入）
