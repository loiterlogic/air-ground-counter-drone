<a id="top"></a>
# RA-L / IROS / CEP 冲刺升级计划（方案 A）

> **定位**：在[论文主线](论文主线.md)既定战略（2027 年 5 月底前完成英文论文投稿与开源仓库交付，服务 2028 考研复试与顶级控制/无人系统导师套磁）与 [ADR-0020](../adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints) 硬红线下，针对 `paper-safety-v3` 冻结前审稿审计暴露的 6 项结构性短板，执行高 ROI、纯仿真可闭环的精准补强，使稿件真正具备冲击 **IEEE RA-L** / **IROS** / **Control Engineering Practice (CEP)** / **Robotics and Autonomous Systems (RAS)** 的审稿竞争力（稳保 JINT / ICUAS / ROBIO）。
>
> **状态**：`active`（2026-12-04 启动；已暂缓原 v3 单一路线 328 回合正式跑批，先完成 M1–M2 升级后再冻结 v4 正式取数）。

---

## 0. 审稿硬伤清单与对应破局目标

| # | 原 `paper-safety-v3` 审稿风险 | 查实证据 | 升级目标（破局动作） |
|---|---|---|---|
| 1 | **伪泛化（单一路线过拟合）** | `formal-cases.jsonl` 328 行仅含 2 条写死路线、1 条写死障碍轨迹 | 升级为 **双地图（`yard` + `sparse_map`）+ 多拓扑路线 + 按 seed 参数化随机扰动场景族** |
| 2 | **故障格几乎零触发** | 17/17 预检中 `map_dropout`/`map_delay`/`camera_dropout` 的 `envelope` 触发全为 `0/0/0` | 将延迟与断流注入移至**窄廊/密集柱阵/转角障碍段**，真实触发时延 $\tau$ 驱动的速度包络收缩与帕累托权衡 |
| 3 | **缺外部强基线（稻草人质疑）** | 5 个臂全是内部开关消融，无文献标准方法 | 新增零 ROS 依赖纯 C++ **离散时间 CBF-QP 安全滤波器（`cbf_qp`）** + **速度档调优固定阈值（`fixed_tuned`）** |
| 4 | **理论深度偏薄 & 各向同性保守** | `ADR-0045` 为 1D 制动公式 + 360° 各向同性圆盘，窄道侧墙易误限速（`navigation` 已现 9 次误停） | 提出 **方向化感知-制动包络（Directional Perception-Braking Envelope）**，给出时变延迟与有界跟踪误差下的**离散时间前向不变集定理**，并与各向同性包络直接对比 |
| 5 | **“空地协同”必要性隐身** | 动态障碍主场景全靠 UGV 激光兜底，无单车基线 | 新增 **`UGV-only`（`obstacle_sources=["car_lidar"]`）vs `Air-Ground`** 同种子配对对照，量化空中先验在盲区/随机林中的全局效率增益 |
| 6 | **纯仿真无真机 & 边界未击穿** | `over_bound (0.90 m/s)` 预检仍 0 碰撞，未显露理论界紧致性与参数失配行为 | 补 **速度/时延边界击穿相图** 与 **Sim-to-Real 物理失配压力测试**（制动减速度退化 20%–30%、感知外参/位姿扰动） |

---

## 1. Milestone 1（第 1–2 周）：核心算法升级与强外部基线

> 遵循 [AGENTS.md](../../AGENTS.md) 纯核边界：所有新增安全算法均为**零 ROS / Gazebo 依赖的纯 C++ 头文件**，通过现有唯一执行口 `/agc/ground/cmd_vel` 与 `ground_safety_filter` 统一接入，支持离线逐拍重放（`safety_replay`）与单包 `colcon test` 全覆盖。

### M1.1 方向化感知-制动包络（Directional Perception-Braking Envelope）
* **动机与创新点**：
  * 现有各向同性安全圆盘 $R_{\mathrm{eff}} = \min_{\theta \in [0, 2\pi)} R(\theta)$ 在靠近墙体或穿行 `sparse_map` 柱阵时受侧向最近静止障碍主导，导致前方开阔却被迫降速/停车。
  * 利用 `LidarVisibility` 已有的 72 扇区极坐标通透距离与 `MapView` 方向扇区搜索，按当前运动意图 $(v, \omega)$ 构建**运动耦合非对称安全域**：
    * 沿运动方向（含转向角位移包络）与动态障碍可能切入锥角内按 $D_{\mathrm{dir}}(s, \tau, u)$ 约束纵向速度；
    * 侧向与后向仅需满足车体横向扫掠安全裕度 + 动态障碍在制动时间 $\tau + s/a$ 内的最大横向闭合距离 $u(\tau + s/a)$（若侧方已被静态刚体占据但车体沿切向安全通过，不把静态侧墙误算成前向制动距离上限）。
* **工程落地**：
  * 源码：`src/agc_ground/include/agc_ground/lidar_safety_filter.hpp`、`src/agc_ground/include/agc_ground/safety_policy.hpp`、`src/agc_ground/src/ground_safety_filter.cpp`、`src/agc_ground/config/ground.yaml`；
  * 参数：增加 `braking_envelope_mode`（`isotropic` | `directional`，默认兼容既有行为不破坏旧回放）；
  * 理论沉淀：在 `docs/adr/` 或论文理论附录草稿中写清 Assumption / Discrete-Time Forward-Invariant Safe Set Theorem / Proof（显式包含帧龄 $\tau_k$、执行器周期 $T_s$、跟踪误差 $\epsilon_v$ 与静态/动态分离条件）。
* **验收判据**：
  * `agc_ground` 离线单测新增方向化包络几何边界、侧墙贴行不误停、斜向动态障碍切入严格满足 $D_{\mathrm{dir}} \le R_{\mathrm{dir}}$ 及离线重放一致性回归，`colcon test --packages-select agc_ground` 全绿。

### M1.2 外部强基线：离散时间 CBF-QP 安全滤波器（`cbf_qp`）+ 调优固定臂（`fixed_tuned`）
* **动机**：消除“只有自家内部消融”与“固定臂是稻草人”的审稿死穴。
* **工程落地**：
  * 新增零 ROS 依赖纯头文件 `src/agc_ground/include/agc_ground/cbf_safety_filter.hpp`：
    * 从当前地图与新鲜 3D 激光提取近场障碍约束集合 $\{p_i\}$，以距车体包络的最小有向距离（或时间前瞻平滑距离）定义障碍函数 $h_i(x) = d_i(x) - d_{\min}$，在每拍 20 Hz 求解闭式/轻量 2D 离散时间 CBF-QP（最小化 $\| (v, \omega) - (v_{\mathrm{nom}}, \omega_{\mathrm{nom}}) \|_W^2$，满足 $\Delta h_i(x, u) + \gamma h_i(x) \ge 0$ 与运动学限幅），同样受同一输入看门狗与唯一执行口约束；
    * 可配置 `cbf_gamma`、`cbf_margin_m` 及是否启用时延补偿项（用于与我们显式耦合 $\tau$ 与 $R_{\mathrm{eff}}$ 的物理包络做公平对比）。
  * 在 `ground_safety_filter.cpp` 中通过统一 `safety_mode`（`fixed` / `envelope_isotropic` / `envelope_directional` / `cbf_qp`）接入，不新增第二命令发布者；
  * 为 `fixed_tuned` 提供按速度档标定的固定安全距离配置，作为最强固定阈值基线。
* **验收判据**：
  * 新增 `test_cbf_safety_filter` 单元测试（覆盖无障碍透传、静态近障平滑减速、斜向动态障碍拦截、无解回退零速 fail-closed、20 Hz 计算耗时 `< 0.5 ms`），`agc_ground` 单测全绿。

### M1.3 `UGV-only` 对照通道透传
* **动机**：用实证回答审稿人“为什么需要无人机（UAV-UGV 协同）”。
* **工程落地**：
  * 利用 [ADR-0064](../adr/0064-dual-source-ground-obstacle-perception.md) 已具备的 `map_adapter` 参数 `obstacle_sources`，在 launch 与 `scripts/tools/paper_safety_benchmark/run.py` 中透传 `obstacle_sources`（`["nadir_projection", "car_lidar"]` vs `["car_lidar"]`）；
  * 在 `score.py` / `verify.py` 中记录并核验实际生效的感知源配置，杜绝配置漂移。
* **验收判据**：
  * `paper_safety_benchmark` 单测全绿；本地/DSH 单回合冒烟确认 `UGV-only` 仅用 `car_lidar` 建图并顺利闭环运行。

---

## 2. Milestone 2（第 2–3 周）：多地图随机化基准与边界压力测试（`protocol-v4-ral`）

### M2.1 双地图 × 多拓扑路线库
* **地图选择**（均使用仓库既有冻结资产，零新造图漂移风险）：
  1. **`yard`**（结构化工业场站）：设计 3 条不同拓扑路线——① 长直廊（动态切入主测试）、② 窄巷贴墙通道（凸显 `directional` vs `isotropic` 效率优势）、③ 建筑遮挡 L 形盲区转角（凸显 `Air-Ground` vs `UGV-only` 全局先验优势 + 通信降级安全兜底）；
  2. **`sparse_map`**（70×70 m、150 随机障碍柱阵，缝宽 2.30 m）：设计 2–3 条跨林穿行路线——密集随机静态柱阵叠加通信延迟/相机断流与突发穿越动态障碍，全面检验跨几何泛化性。
* **可行性闸门**：所有路线起终点、无人机悬停位、目标位与动态障碍触发参数均通过几何可行性核查（满足定理前提：动态障碍首次激光可见净空 $> D(v)$ 且可离场不把终点堵死）。

### M2.2 参数化随机场景族（告别单一路线 20 次重复）
* 升级 `scripts/tools/paper_safety_benchmark/cases.py` 与 `record.py`：
  * 每个 `seed` 确定性地采样：路线索引、障碍切入角度扰动（如 ±20°）、障碍触发位置/横偏扰动、动态速度微扰（区间内）以及故障注入触发位置；
  * 配对臂（`directional` / `isotropic` / `cbf_qp` / `fixed` / 消融臂）共享**完全相同的** `seed` 派生场景几何与故障脚本，保持严格预注册配对检验统计功效；
  * 将 `map_delay`（0.5 / 1.1 / 1.6 s，严格位于 `t_map_timeout = 2.0 s` 活体收缩区内；超时断流统一归 `map_dropout`）与 `camera_dropout`（6 s）精确注入在**进入窄道、遮挡转角或 `sparse_map` 密集区前/中段**，并经故障恢复时间窗与故障窗包络介入探针强制门控，确保包络机制真实介入并产生清晰的安全–效率帕累托分叉。

### M2.3 理论边界相图与 Sim-to-Real 物理失配压力测试
* **实验组 E1 — 边界紧致性扫描（Phase Transition）**：固定标定上界 $u_{\max} = 0.50\text{ m/s}$，扫描真实动态障碍速度 $u_{\mathrm{obs}} \in \{0.3, 0.5, 0.7, 0.9, 1.2\}\text{ m/s}$，画出“理论安全界 vs 实测零碰撞率 / 最小净空”相变曲线，证明理论界既安全又不空泛。
* **实验组 E2 — 物理参数失配鲁棒测试（Sim-to-Real Proxy）**：在不修改安全层标定参数的前提下，向底层执行/感知注入受控失配（① 制动能力退化：底层实际减速度/响应延迟恶化 20%–30%；② 激光/里程计外参或帧龄额外抖动），量化安全裕度 $m$ 与不同方法（`directional` / `cbf_qp` / `fixed`）的抗失配崩溃阈值。

---

## 3. Milestone 3（第 3–5 周）：v4 预检、协议冻结与 DSH 正式批量取数

### M3.1 预检与早停门控（DSH 执行，Codex/反重力审核）
* 先在每张地图 × 每类代表条件跑小规模预检（约 20–25 回合，`sim_rtf=1.0`，1 worker），严格设 5 项硬门控：
  1. `lidar_age p99 ≤ 0.15 s`、`stale < 1%`（零仿真加速失真）；
  2. `yard` 窄巷与 `sparse_map` 中，`directional` 相对 `isotropic` 显著减少无障碍/侧墙误限速并缩短完成时间，且保持 0 碰撞；
  3. 通信/感知降级场景（`map_delay` / `camera_dropout`）中，包络真实触发调速（告别 `0/0/0`），出现清晰帕累托权衡；
  4. `cbf_qp` 正常运行且与 `directional` 呈现出有意义的机理差异（如高时延或突发切入下的安全/平滑/耗时权衡）；
  5. `UGV-only` 在遮挡/随机林中真实暴露无空中先验导致的绕行/耗时劣势，闭环证明空地协同价值。
* 预检全绿后执行 `verify.py --freeze-out` 固化 `experiments/paper-safety-v4/` 协议、清单与 `SHA256SUMS`。

### M3.2 正式批量取数（控制总规模 ~280–360 回合，约 6–8 小时分批完成）
* **正式矩阵建议配比**（冻结前按预检信号微调）：
  * **核心主对比 + 强基线 + 消融（双地图多路线随机族）**：`directional` / `isotropic` / `cbf_qp` / `fixed_tuned` / `observe` / `no_release` / `no_lidar_veto`；
  * **通信与感知降级帕累托矩阵（多速度档 `0.6 / 1.0 / 1.5 m/s`）**：`navigation` / `map_delay` / `camera_dropout` / `map_dropout`；
  * **空地协同价值矩阵**：`Air-Ground` vs `UGV-only`（遮挡转角 + `sparse_map`）；
  * **边界击穿 + Sim-to-Real 失配压力测试**：E1 + E2 专项扫描。
* **磁盘管理**：开跑前将旧 v2 `experiments/_archive/paper-safety-stratified/*.tar`（49 GiB）无损压为 `.tar.zst`（验真后删原 `.tar`），释放 ~46 GiB，v4 全程采用分段压缩归档。

---

## 4. Milestone 4（2027.01 – 2027.05）：论文定稿、开源交付与投稿

* **论文结构（目标 8 页 IEEE RA-L 格式，含 4 大硬核贡献）**：
  1. **架构与问题**：面向通信/感知降级的全链路双源空地协同闭环架构（单一放行 + 独立激光否决）；
  2. **理论与方法**：方向化感知-制动包络（Directional Perception-Braking Envelope）与时变延迟/有界失配下的离散时间前向不变集定理；
  3. **基准与实证方法学**：双地图参数化预注册配对评测基准 + 实证审计教训（将 `v2 → v3` 的 `sim_rtf=2.0` 36× 帧龄失真、瞬移入场违背定理、恢复状态机假死锁存沉淀为 *Simulation Validity & Audit Methodology* 小节）；
  4. **全面实证分析**：跨地图主对比（含 `CBF-QP` 与 `fixed_tuned`）、`directional` vs `isotropic` 窄道消融、`Air-Ground` vs `UGV-only` 协同增益、帕累托前沿、边界击穿相图与物理失配鲁棒性。
* **交付物清单**：
  * 英文 LaTeX 论文终稿（2027.04 完成内部审稿人视角多轮打磨，**2027.05 首投 IEEE RA-L**；若遇大修/拒稿 2 周内快速转投 IROS / CEP / RAS / JINT）；
  * 开源复现仓库（精简一键复现脚本 + 冻结配置 + 绘图脚本 + Docker/环境说明）；
  * 1–2 分钟高质量对比 Demo 视频（真实 Gazebo 录屏 + 实时包络圆/锥、状态机与速度曲线叠加）。

---

## 5. 当前进度追踪（Live Checklist）

- [x] **M1.1** 方向化感知-制动包络纯 C++ 核心实现、理论推导与单测（`agc_ground`，见 [ADR-0066](../adr/0066-directional-perception-braking-envelope.md#top)）
- [x] **M1.2** 离散时间 CBF-QP 外部强基线纯 C++ 核心实现与单测（`agc_ground` + `paper_safety_benchmark` `fixed_tuned` 公式化标定接入，见 [ADR-0067](../adr/0067-cbf-qp-baseline-and-safety-mode-boundary.md#top)）
- [x] **M1.3** `UGV-only` / `CAM-only` 对称单源透传、安全层配置态解耦（`expect_overhead_source` / `expect_lidar_source`，`CAM-only` 端到端禁订直连激光并审计零泄露）、显式包络顶级安全律分支与防漂移双证人（离线全绿；真实 Gazebo R2 已闭环验证双源、`UGV-only` 及纯无直连激光版 `CAM-only`：`yard_narrow_nav/cam_only` 19.2 s PASS，`CAM_ONLY=54 / LIDAR=0`）
- [x] **M2.1** `yard` + `sparse_map` 双地图 6 拓扑路线库（`routes-v4-ral.json`）、通用空间触发门 `trigger_gate`、多地图防漂移泛化、4 级离线核查器（`routes.py`，6/6 PASS）及 `agc_ground` 规划器 `99` 环双重膨胀根治（343/343 单测全绿）；全部新路线均已在真实 Gazebo（`sim_rtf=1.0`）闭环验证（含 `directional` vs `isotropic`、`cbf_qp`、空间门 `map_delay`、`Air-Ground` vs `UGV-only`、`CAM-only` 及 `sparse_forest_cross` 动态障碍 `min_dyn_clr=1.78 m` 零碰撞零 `start_collision`）
- [x] **M2.2** 参数化随机场景族与有效故障注入点升级（`protocol-v4-ral.json` 草案）：分层平衡路线池（`cases.py`）、锚定交叉点的约束感知连续扰动 + 6 级离线闸门拒绝采样（`routes.py`，新增 Gate 3b 故障恢复窗/局部受限度闸门与 Gate 4b 动态遭遇有效性闸门）、`record.py` 动态障碍 SDF 航向与体坐标系速度对齐（经 `gz-sim8` 实测验证）、`score.py`/`verify.py` 故障窗包络介入探针（封死 `0/0` 零触发）与多臂配对/分地图统计；`protocol-v4-ral.json` 离线 6 级审计全绿（preflight 11 对/43 回合 + formal 88 对/346 回合，`pytest` 51/51 全绿；完整真仿真预检归 M3.1）
- [x] **M2.3** 边界相图（E1）与 Sim-to-Real 物理失配压测（E2）配置接入：`agc_sim` Plant 侧失配注入（`car.yaml` → `world_bringup` → `agc_car.sdf.xacro` 透传 `wheel_mu`/`wheel_mu2`/`cmd_delay_s`，零 ROS 纯核 `CmdDeadmanCore` 仿真时钟延迟队列 20/20 gtest 全绿，默认 SDF 规范化零漂移 `offline` 895/895 全绿）与实测开环制动标定（`mu=1.0→0.55→0.35→0.22`：`a_lin=5.83→3.28→2.10→1.31 m/s²`，`cmd_delay_s=0.12 s` 精确 `+0.120 s`）；`paper_safety_benchmark` 新增 E1 开环定窗正迎头路线 `yard_corridor_headon`（`lunge→hold→exit→release`）、`GT_CAR_RELAY` 平滑斜坡机体系定位失配及运行期 `odom_mismatch_active` 证人、`minimum_active_dynamic_clearance_m`/`active_collision`/`margin_violation` 指标与 `plant_mismatch` 防漂移审计（`pytest` 56/56 全绿）；`protocol-v4-ral.json` 升级为 `v4-ral-m2.3`（7 路线目录、preflight 16 对/58 回合 + formal 128 对/462 回合，6 级离线审计全绿）；真实 Gazebo 闭环探针（`sim_rtf=1.0`，`experiments/paper-safety-m23-probe{,-r2,-r3}/`）已实证闭合 E1 三段相变（`u=0.50→0.90→1.35→1.80→2.30 m/s`：`1.233→1.000→0.608→0.144[破m=0.20]→-0.004 m[真撞]`）、E2 动力学失配分化（`severe` 下 `envelope_directional` 0.342 m 安全通关 vs `cbf_qp` 真撞 `-0.0003 m`/7 contacts）、E2 定位失配 `odom_severe` 窄巷闭环（`verify.py` `problems={}`）与裕度 `m` 敏感度切片
- [x] **M3.1** v4 预检通过与正式冻结（`main @ 6933677`，`sim_rtf=1.0`，单 worker；61/61 官方预检 `scored=61/61`、`problems={}`、`lidar_age_p99_s ≤ 0.152 s`、`stale=0.000`；7 项科学门控全部强劲通过；已执行 `verify.py --freeze-out` 固化 `experiments/paper-safety-v4/{frozen-protocol.json,formal-cases.jsonl,SHA256SUMS,README.md}`，462 回合 / 128 对 / 27 条件格正式种子 `743100–743227` 与预检零重叠；61 份预检 run 已 `.tar.zst` 验真归档至 `experiments/_archive/paper-safety-v4/`；旧 v2/v1 归档与废弃目录已同步清理压缩，`/` 可用空间 286 GiB）
- [ ] **M3.2** DSH 单 worker 分批正式取数（462 回合 / 128 对）与独立复现核验
- [ ] **M4** 论文撰写、图表生成、Demo 录制与 2027.05 前投稿
