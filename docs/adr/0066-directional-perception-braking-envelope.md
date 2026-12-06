<a id="top"></a>
# 方向化感知-制动包络与离散一步前向不变安全集

> **结论**：在 [ADR-0045](0045-ground-safety-layer-self-owned.md#braking-envelope) 双源安全滤波的第二层中，新增零 ROS 依赖的方向化感知-制动包络模式（`braking_envelope_mode=directional`），用双源 72 扇区星形可核验自由域上的常曲率扫掠管包含替代 360° 各向同性圆盘，并解耦出共享于各向同性/方向化两模式的离散一步前向不变三阶界（$v_{\mathrm{cmd}} \le v_{\mathrm{hold}} \le v_{\mathrm{stop}}$）与速度跟踪误差上界 $\epsilon_v$；默认保持各向同性与 $\epsilon_v=0$，确保旧配置与历史离线重放逐字节兼容。

## Status

proposed（2026-12-04）

## 决策

### (a) 72 扇区星形自由域与零原点平移失真校验

- **统一自由域表示**：将地图（`verifiedMapPolarProfile`，车心原点）与直连 3D 激光（`LidarVisibility::sectorRadii()`，采样时刻传感器原点 `sensor_origin`）统一表示为世界系 72 扇区（$\Delta\phi = 5^\circ$）星形自由域 $\mathcal{V}_{\mathrm{map}}, \mathcal{V}_{\mathrm{lidar}}$。地图扫描按物理障碍（`100`）与未知（`-1`）格（`isPhysicalMapObstacleOrUnknown`）四角张开的精确方位区间取最小距离，并按四条地图外边界做扇区最不利射线截断；`ground_costmap` 在已验证自由格（`geometry==0`）上按 `robot_radius` 叠加的 `99`（`kInscribed`）点质量膨胀环不重复计为障碍，避免与显式矩形外廓发生双重膨胀；激光缺测扇区距离仍为零（fail-closed）。
- **凸楔形严格外包**：对每扇区外部禁区 $W_k = \{\rho \ge R_k, \phi \in [\phi_k^-, \phi_k^+]\}$，用内切弦与两条扇区射线构造 3 边凸楔形 $\widetilde{W}_k \supseteq W_k$（弦矢保守量 $\le 0.001 R_k$）。直接在 `body` 坐标系校验地图、在 `sensor_origin` 坐标系校验激光，避免标量减 `offset` 带来的全向半径坍塌。激光断流时仅对 $\mathcal{V}_{\mathrm{map}}$ 车体外的净空余量按新鲜度 `trust` 线性衰减。

### (b) 运动耦合扫掠管与被动安全截断

- **严格单调的常曲率扫掠管**：对候选平移速度 $s \ge 0$、运动符号与曲率 $\kappa = \omega/v$，直行时制动扫掠 $\mathcal{S}(s, 0)$ 用单拉长矩形精确表达（零弦误差），转向时沿常曲率圆弧在 $[0, \min(v_{\mathrm{cap}}, w_{\mathrm{cap}}/|\kappa|)]$ 内采样位姿并补半步弦误差 $\delta_{\mathrm{chord}}$。由于 $s_1 \le s_2 \implies \mathcal{S}(s_1) \subseteq \mathcal{S}(s_2)$ 且 $r_{\mathrm{buf}}(s_1) \le r_{\mathrm{buf}}(s_2)$，可行速度集合恒为单区间 $[0, v_{\max}]$，二分求解全局精确。倒车自动翻转运动方向；纯原地旋转按角减速度 $a_\omega = a / r_{\mathrm{fp}}$ 独立求解安全角速度上界。
- **被动安全车尾截断（`rear_passive_clip`）**：在全 360° 强制车体非重叠净空（`d_body > 0` 且 $\ge \delta_{\mathrm{pose}} + \delta_{\mathrm{chord}}$）的前提下，将主动制动裕度与动态障碍接近项 $m + u(\tau + s/a)$ 截断在初始车尾平面 $\mathcal{H}_{\mathrm{passive}} = \{\mathbf{x} : (\mathbf{x}-\mathbf{p}_0)\cdot\mathbf{e}_{\mathrm{move}} \ge -L - \delta_{\mathrm{pose}}\}$ 之内（关闭该开关可退回全 360° 消融）。由此在不区分静态/动态真值标签的前提下，使 2.30 m 窄缝（如 `sparse_map`）仅需侧向半宽 $W + u T_{\mathrm{stop}} + m$（满速 1.5 m/s 仅 0.99 m < 1.15 m），并消除车尾孤立未知格与靠墙起步死锁。

### (c) 离散一步前向不变三阶界（两模式共享）

<a id="theorem"></a>

- **假设（A1–A5）**：A1 地图与激光自由域在各自采样时刻保守欠近似真实自由空间；A2 自由域外障碍速度 $\|\mathbf{v}_{\mathrm{obs}}\| \le u$；A3 零命令后在 $t_{\mathrm{react}}$ 内以不低于 $a > 0$ 制动；A4 相邻控制拍间隔 $\le T_s$，放行 $|v_{\mathrm{out}, k}| \le v_{\mathrm{cmd}, k}$ 后拍内实际车速满足 $|v(t)| \le \max(|v_k|, |v_{\mathrm{out}, k}| + \epsilon_v)$；A5 启用 `rear_passive_clip` 时，初始位于车尾半平面后的障碍不主动追尾。
- **三阶速度界**：设 $\tau_{\mathrm{stop}, k} = t_{\mathrm{react}} + \max(\tau_{\mathrm{ev}, k}, \tau_{\mathrm{body}, k})$、$\tau_{\mathrm{cmd}, k} = \tau_{\mathrm{stop}, k} + T_s$：
  1. **即时刹停不变界 $v_{\mathrm{stop}, k}$**（用 $\tau_{\mathrm{stop}, k}$）：定义前向不变安全集 $\mathcal{S}_{\mathrm{safe}, k}$，在此界内本拍立刻归零必在 $\mathcal{V}_k$ 内安全刹停；
  2. **一步放行门 $v_{\mathrm{hold}, k}$**（用 $\tau_{\mathrm{cmd}, k}$）：仅当当前实际运动 $(v_k, \omega_k)$ 满足 $\mathcal{B}_{\mathrm{tube}}(|v_k|, \omega_k, \tau_{\mathrm{cmd}, k}) \subseteq \mathcal{V}_k$（各向同性退化为 $|v_k| \le v_{\mathrm{hold}, k}$）才允许放行非零命令，否则本拍立即输出零速（`braking_envelope_stop`）；
  3. **可放行命令上限 $v_{\mathrm{cmd}, k} = \max(0, v_{\mathrm{hold}, k} - \epsilon_v)$**：将候选动作同比收缩至 $|v_{\mathrm{out}, k}| \le v_{\mathrm{cmd}, k}$。
- **定理与证明要点**：若拍 $k$ 进入 $\mathcal{S}_{\mathrm{safe}, k}$ 且按上述控制律执行：（1）每当放行非零命令，由 A4 有拍内速度 $\le \max(|v_k|, v_{\mathrm{cmd}, k} + \epsilon_v) \le v_{\mathrm{hold}, k}$，故在 $\Delta t \le T_s$ 结束时剩余制动管仍包含于 $\mathcal{B}_{\mathrm{tube}}(v_{\mathrm{hold}, k}, \tau_{\mathrm{stop}, k} + T_s) \subseteq \mathcal{V}_k$，归纳证得拍 $k+1$ 保持在 $\mathcal{S}_{\mathrm{safe}, k+1}$ 内；（2）每当放行门失效或证据丢失，因上一拍归纳保证了本拍位于 $\mathcal{S}_{\mathrm{safe}, k}$，立刻发零速必以 $\ge m$ 净空刹停。同时 $\epsilon_v$ 在 $v_{\mathrm{cmd}}$ 与 $v_{\mathrm{hold}}$ 间留出物理跟踪缓冲，消除边界毛刺引发的锯齿急停。

**论文定理注记（v4.1 校准）。** v4 官方预检归档中，485 个非零限速相邻拍的里程计端点过冲 p99 为 $0.2207$ m/s，计入帧龄、控制周期与障碍可达距离后的模型增量 p99 为 $0.2377$ m，超过 $m=0.20$ m。随后按 ROS 实发命令将 Gazebo 真值分入 6,215 个非零放行区间。$\epsilon_v=0.30/0.46$ m/s 各有 31/17 个区间的观测段均速超过安全层采用的上界，排除纯转动后仍有 28/13 个。另在零速拦停期间观测到一次 $124$ ms 的控制间隔，超过配置的 $T_s=100$ ms。v4.1 按经验评测报告，协议以 `0.0 m/s` 固定经验运行参数，A4 的 $\epsilon_v$ 上界留空。定理只适用于独立满足 A1–A5 的条件，A4 尤其要求每次非零放行的连续时间速度峰值与相邻控制拍间隔有界。帧龄达标和离散速度分位数不足以建立这两个上界。严重执行失配缺少非零限速时的跟踪误差证据。[实发命令标定报告](../../experiments/paper-safety-v4-cbf-calibration/README.md)

## 不做什么 / 被否方案

- **极坐标 1D 余弦投影（$d_{\mathrm{brake}}(s)\cos\theta$）** —— 否因：贴直墙行驶时，斜前方 $45^\circ$ 墙点会把前向制动距离错误投影到径向（2.30 m 走廊中 $(1.15, 1.15)$ 会误要求 $2.09\text{ m} > 1.63\text{ m}$），无法解决侧墙误限速。
- **允许 $v_{\mathrm{hold}} < |v_k| \le v_{\mathrm{stop}}$ 时放行非零命令** —— 否因：本拍不归零则车在 $[t_k, t_{k+1}]$ 仍以 $|v_k| > v_{\mathrm{hold}}$ 滑行，会破坏离散一步前向不变性的归纳闭合。
- **在二分内部对 $\kappa$ 动态限幅 $\min(\kappa, w_{\mathrm{cap}}/s)$** —— 否因：超过 $w_{\mathrm{cap}}/|\kappa|$ 后曲率随 $s$ 变小，破坏圆弧嵌套与二分单调性，必须把搜索上界直接截在 $\min(v_{\mathrm{cap}}, w_{\mathrm{cap}}/|\kappa|)$。
- **将 `ground_costmap` 的 `99` 内切膨胀格与旧三档 `SafetyPolicy::step()` 串接在包络之前** —— 否因：`ground_costmap` 仅在已验证自由格上按 `robot_radius = 0.60 m` 写入 `99`（未知格一律为 `-1`、真实障碍为 `100`），显式外廓包络再扣车体矩形会每侧双重膨胀 `0.60 m`；且串接在旧三档 `d_emergency`/`cost band` 后会在 `sparse_map` 2.3–3.2 m 林区引发 `STOP_EMERGENCY` 假死锁与 `0.45 m/s` 伪限速。显式 `envelope_directional`/`envelope_isotropic` 模式现已提升为独立顶级安全律分支，仅将 `100` 与 `-1` 视为地图阻挡。

## Consequences

- **正面**：窄走廊所需宽度缩减约 2.5 倍且零松弛对抗速度界 $u$；`isotropic` 与 `directional` 共享同一离散不变控制律与 $\epsilon_v$ 参数，保证论文几何消融公平；零 ROS 纯核单拍 `p50 < 10 µs`、`p99 < 0.5 ms`，历史 `safety_trace.jsonl` 逐拍向后兼容。
- **代价**：`directional` 模式录制 trace 在 `compact_frames` 中增加 72 扇区数组；在线闭环效果仍待多地图 Gazebo 预检与 `CBF-QP` 对比实证。

## 代码位置

- 纯几何核：[directional_braking_envelope.hpp](../../src/agc_ground/include/agc_ground/directional_braking_envelope.hpp)
- 双源安全层与节点接入：[lidar_safety_filter.hpp](../../src/agc_ground/include/agc_ground/lidar_safety_filter.hpp)、[ground_safety_filter.cpp](../../src/agc_ground/src/ground_safety_filter.cpp)、[ground.yaml](../../src/agc_ground/config/ground.yaml)
- 录制、离线重放与单测：[safety_trace.hpp](../../src/agc_ground/include/agc_ground/safety_trace.hpp)、[safety_replay_lib.hpp](../../src/agc_ground/test/safety_replay_lib.hpp)、[test_braking_envelope.cpp](../../src/agc_ground/test/test_braking_envelope.cpp)

## 参考

- 基础安全层契约与标定：[ADR-0045](0045-ground-safety-layer-self-owned.md#braking-envelope)｜双源感知：[ADR-0064](0064-dual-source-ground-obstacle-perception.md#top)｜包边界与唯一执行口：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints)
