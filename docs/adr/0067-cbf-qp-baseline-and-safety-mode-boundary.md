<a id="top"></a>
# 外部安全滤波基线边界：独立 `safety_mode` 分流、双圆移位点 CBF-QP 与公式化 `fixed_tuned`

> **结论**：在地面安全层 [ADR-0045](0045-ground-safety-layer-self-owned.md#top) 与唯一执行口 [ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints) 约束下，将共享基础设施闸（Gates ①–⑥、双源活性、实时看门狗、墙钟预算与 `enforce`）与具体安全律解耦，通过统一 `safety_mode`（`legacy` / `fixed` / `envelope_isotropic` / `envelope_directional` / `cbf_qp`）同级分流；新增零 ROS / 零外部求解器依赖的双圆移位点离散时间 CBF-QP 外部强基线，以及基于同源物理常量的非自适应公式化 `fixed_tuned` 基准配置，保证公平对照与历史离线重放逐字节兼容。

## Status

proposed（2026-12-04）

## 决策

### (a) 共享基础设施与安全律同级分流（`safety_mode`）

- **共享基础设施不可旁路**：所有模式共用 Gates ①–⑥（`SafetyPolicy::validateInputsAndPermit`：参数/时钟/输入存在性与超时/帧与非完整一致性/任务许可）、双源活性与激光记忆裁剪（`evaluateDualSourceLiveness`：`goal_valid`、`effective_mode != kInvalid`、双源不同时失效）、实时输入看门狗、`budget_ms` 硬预算与唯一 `/agc/ground/cmd_vel` 出口。
- **独立安全律分支与配置态单源解耦**：`envelope_isotropic`、`envelope_directional` 与 `cbf_qp` 均作为独立顶级安全律分支，不挂在旧三档距离启发式（`d_emergency/d_collision/d_safety` + `cost band` + 恢复迟滞）之后，并仅消费物理障碍格（`100`）与未知格（`-1`），不重复计入 `ground_costmap` 的 `99` 点质量内切膨胀环；其中 `envelope_*` 保留独立原始激光制动扫掠否决（`lidarFramesSweepBlocked`），`cbf_qp` 直接消费同一份已校验的 `in.map` 与射线穿透清除后的 `lidar_frames_` 记忆窗，确保完整 $(v, \omega)$ 权威。双源活性额外通过 `expect_overhead_source` / `expect_lidar_source`（默认均为 `true`，禁止同为 `false`）区分配置态单源对照（`UGV-only` / `CAM-only`）与运行时传感器失联降级：配置态 `UGV-only`（`expect_overhead_source=false`）不触发 `cam_degraded` 限速，配置态 `CAM-only`（`expect_lidar_source=false`）在安全层不订阅并清空直连激光帧且不触发 `lidar_stale` 降级，避免单源实验被误加软件限速惩罚或泄露旁路直连点云，同时保留全部 fail-closed 物理停机不变量。
- **默认向后兼容与冲突拒绝**：默认 `safety_mode="legacy"` 沿用 `braking_envelope_enabled + braking_envelope_mode`，历史 `safety_trace.jsonl` 逐字节兼容；若显式配置 `safety_mode="cbf_qp"` 或 `"fixed"` 同时启用 `braking_envelope_enabled=true`，或将 `simulation_ablation` 与非 `fixed` 模式混用，启动期直接抛异常拒绝。

### (b) 双圆移位点离散时间 CBF-QP 与精确 2D 几何求解

- **双圆覆盖解决 Unicycle 相对阶与窄道甩尾**：对 $[-L, L] \times [-W, W]$ 差速车，沿纵轴布设前后两控制点 $p_\pm = p \pm \ell [\cos\theta, \sin\theta]^T$（默认 $\ell = 0.25\text{ m}$，若设为 `0` 自动取最优 $\ell = L/2$），精确包覆半径 $r_{\text{disk}} = \sqrt{\max(\ell, L - \ell)^2 + W^2}$（Husky A200 约 `0.382 m`）。两点速度均对 $(v, \omega)$ 仿射，正向、转向、倒车与窄道防甩尾均具备完整角速度控制权威。
- **双源 72 扇区近场压缩**：局部搜索半径内，将 `in.map` 物理障碍格（`100`）与可配未知格（`-1` 及出图边界）按格正方形边界求最近点（不重复计 `99` 内切膨胀环），与已做射线穿透清除的 `lidar_frames_`（保留 `1.8 m` 盲环内近身障碍）分别按前后圆盘 72 扇区（$5^\circ$）保留最近点，构建线性半平面约束 $\mathbf{n}_i^T \dot{p}_\pm(v, \omega) + \gamma h_i \ge u_{\text{cbf}}$，并安全剪枝在控制盒内恒不激活的约束。
- **零依赖精确 2D QP 与 fail-closed**：从速度控制盒（可选叠加单步加速度盒 $|v - v_{\text{body}}| \le a_{\max} T_s$）出发，用 2D 半平面多边形裁剪精确构造可行凸多边形 $\mathcal{P}$；$\mathcal{P}$ 为空则 100% 精确判无解并回退零速（`STOP_COLLISION / cbf_qp_infeasible`），非空则在 $\partial\mathcal{P}$ 上求加权二次目标 $\frac{1}{2}(w_v(v - v_{\text{nom}})^2 + w_\omega(\omega - \omega_{\text{nom}})^2)$ 的闭式全局精确解（单拍 `< 0.1 ms`）；规划器显式下发零速时执行被动安全守门，不注入非指令反推运动。
- **机理对照开关**：主基线默认关闭 `cbf_obstacle_speed_mps=0.0` 与 `cbf_use_sensor_age=false`；开启 `cbf_obstacle_speed_mps=u` 可在同套代码下复现均匀鲁棒 ISSf-CBF 在对称窄道中的可行域坍塌（$\gamma(h_L + h_R) \ge 2u$），与 [ADR-0066](0066-directional-perception-braking-envelope.md#top) 制动时间耦合包络形成直接机理对照。

### (c) 公式化按速度档标定的非自适应固定基线（`fixed_tuned`）

- 基准层 `fixed_tuned_safety_params` 使用与制动包络完全相同的实测常量 $(a_{\text{brake}}, t_{\text{react}}, m, u, \tau_{\text{nom}})$，按各速度档 $v_{\text{cap}}$ 离线推导严格满足 `SafetyParams` 单调不变量的三档距离、`lidar_sweep_margin_m`（封顶于 `cell_epsilon`）及降级限速上限，消除固定阈值臂的“低速过保守 / 高速缺动态余量”稻草人失真，且无需新增 C++ 运行时分支。

## 不做什么 / 被否方案

- **将 CBF-QP 串接在 `SafetyPolicy` 三档与 `lidarFramesSweepBlocked` 之后** —— 否因：车体靠近障碍前已被三档规则限速/停死，阉割 CBF-QP 的 $\omega$ 转向绕障能力，导致外部基线失真。
- **以车心单圆盘或单前移大圆盘建模差速车 CBF** —— 否因：单车心圆盘对 $\omega$ 偏导恒为零；单前移圆盘为包住整车矩形需半径 `~0.81 m`，在 `2.30 m` 窄道中人为劣化基线。
- **仅消费最新单帧激光点云** —— 否因：Husky 3D 激光存在 `1.8 m` 盲环，丢弃射线清除后的 `lidar_frames_` 记忆窗会使近身障碍消失。
- **引入 OSQP / qpOASES / Eigen 作为安全层运行时依赖** —— 否因：2 维盒约束严格凸 QP 可通过 2D 半平面裁剪与边投影在微秒级求得无迭代漂移的全局精确解，避免新增外部构建依赖与数值容差不确定性。

## Consequences

- **正面**：外部强基线（`cbf_qp`）与最强非自适应固定基线（`fixed_tuned`）共享完整安全输入/看门狗/重放/审计基础设施；`-Wall -Wextra -Wshadow -Werror` 与 `ASan/UBSan` 全绿，`agc_ground` 单测与 `paper_safety_benchmark` 多臂计分/绘图全绿。
- **代价**：新增模式与参数扩大了离线重放配置头字段；真实 Gazebo 闭环下的 `cbf_qp` 与 `fixed_tuned` 性能标定仍待多地图预检采证。

## 代码位置

- 纯 C++ CBF-QP 核：[cbf_safety_filter.hpp](../../src/agc_ground/include/agc_ground/cbf_safety_filter.hpp)
- 共享闸、模式分流与节点接入：[safety_policy.hpp](../../src/agc_ground/include/agc_ground/safety_policy.hpp)、[lidar_safety_filter.hpp](../../src/agc_ground/include/agc_ground/lidar_safety_filter.hpp)、[ground_safety_filter.cpp](../../src/agc_ground/src/ground_safety_filter.cpp)、[ground.yaml](../../src/agc_ground/config/ground.yaml)
- 重放与单测：[safety_trace.hpp](../../src/agc_ground/include/agc_ground/safety_trace.hpp)、[safety_replay_lib.hpp](../../src/agc_ground/test/safety_replay_lib.hpp)、[test_cbf_safety_filter.cpp](../../src/agc_ground/test/test_cbf_safety_filter.cpp)
- 基准配置与多臂计分：[cases.py](../../scripts/tools/paper_safety_benchmark/cases.py)、[run.py](../../scripts/tools/paper_safety_benchmark/run.py)、[score.py](../../scripts/tools/paper_safety_benchmark/score.py)、[verify.py](../../scripts/tools/paper_safety_benchmark/verify.py)

## 参考

- 基础安全层契约：[ADR-0045](0045-ground-safety-layer-self-owned.md#top)｜方向化制动包络：[ADR-0066](0066-directional-perception-braking-envelope.md#top)｜双源感知：[ADR-0064](0064-dual-source-ground-obstacle-perception.md#top)｜包边界与唯一执行口：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints)
