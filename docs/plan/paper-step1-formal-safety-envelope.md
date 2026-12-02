# 论文第一步：基线收口与物理制动包络安全层形式化落地

> 状态：方案 B 已实施，离线与活节点验收通过。目标机起飞恢复与 epoch 2 已通过短跑验证，A/B 整链复验待继续，计划未结档。对应 `docs/long-mainline/论文主线.md` 阶段一首步（2026.12）。严守 [契约红线](../adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints)，本计划结档且结论归位至 ADR 与单测后即删。

<a id="goal"></a>
## 目标

在启动论文批量仿真前，收口当前工作树并冻结可信代码基线，将论文 2.2 节的「物理制动包络 $d_{\text{brake}}(v) + d_{\text{margin}} \le R_{\text{eff}}$ 与双层安全状态机不变式」从文字方案落地为可证明的规范与零 ROS 依赖的 `agc_ground` 纯核实现，并通过离线单测与安全层活节点/三档核查，为下一步构建动态突发障碍场景与预注册配对基准扫清地基。

<a id="scope"></a>
## 实施边界

**本步只做（4 项）**：
1. **基线仲裁与止血**：盘点当前工作树未提交改动，先拍板论文统一代码基线（沿用已验 `baseline-architecture-20261130` 还是修复后合入 `ADR-0065`）；修复 `dynamic_stop_distance` 导致的 `STOP_COLLISION` 零宽塌陷（`B1`）并确认 `check_safety_tiers_escape.py` 通过。
2. **形式化安全规格与非平凡边界推导**：在 `docs/adr/` 落盘正式规范（新增 `proposed` ADR 或并入 [ADR-0045](../adr/0045-ground-safety-layer-self-owned.md#top)），明确：
   - 物理制动距离 $d_{\text{brake}}(v) = |v|\tau + \frac{v^2}{2a_{\max}}$ 的全项标定口径（$\tau$ 含反应时延、传感器帧龄与控制周期；$a_{\max}$ 取保守实测下界）；
   - **有效前向可复核半径 $R_{\text{eff}}$** 的物理定义（基于当前激光实测可通透距离/遮挡视距与断流地图信任衰减，而非 20 m 标称量程，确保约束在 $v \in [0, 1.5]\text{ m/s}$ 内真实紧致）；
   - 「单一放行 + 独立激光否决」双层状态机的安全集合、合法状态转移、前向不变性 / 可停性证明及边界假设（含突发障碍最大接近速度 $v_{\text{obs,max}}$）。
3. **纯核实现与消融接口**：在 `src/agc_ground/include/agc_ground/safety_policy.hpp` 与 `lidar_safety_filter.hpp` 中实现解析速度包络上界 $v_{\text{env}}(R_{\text{eff}}, \tau, a_{\max}, d_{\text{margin}})$，替代现行手写降级常数（`camera_stale_cap_mps` / `lidar_stale_cap_mps`）；以参数开关支持论文对比所需的「固定经验阈值 vs. 物理制动包络」与受控消融评估口径，不新增第二命令口或双安全层。
4. **离线纯核验证与回放回归**：补齐 C++ 单元测试（解析包络单调性、临界刹停不变式、断流/突发障碍合成轨迹回放），跑通 `agc_ground` 全量 CTest、既有黄金回放及实时安全层核查脚本。

**本步不做**：
- 不新建动态突发障碍 Gazebo 场景、不跑批量配对仿真或帕累托前沿实验（属第二步/第三步）；
- 不修改空中跟踪算法、不写论文 LaTeX 正文、不录 Demo 视频；
- 不在未收口当前在办相机断流预检及未清理工作树前静默覆盖 `agc_ground` 源码。

<a id="exit"></a>
## 出口判据

全部满足方可结档进入第二步（动态突发障碍场景与预注册评测基准搭建）：
- [ ] **整链复验**。`c3b735a` 已用四拍回放和包内测试验证零命令滑行的跳档修复。本轮固定经验臂 `20261202-safety_tiers-42-182054-a1` 在启动任务前发生目标机横滚失效，`reset_failed` 拒绝启动，三档和复位均失败，只见 epoch 1。停机先确认 Gazebo 暂停，launch 和感知容器正常退出，须记录 Gazebo SIGTERM 升级和孤儿进程回收。物理包络臂未启动，实际激光覆盖和制动标定缺证。证据保存在方案 B 工作树的 `experiments/braking-envelope-validation`。
- [x] **理论文档归位**：ADR-0045 的物理制动包络章节记录了安全集合、有效净空、解析闭式解及条件性刹停证明。合成证据覆盖 $[0, 1.5]\text{ m/s}$。
- [x] **纯核与消融可用**：`braking_envelope_enabled` 选择固定经验限速或物理包络。默认模式通过既有黄金回放，两个模式均通过活节点核查。
- [x] **离线验收全绿**：`agc_ground`、`agc_perception`、`agc_task`、`agc_sim` 的 CTest 通过。工程离线冒烟、ADR 索引与包边界检查通过。

<a id="deps"></a>
## 依赖与并行

- **基线与预检**：用户选定方案 B。相机断流任务已停止在主指标预检，正式配对未开始。本轮在隔离工作树收口代码并复测。
- **复现环境**：地面与感知包按 `Release` 编译。离线冒烟使用现有 PX4/XRCE 工具链和本地静态检查配置，`.clang-tidy` 与 `cmake/colcon_mixins/sanitizers.mixin` 的内容可从 `402fb22^` 取回。
- **取证准备**：就绪检查、取证探针和三档脚本共用启动器导出的 DDS 配置。启动器在仿真前执行几何预检，三档脚本读取同一场景和 run 的凭据。运行入口保存在工作树的 `experiments/braking-envelope-validation/README.md`。
- **起飞短跑**。`20261202-safety_tiers-42-185558-hover` 已验证去掉起飞固定航向后的爬升、epoch 2 和复位后目标机 armed/OFFBOARD 连续性。两臂整链仍需 `check_safety_tiers_escape.py` 独占 Gazebo，并采齐 `/fmu/...` 和 `/px4_1/fmu/...` 的飞控状态。
- **下游衔接**：本步结档并删文件后，第二步立项构建「动态突发障碍反例场景 + 通信断流/降级统一预注册评测套件（含帕累托前沿与 Wilcoxon/CI 统计流水线）」。
