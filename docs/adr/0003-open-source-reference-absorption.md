<a id="top"></a>
# 开源参照项目：学习矩阵与边界

> **结论**：方法论来源改为外部只读开源项目（Fast-Planner / EGO-Planner / GCOPTER / RACER / aerial-autonomy-stack / crazyswarm2 / OmniDrones / safe-control-gym），按能力域吸收；**只学方法与结构，不复制代码 / 资产、不引入运行时依赖**；Nav2 不再是范式来源，既有 nav2 组件只保留为离线基线与生命周期工具。

## Status

accepted（2026-11-18；取代 2026-11-02 的 Nav2 范式吸收）

## 背景

此前把 Nav2 当作范式来源，验收矩阵围绕 costmap 分层、planner / controller server、行为树展开。这套范式解决的是**通用 ROS 2 导航集成**，不覆盖本项目真正需要的方法：科研级 UAV 轨迹优化、多机协同规划、快速仿真平台、RL 训练视图与安全约束基准。继续以 Nav2 为范式，会把学习目标降级成通用工程模板，也容易用「类名 / 节点数」冒充吸收。

现改为参照本机只读的外部开源项目（不入库、不构建、不复制）。它们来自活跃的科研小组与工程团队，覆盖本仓的空地协同、轨迹规划、仿真平台与 RL 训练。

## 决策

### (a) 参照集

| 项目 | 定位 | 主要学习点 |
|---|---|---|
| **Fast-Planner** | 快速飞行规划全家桶（RA-L 2019 / ICRA 2020） | B-spline 轨迹表示、拓扑路径、滚动时域重规划、地图管理 |
| **EGO-Planner** | ESDF-free 梯度局部规划器（RA-L 2021） | 无 ESDF 的碰撞代价、梯度更新、机群扩展 |
| **EGO-Planner-Swarm (ROS 2)** | EGO-Planner 的 ROS 2 移植 | ROS 2 原生多机规划工程写法 |
| **GCOPTER** | MINCO 稀疏轨迹 + 几何约束优化（T-RO 2022） | 稀疏轨迹参数化、几何约束、优化求解器组织 |
| **RACER** | 去中心化多机协同探索（T-RO 2023 最佳论文） | 通信受限协调、任务分配、去中心化架构 |
| **aerial-autonomy-stack** | ROS 2 Jazzy + Gazebo Harmonic 仿真栈 | faster-than-real-time、Gymnasium 步进、多实例隔离 |
| **crazyswarm2** | ROS 2 Jazzy 多机工程栈 | 多机命名 / 启动 / CI、生命周期与真实机群接口 |
| **OmniDrones** | Isaac Sim 上的 RL 训练平台（RA-L 2024） | 训练视图、并行环境、平台 / 策略分层 |
| **safe-control-gym** | 安全学习控制基准（RA-L 2022） | 安全约束基准、训练 / 评估协议 |

> 项目名只用于说明学习对象；**不写外部路径、不写链接、不把外部目录当本仓依赖**。RACER 仓库无 LICENSE，任何代码都不得复制；GPL 项目只学思想，不复制实现。

### (b) 按能力域吸收

| 能力域 | 参照 | 吸收什么 | 落点 |
|---|---|---|---|
| 仿真与平台 | aerial-autonomy-stack、crazyswarm2 | ROS 2 Jazzy + Gazebo Harmonic 工程、faster-than-real-time、多实例、启动 / 生命周期 | [ADR-0019](0019-lifecycle-and-startup-robustness.md#top)、[ADR-0038](0038-startup-readiness-gates.md#top) |
| 空中轨迹与规划 | Fast-Planner、EGO-Planner、GCOPTER | B-spline / MINCO 轨迹表示、拓扑路径、ESDF-free 梯度、滚动时域重规划 | [ADR-0008](0008-air-trajectory-and-tracking-calibration.md#top)、[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top) |
| 多机协同与任务 | RACER、EGO-Planner-Swarm | 去中心化协同、通信受限协调、任务分配 | [ADR-0001](0001-project-positioning-and-execution-scope.md#top)、[ADR-0014](0014-task-fsm-and-scenario-transaction.md#top) |
| 地图与感知 | Fast-Planner（map generator）、EGO-Planner | 栅格 / ESDF / 随机地图生成范式、传感器假设 | [ADR-0037](0037-dense-map-random-layout-and-plain-ground.md#top)、[ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top) |
| RL 训练与安全 | OmniDrones、safe-control-gym | 训练视图、Gymnasium 接口、并行环境、安全约束基准 | [ADR-0021](0021-gui-headless-equivalence.md#top)、[ADR-0022](0022-research-propositions-and-decision-rule.md#top) |
| 工程与验证 | aerial-autonomy-stack、crazyswarm2 | 多机 CI、启动编排、可复现实验入口 | [ADR-0029](0029-continuous-validation-layers.md#top)、[ADR-0052](0052-script-single-tree-and-base-lib.md#top) |

吸收是**方法与结构**层面的：可以按论文公式重写、可以按源码结构重组本仓实现；**不得**复制代码、资产、模型、目录命名或尺度。

### (c) 吸收规则

- **先学后做**：新增能力或大改前，先读对应项目的论文与源码，再定本仓方案；不得把「看过项目」当结论。
- **结论写进 ADR**：吸收了什么、为什么适合本仓、边界在哪，写进对应 ADR；**不把外部路径、链接或目录名留在代码 / 文档 / 配置里**。
- **不复用运行时**：外部项目不进入 colcon、不作为依赖、不参与启动；本仓实现必须自持。
- **许可边界**：无 LICENSE 的项目（RACER）不得复制；GPL 项目只学思想，不复制代码。
- **验收看行为**：按实际责任、运行必要性、失败行为验收；不以类名、节点数、引用了几个项目验收。

### (d) Nav2 的当前角色

Nav2 不再是**范式来源**，也不再作为「吸收矩阵」的对照。既有 nav2 组件只保留为**离线基线 / 生命周期工具**：

- 离线对照基线（Navfn planner + 自持 costmap）与 `nav2_lifecycle_manager` 属实现事实，分别由 [ADR-0004](0004-ground-control-rl-primary-and-nav2-safety.md#top)、[ADR-0013](0013-ground-planning-path-contract.md#top)、[ADR-0019](0019-lifecycle-and-startup-robustness.md#top) 约束；
- 不再以 Nav2 的 costmap / planner / controller / 行为树作为新能力的默认范式；
- 不再新增 nav2 组件，除非对应 ADR 明确证明它是当前唯一可行实现。

## 不做什么

- **不**继续用 Nav2 范式矩阵做验收，**不**以 Nav2 为默认学习对象。
- **不**复制外部项目的代码、资产、模型、尺度、目录或命名。
- **不**把外部项目作为运行时依赖、构建依赖或数据源。
- **不**新增 ROS 1 依赖（外部项目中的 ROS 1 实现只读）。
- **不**在 ADR / 代码 / 配置里写外部路径、链接或目录名。
- **不**以类名 / 节点数 / 引用项目数量作为「已吸收」的证据。
- **不**因参照项目而改契约 ABI、唯一执行口语义或[硬约束](0020-package-boundaries-and-runtime-topology.md#hard-constraints)。

## Consequences

- **正面**：学习目标与科研 / 工程问题对齐；轨迹、协同、仿真、RL 各有明确参照；不再用通用导航栈的类名充数。
- **代价 / 限制**：需要读论文与源码，迁移成本高于照抄模板；外部项目多为 ROS 1，只可学思想；不能直接复用实现，短期开发速度更慢。
- **边界**：本仓仍以自研实现为准；参照项目的方法若与本仓契约冲突，以契约与用户裁定为准。

## 代码位置

- 空中轨迹 / 规划吸收：`src/agc_air/src/trajectory_tracker.cpp`、`src/agc_ground/src/hybrid_astar_se2_planner.cpp`
- 地图 / 场景吸收：`scripts/tools/gen_dense_map.py`、`src/agc_sim/launch/world_bringup.launch.py`
- 仿真 / 生命周期吸收：`src/agc_task/launch/main.launch.py`、`src/agc_ground/launch/ground_bringup.launch.py`
- RL 训练 / 评估吸收：`src/agc_rl/agc_rl/`、`src/agc_rl/config/research_prereg.yaml`

## 参考

- 契约：[#hard-constraints](0020-package-boundaries-and-runtime-topology.md#hard-constraints) / [#execution-port](0020-package-boundaries-and-runtime-topology.md#execution-port) / [#messages](0020-package-boundaries-and-runtime-topology.md#messages) / [#params](0020-package-boundaries-and-runtime-topology.md#params)
- 相关决策：[ADR-0004](0004-ground-control-rl-primary-and-nav2-safety.md#top)、[ADR-0013](0013-ground-planning-path-contract.md#top)、[ADR-0019](0019-lifecycle-and-startup-robustness.md#top)、[ADR-0038](0038-startup-readiness-gates.md#top)、[ADR-0048](0048-ground-hybrid-astar-se2-planner.md#top)
- 术语：`GLOSSARY.md` 的「选择性吸收」