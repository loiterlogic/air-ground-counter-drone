# AGC · 空地协同无人机跟踪仿真

> **一句话**：同一世界、同一时钟下，**无人机**与**地面车**协同完成"发现 → 跟踪 → 抵近"任务——
> 空中持续跟踪目标并保持安全间距，地面车自主规划接近，抵达跟踪距离后持续驻留判定成功。

<p align="center">
  <img src="docs/conventions/assets/demo.gif" width="640"
       alt="演示动图：Gazebo 正俯视场景，地面车（绿框）接近橙色高亮目标">
</p>

<p align="center">
  <img src="docs/conventions/assets/demo-terminal.png" width="640"
       alt="终态：TRACKING_SUCCESS（正俯视，橙色为目标、绿框为地面车）">
</p>

纯仿真项目：**ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8) + PX4 SITL**，在原生 Ubuntu 24.04 上开发，容器部署亦面向原生 Linux。
不接实机（见 [已知边界](#已知边界当前能力范围)），全部动力学由 Gazebo 物理引擎计算。

## 这是什么

**问题**：低空小型无人机入侵需要"看得见、追得上、够得着"的闭环。单一平台做不到——
空中平台看得远但停不住，地面平台能停但视野低。

**方案**：把两者放进**同一个仿真世界、同一个时钟**，共享一套任务定义：

| 角色 | 职责 | 包 |
|---|---|---|
| 空中平台（PX4 四旋翼） | 常开跟踪目标、保持安全间距、自身避障 | `agc_air` |
| 地面平台（差速 UGV） | 自主规划接近、**自研**安全层（[ADR-0045](docs/adr/0045-ground-safety-layer-self-owned.md#top)）、RL 主控链路 | `agc_ground` |
| 感知 | 真值派生（目标源：`gt_adapter`，**无几何门控、不分远近**） | `agc_perception` |
| 任务 | 确定性状态机、终态裁决、指标落盘 | `agc_task` |

**默认配置**为 `yard` 上的静止目标与三实体协同。`TRACKING_SUCCESS` 表示抵近并持续跟踪（阶段 A）。
链路中断确认（`CAPTURE_CONFIRMED`）另有终态与判据，见
[终态语义](docs/adr/0014-task-fsm-and-scenario-transaction.md#terminal-semantics)。

## 快速开始

```bash
./run_demo.sh doctor # ① 环境自检（14 项，≤30 s，不启动任何仿真）
./run_demo.sh # ② 跑默认演示（GUI + yard + 静止目标 + 三实体）
./run_demo.sh stop # ③ 停止（另一个终端也可；幂等）
```

前提（三条，缺一不可）：

1. **ROS 2 Jazzy** 已安装（`/opt/ros/jazzy/setup.bash` 存在）；
2. **工作区已构建**：`colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`；
3. **`toolchain/` 已备**：PX4 SITL + uXRCE-DDS Agent。该目录**不纳入版本控制**（`.gitignore` 只放行
   `toolchain/README.md`），新 clone 里是空的—— 按 [toolchain/README](toolchain/README.md) 的
   pin 清单与构建配方自行构建。

> 演示入口按自身位置定位工作区，仓库可放在任意路径；评测产物与 Git 身份也跟随当前仓库。
> 已实测克隆到 `/tmp/agc-r10-clone` 后从零构建并跑到终态。`toolchain/` 仍需按上条单独准备。

> **默认演示需等就绪门通过后才开始动**：`backend:=full` 的 PX4 由就绪门驱动启动，需等实体、ROS 发现图与己方 odom 新鲜
> （[ADR-0027](docs/adr/0027-uxrce-startup-reproducibility.md#top) / [ADR-0038](docs/adr/0038-startup-readiness-gates.md#top)）。
> 原生 Linux 下实测运行就绪约 **12 s**、任务启动约 **25 s**（不同硬件与 GUI 负载下会有波动）。脚本分段打印进度，
> 不是卡死。快速看效果用 `./run_demo.sh --backend lightweight`（几秒起，无空中链路）。

原生 Linux 容器入口、GPU/X11 要求和工具链镜像用法见 [Worker 容器](docker/README.md)。用 `./run_demo.sh --fidelity-preset train_headless` 可选实验性无头锁步档；可用档位、覆盖规则和适用边界见 [仿真运行档](src/agc_sim/README.md#fidelity)。

## 本地仿真工作台

在仿真主机安装 `python3-markdown-it`，然后在图形桌面终端运行 `python3 scripts/demo/workbench.py`，打开
[本地仿真工作台](http://127.0.0.1:8787)。日常运行可直接选择地图、目标运动、实体组合和算法。菜单后部提供功能验证地图与预设。
Gazebo GUI 可开关；GUI 默认启动 RViz，无头默认关闭。命令行可用 `--headless --viz` 显式开启 RViz。工作台显示当前算法与实时诊断，运行结束后可点击生成本次报告。
报告与原始归档位于 `experiments/demo/` 的本次运行目录。用 `--port` 可指定本地端口。
在工作台点击「系统说明」即可阅读 [场景说明书](docs/manuals/scenes.md)、[地图说明书](docs/manuals/maps.md) 与 [目标运动规则说明书](docs/manuals/target-motion.md)。
前端源码位于 `workbench_ui/`，配色见[网页开发规范](workbench_ui/网页开发规范.md#palette)。

## 演示看到什么

终端有 **2 Hz 状态面板**；Gazebo 是**俯视场景图**，目标带 1.2 m 半透明橙色自发光球，一眼可辨。

| 终端面板 | 观众该理解什么 |
|---|---|
| `系统待命` | 还没开始 |
| `无人机搜索中` | 在找目标 |
| `已发现目标` | 看见了 |
| `地面车前往目标` | 正在靠近 |
| `抵近并持续跟踪成功` | **完成**（任务达成） |
| `未能在时限内达成` | 失败，附原因码 |
| `系统故障（非任务失败）` | 环境问题，不算任务失败 |

一次成功演示的真实时间线（`experiments/demo/` 内可查）：

```text
[00:31.0] 整链就绪（start_service / gt / cmd_vel / odom 全新鲜）
[00:42.4] 任务启动 → AIR_SEARCH
[00:42.5] TARGET_ACQUIRED（目标观测新鲜且置信度达标）
[00:42.6] GROUND_APPROACH（地面命令回路闭环，开始接近）
[00:56.1] TRACKING_SUCCESS（目标在 3 m 内持续驻留 3 s，距离 2.5 m）
```

跑完在 `experiments/demo/<时间戳>/` 落：`timeline.txt`（事件流）、`panel.txt`（面板副本）、
`terminal_explanation.txt`（**为什么成功/失败**—— 阈值取本 run 实际生效参数，指标只读
`summary.json`）、`metrics/summary.json`（机器可读指标）。语义见
[实验产物规范](docs/conventions/实验产物规范.md#top)。

真实运行画面（`full + yard + s04`，**自然运行**、正俯视；观测指向臂 = `track`）：

<p align="center">
  <img src="docs/conventions/assets/demo-start.png" width="560" alt="启动：任务开始，无人机搜索">
  <img src="docs/conventions/assets/demo-tracking.png" width="560" alt="跟踪中：地面车接近目标">
</p>
<p align="center">
  <img src="docs/conventions/assets/demo-terminal.png" width="560" alt="终态：TRACKING_SUCCESS，车已抵达目标附近">
</p>

> 三张取自同一次运行的不同时刻（t≈43 s / 55 s / 60 s），**同一尺寸**（831×952），
> 视角一致（skyband 均为 **0.00**，即正俯视）。
> **这些图是 Gazebo 3D 视图**（自然运行、正俯视 85 m）；**状态面板在终端**（2 Hz 面板 +
> `timeline.txt` / `panel.txt`），完整演示视频由用户录制—— 图里看不到状态，不代表系统没在报状态。
> 俯视下车辆位移只有几个像素，细节可放大查看。

## 系统结构

<p align="center">
  <img src="docs/conventions/assets/system-structure.svg" width="820" alt="8 包职责与四类依赖（概览）">
</p>

8 个包按**职责域**切分（不是按进程），依赖按四类分别约束（消息 / 库链接 / 运行组合 / 外部设备）。
上图是**概览**（谁在哪一层、靠什么相连）；**每一类到底有哪几条边**见
[明细图](docs/conventions/assets/system-structure-detail.svg) 与
[包边界 #detail](docs/conventions/包边界.md#detail)。两张图由同一张声明式表生成，
完整职责表与依赖规则见 [包边界](docs/conventions/包边界.md)。

```text
Gazebo（世界 + 车 + 目标 + 相机）
   ⇅ ros_gz 桥（话题 / set_pose 服务）
agc_perception（odom / gt / map 适配）
   ⇅ agc_msgs（9 条消息：唯一公共接口）
agc_task（task_manager 状态机 · run_logger 指标 · 场景复位 · 链路中断包络）
   ⇅
agc_air（PX4 uXRCE-DDS · LQR 跟踪） agc_ground（RL 主控 · Hybrid A* 规划 · 自研 ground_safety_filter）
   ⇊ ⇊
PX4 SITL + uXRCE-DDS Agent /agc/ground/cmd_vel（唯一执行口）
```

## 目录导航

| 路径 | 一行说明 |
|---|---|
| [`src/agc_msgs`](src/agc_msgs) | 9 条消息 / 服务定义，唯一公共接口（叶依赖） |
| [`src/agc_sim`](src/agc_sim) | Gazebo 世界、车 / UAV / 目标模型、`ros_gz` 桥、地图几何真源 |
| [`src/agc_control`](src/agc_control) | 共享控制库：pluginlib 轨迹生成器 + LQR 控制器插件 |
| [`src/agc_air`](src/agc_air) | 空中链路：PX4 uXRCE-DDS、起飞 / 悬停 / 轨迹跟踪 |
| [`src/agc_perception`](src/agc_perception) | 感知：odom / gt（含 bypass）/ map 适配节点 |
| [`src/agc_ground`](src/agc_ground) | 地面导航与安全层：RL 主控、**自研** `ground_safety_filter`（[ADR-0045](docs/adr/0045-ground-safety-layer-self-owned.md#top)） |
| [`src/agc_task`](src/agc_task) | 任务与评估：`task_manager`、`run_logger`、场景、链路中断包络 |
| [RL 接口与采样](src/agc_rl/README.md) | RL 接口（obs / action）、策略推理与可选隔离向量采样 |
| [`run_demo.sh`](run_demo.sh) | 一键入口：`doctor` / 演示 / `stop` / `status` / `test` / `compare` |
| [`scripts/`](scripts/README.md#top-tools) | 长期工程工具（批量实验、证据归档、索引核对） |
| [`scripts/checks/`](scripts/README.md#categories) | 验收核查（带退出码；多数需整链环境） |
| [`docs/plan/`](docs/plan/README.md#plan-index) | **任务计划规则**：临时工作区，写完就删；结论归宿表见该文件 |
| [`docs/adr/`](docs/adr/README.md#adr-index) | 决策记录（编号 / 标题 / 结论索引）；**新裁定优先并进现有 ADR 的一节，能并就不新开页** |
| [`docs/conventions/`](docs/conventions/) | 工程规范：包边界（含结构图）、实验产物、排障速查、第三方许可 |

> ADR 的数量随**主题**增长，不随裁定次数增长：被并入的页**整页删除**、编号留空不重用，宿主末尾记一行《标题》；门槛与写法见 [ADR-0050](docs/adr/0050-adr-self-contained-and-proposal-rights.md#top) (c)(g)。

## 冒烟测试

改完代码先跑这一个命令（**离线、只读、不启仿真、5 分钟内全绿**）：

```bash
./run_demo.sh test
```

默认 9 组工程冒烟，覆盖入口、几何、配置、包边界、消息、Python 离线单测、DDS、工具链和构建类型。`./run_demo.sh test --fast` 按 Git 差异挑选离线门禁；`./run_demo.sh fast` 另做增量编译与受影响 C++ gtest。已有构建产物可用 `./run_demo.sh test --only cpp_unit` 单独运行。

> **它才是回归防线**：`scripts/checks/` 下的核查脚本按运行前提分为纯静态、证据核查与整链仿真三类，分工见 [scripts/README](scripts/README.md#categories)。

## 常见问题

运行期间，`/agc/system/diagnostics` 汇报感知源、地面安全裁决、任务状态和启用的 PX4 链路。需要复盘时可在黑盒录包中查看同一话题。容器入口见 [Worker 容器](docker/README.md)。

高频 8 条（工具链缺失 / 等待 PX4 错峰 / `ROS_DOMAIN_ID` 与发现 / 残留进程 / 图像黑屏 /
冒烟失败排查 / uXRCE participant 长尾 / "成功"到底算什么）见 **[FAQ](docs/faq.md#top)**。
面向开发者的完整判别表见 [整链排障速查](docs/conventions/整链排障速查.md#preflight)。

## 已知边界（当前能力范围）

这些是**当前版本的高层能力边界**（量化指标、标定与各阶段实测详情归对应 ADR 与 `experiments/<campaign>/README.md`，此处不复述过程账）：

1. **纯仿真、无实机验证**：全部结论来自 Gazebo + PX4 SITL 仿真；接口为实机预留但未验证，仿真时序裕度不保证外推至实机（[ADR-0001](docs/adr/0001-project-positioning-and-execution-scope.md#top)）。
2. **无物理载荷判定**：仓库不含发射、弹道或命中判定；`CAPTURE_CONFIRMED` 仅为链路中断经真实 `nav_state` 持续确认的遗留枚举名（[ADR-0015](docs/adr/0015-link-loss-authorization-and-confirmation.md#top)）。
3. **目标感知为真值派生（视觉定位已退役）**：`/agc/targets` 唯一发布者为 `gt_adapter`（无几何门控、不分远近），`perception_path=vision` 与 `air_fusion` 已退役删除；结论仅对下游决策与控制成立，不对目标识别算法成立（[ADR-0009](docs/adr/0009-perception-truth-derived-and-vision-path.md#top)）。`summary.json` 保留历史占位键仅防产物 schema 漂移。
4. **观测指向与单目下视相机边界**：主场景 `custom` 配置下机头指向采用 `track`（消费 `/agc/targets` 感知航迹，非 oracle），默认机型 `gz_agc_x500_nadir` 仅提供正下视障碍观测（详见 [ADR-0010](docs/adr/0010-safety-thresholds-and-failsafe.md#top)、[ADR-0035](docs/adr/0035-perception-map-representation-and-unknown-policy.md#top)）；跨相机机型跟踪动力学影响未量化。
5. **感知地图两层分工与平台互补**。`/agc/map/evidence`（0.25 m）表征证据概率，`/agc/map`（0.5 m）表征规划风险代价（Nav2 消费者须设 `trinary_costmap: false`）。`yard` 跟踪高度 14 m 时，相机正下视在平地的几何视场内切半径约 29.5 m，下视实例候选面积按 0.24 m 等效边长设门槛（默认 768×768 下约 10 像素，不等于检测召回）。车体 3D 激光为灯杆等细杆提供近场观测，实际检测能力待标定。[ADR-0064](docs/adr/0064-dual-source-ground-obstacle-perception.md#top)
6. **地面安全层自研边界**。`ground_safety_filter` 以地图作为放行依据，直连激光可追加否决。单源可用时限速，无可用地图或无有效目标时停车。安全层在感知覆盖内执行制动，横向绕障由规划器负责。[ADR-0045](docs/adr/0045-ground-safety-layer-self-owned.md#top) · [地面安全层说明](src/agc_ground/README.md#top)
7. **可移植性边界**：演示与评测支持克隆到任意路径；`toolchain/`（PX4 SITL + uXRCE-DDS Agent）不入库，新机器须按 [toolchain/README](toolchain/README.md) 自行构建。
8. **机队边界**：轻量拓扑支持同一世界中的一个只读空中观测者、一个静态目标和一辆车。它不是多机协同控制或多车执行能力；[机队契约](docs/adr/0020-package-boundaries-and-runtime-topology.md#fleet)说明准入与接口。

## 文档

| 入口 | 内容 |
|---|---|
| [任务计划规则](docs/plan/README.md#plan-index) | **临时工作区**：结论归宿表与 plan 最小结构 |
| [契约真源](docs/adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints) | 不可变约束、坐标系、终态语义、接口语义（**唯一**约束来源） |
| [ADR 索引](docs/adr/README.md#adr-index) | 全部决策的编号 / 标题 / 状态 / 结论 |
| [包边界](docs/conventions/包边界.md) | 8 包职责、四类依赖方向、接口与测试分层 |
| [FAQ](docs/faq.md#top) | 新人高频 8 条症状与处置 |
| [实验产物规范](docs/conventions/实验产物规范.md#top) | 实验落点、命名、收录、证据归档与演示语义 |
| [整链排障速查](docs/conventions/整链排障速查.md#preflight) | 故障判别顺序与处置（面向开发者） |
| [交接工作区](.handoff/README.md#top) | Codex / 反重力与 dsh 分工、任务单与结果模板 |

> README **不复述**契约条款，只给链接（[ADR-0002](docs/adr/0002-docs-source-of-truth-and-reference-discipline.md#top)：
> 每类信息只有一个家，下游只引用）。要改约束请改契约真源，不要改这里。

## 许可与第三方资产

第三方资产（PX4、`px4_msgs`、Nav2、Gazebo、地图纹理）的来源、版本 pin、许可与哈希清单见
[ADR-0005](docs/adr/0005-px4-toolchain-and-link.md#top) 与
[第三方资产与许可](docs/conventions/第三方资产与许可.md)。
