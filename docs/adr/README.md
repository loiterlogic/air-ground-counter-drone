<a id="adr-index"></a>
# ADR 索引（自动生成）

> **本文件由 `scripts/tools/adr_index.py` 生成，请勿手改**；改了会被 `--check` 抓到。
> 规则：编号与标题取自文件名与一级标题，`Status` 与「结论」取自各篇正文，**不推断、不改写**。
> 用法：查决策先扫本表 → 只打开命中的 1–2 篇；**不要**靠 `grep` 全目录。
> 全量决策仍以各 ADR 正文为准；本表只是索引。状态与写法见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)。
> 本索引列出全部现行文件；被并入的编号留空、不重用，历史与合并关系由 git 回答。
> **新裁定优先并进现有 ADR 并压缩重写，不单开一页**（并入即删页；写法与并入见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)）。ADR 随主题增长，不随裁定次数增长。

## 怎么用

- 查决策先扫本表，再打开命中的 1–2 篇；写法与提案规则见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)。
- `Status` 与「结论」是正文摘录（不推断）；`accepted` 表示决策有效，不代表实施完成；`deferred` 不等于废止。

## 统计

- 合计 **38** 篇：`accepted` 34 篇、`deferred` 0 篇、其它 4 篇

## 索引表

| 编号 | 标题 | Status | 结论 |
|---|---|---|---|
| [0001](./0001-project-positioning-and-execution-scope.md) | 项目定位：纯仿真交付与研究主线 | accepted（2026-11-02） | 交付物是本仓库本身（软著 / 仿真平台 / 论文共用一套代码与产物）；纯仿真（GZ Sim + PX4 SITL）是唯一验收环境；研究主线是空… |
| [0002](./0002-docs-source-of-truth-and-reference-discipline.md) | 文档真源与引用纪律 | accepted（2026-11-17） | 每类信息只有一个家；文档只写当前态、历史交给 git；跨文档引用只用稳定锚点与 ADR 编号，不维护第二状态表与旧编号映射。 |
| [0003](./0003-open-source-reference-absorption.md) | 开源参照项目：学习矩阵与边界 | accepted（2026-11-18；参照集于 2026-11-21 收敛并增补，用户裁定） | 方法论来源改为外部只读开源项目（Fast-Planner / GCOPTER / RACER / aerial-autonomy-stack… |
| [0004](./0004-ground-control-stack-and-shared-control-lib.md) | 地面控制栈：策略执行、自研安全层与共享控制库 | accepted（2026-11-18） | 地面唯一执行口前由自研安全层兜底；策略层只写 `cmd_vel_raw`；跨域跟踪能力只在 `agc_control` 实现一次；动作左右符号… |
| [0005](./0005-px4-toolchain-and-link.md) | PX4 工具链：uXRCE-DDS 链路、本体依赖与 pin 清单 | accepted（2026-11-02） | 空中链路用 Micro-XRCE-DDS Agent + `px4_msgs` 直连 uORB（弃 MAVROS）；PX4 本体作 `tool… |
| [0007](./0007-scene-geometry-single-source-and-layout.md) | 场景几何单一真源、布局范式与物理驱动 | accepted（2026-11-02） | 各地图 YAML 是几何与飞行高度的真源，各域从中派生并校验。`yard` 与 `empty_field` 用于日常使用，`sparse_ma… |
| [0009](./0009-perception-truth-derived-and-vision-path.md) | 感知口径：真值派生与能力边界 | accepted（2026-11-02） | 目标指示一律是**真值派生 + 通道模型**（不是真实视觉 / 雷达检测）；真值目标指示带**六类不确定性**，且**置信度与精度必须解耦**… |
| [0010](./0010-safety-thresholds-and-failsafe.md) | 安全阈值、末端失效停车与安全屏障 | accepted（2026-11-02） | 三档距离的顺序是不变量、绝对值按实测动力学标定；末端执行口内建失效停车；不可行率区分代理口径与真实接触；空中参考须联合且扫掠安全，无解时显式… |
| [0013](./0013-ground-planning-path-contract.md) | 地面路径契约：绑定、失效停车与路径输入缝 | accepted（2026-11-18） | 路径绑定三元组（目标 / 地图签名 / 时限）决定重规划；失效即零速、不得沿用旧路径；质量门自研且禁止隐式回退到 goal-only。 |
| [0014](./0014-task-fsm-and-scenario-transaction.md) | 任务 FSM、起始事务与终态锁存 | accepted（2026-11-02） | 起始事务不阻塞节点、门禁绑定复位后的新鲜数据；复位是原子事务、失败即回滚；命令幂等且终态锁存到 episode。 |
| [0015](./0015-link-loss-authorization-and-confirmation.md) | 链路中断：单一授权、真实确认与因子分离 | accepted（2026-11-02） | 链路中断授权只由一处裁决（命令合法 ∧ 包络新鲜），注入执行者只消费已校验事件；授权、发送、回执单独都不算成功，只有真实状态持续达标才确认。 |
| [0016](./0016-episode-window-and-sample-validity.md) | episode 窗口统计与有效样本掩码 | accepted（2026-11-02） | 统计窗口按 episode 事件分段；陈旧或缺数据不得冒充有效，无数据时输出「不适用」而非 0；结算事件与驻留判据共用同一 episode 身… |
| [0018](./0018-acceptance-and-coverage-matrix.md) | 验收判定与整链覆盖矩阵 | accepted（2026-11-02） | 回合 PASS 必须**三层全过**（完整性 / 命题 / 指标有效性），只匹配终态字符串不算通过；缺数据不剔分母、空集合不以 0 冒充；声明… |
| [0020](./0020-package-boundaries-and-runtime-topology.md) | 包边界、语言选型与运行拓扑 | accepted（2026-11-02） | 机队扩展须保留默认接口和地面唯一执行口；冻结 9 消息 ABI，版本化扩展另行校验。语言按域固定、依赖分层、导出承诺等于安装产物；`main.… |
| [0021](./0021-gui-headless-equivalence.md) | GUI/headless 等价、确定性探针、平台冻结与地面 RViz 视觉基线 | accepted（2026-11-02，P1 专用等价口径于 2026-11-27 裁定） | headless 只可用于规模统计，前提是通过 GUI ↔ headless **等价检验**（95% CI 完全落入 ±δ，禁止用「差异不显… |
| [0022](./0022-research-propositions-and-decision-rule.md) | 科研命题、度量口径与判定规则 | accepted（2026-11-02） | 两条可证伪命题各只有单一自变量；因变量分层多指标、禁止单一成功率；判定用 CI 对最小有意义效应的三态，`inconclusive` 是一等结… |
| [0025](./0025-publishing-boundary-and-retirement.md) | 发布边界：公开仓库只含源码与文档 | accepted（2026-11-02） | 公开仓库只含源码、脚本、测试、文档与工具链索引；实验 run 产物、私人材料与本机参考树不入库；论文方向已立项，但私人材料只在本机、与代码绝对… |
| [0027](./0027-uxrce-startup-reproducibility.md) | uXRCE 启动可复现性：预热、错峰与种子协议 | accepted（2026-11-02） | 启动依赖由可观测事实承载：宿主作用域托管与按归属清场、就绪门驱动错峰、可选预热；种子协议可追溯但不等同整链确定性。 |
| [0029](./0029-continuous-validation-layers.md) | 持续验证：三个回归入口与「负例加严」判定 | accepted（2026-11-04） | 离线冒烟 / 整链回归 / 回归矩阵是三个互不替代的入口，各自有明确触发时机；负例不得只断言终态，必须同时证明「失败原因是看不见」；infra… |
| [0031](./0031-target-motion-and-speed-regime.md) | 目标无人机运动规则与三主体速度体制 | accepted（2026-11-18） | 目标机速度体制仍以 **1.0 m/s** 为参照（三条上界取最小：提前量 1.206、闭合预算 1.011、车名义 1.0）；运动形状新增… |
| [0035](./0035-perception-map-representation-and-unknown-policy.md) | 感知地图：表示、分层与未知空间策略 | accepted（2026-11-09） | 障碍表示 = **足迹点 + log-odds 逐格累积**（不保留框层），`/agc/map` 输出**规划风险分档**（`-1`/`0`/… |
| [0037](./0037-dense-map-random-layout-and-plain-ground.md) | `dense_map` 与 `sparse_map`：压力图定位、随机布局、间距与几何正负例 | accepted（2026-11-10） | `dense_map` 用于压力测试和几何负例。布局为固定种子的随机撒点，最小间距 `2.645 m`、实体数 `486`、撒点区 `70×7… |
| [0038](./0038-startup-readiness-gates.md) | 启动就绪门：以可观测判据替代固定秒数 | accepted（2026-11-10） | 启动依赖只允许由可观测事实承载，固定秒数只作上界或可选下限；实体创建是事务、PX4 由事件链启动、复位失败有界重试。生命周期可重建、bond… |
| [0045](./0045-ground-safety-layer-self-owned.md) | 地面安全层自研：输入契约、判定模型与失效语义 | accepted（2026-11-13） | 地面安全层由本仓自研，规划地图是唯一放行来源（直连 3D 激光仅作单调否决）；判定顺序固定为「输入闸 → 可停性闸 → 方向化走廊定档」，输出… |
| [0048](./0048-ground-hybrid-astar-se2-planner.md) | 地面全局路径规划：Hybrid A* on SE(2) 的四阶段链、双阻挡集与双判据重规划 | accepted（2026-11-14） | 规划器按方法命名（`hybrid_astar_se2_planner`），采用 `IPlanner` + `PlannerRegistry`… |
| [0050](./0050-adr-self-contained-and-proposal-rights.md) | ADR 写作与提案权：精简自足、单一真源与提案权 | accepted（2026-11-17） | ADR 只写决策、原因、接口/不变量与边界（软控 ~120 行，不复述代码与 YAML 参数）；单行 Status，改写现状并删旧细节而非叠补… |
| [0052](./0052-script-single-tree-and-base-lib.md) | 脚本单树与基础库 | accepted（2026-11-17） | 仓库级脚本统一落在 `scripts/` 单树（`lib/`、`checks/`、`run/`、`tools/`、`demo/`、`maps/… |
| [0054](./0054-ground-stuck-recovery-and-bounded-stop.md) | 地面卡死检测与有界恢复：命令源内状态机、非命令型诊断与重算请求、超限锁存 FAILED_STOP | accepted（2026-11-18） | 卡死 = 授权与输入可信、命令要求运动，却在仿真时间 4 s 窗口内净平移 < 0.10 m 且无方向一致的转角进展；先归因（跟踪失配 / 安… |
| [0056](./0056-ground-path-tracking-feedforward-feedback.md) | 地面路径跟踪：消费端现算速度剖面 + Samson 前馈-反馈律（不引 LQR / 不引 Nav2 控制器） | accepted（2026-11-19） | 地面命令源在路径可用时改用「时间参数化前馈 + Samson 指数收敛反馈」的跟踪律：速度剖面由 `pursuit.speed_profile… |
| [0057](./0057-ground-replan-budget-and-lifetime.md) | 地面重规划：端到端预算、路径寿命、锚点拼接与提交门（含拍内快照所有权） | accepted（2026-11-19） | 实时重规划共用**一个**单调墙钟硬预算；同步锁步改用扩展数与迭代数，保留仿真时间提交复核。超预算或复核失败**不发布**、不刷新旧路径戳；`… |
| [0059](./0059-codex-dsh-handoff.md) | Codex、反重力与 dsh 分工及双向插件交接 | accepted（2026-11-20，用户裁定；2026-11-26 并入反重力；2026-11-29 用户裁定拆分执行类/调试类并加回报预算） | Codex 与反重力（Antigravity）同级，负责判断密集的工作（算法、根因、接口与决策）；dsh 负责执行密集的工作（整链仿真、批量实… |
| [0060](./0060-static-navigation-performance-metrics.md) | 静态导航性能指标按可用性、质量、稳定性和资源分别报告 | proposed（2026-11-19） | 感知用证据层三态统计，规划用固定路点与共同复核器比较，安全层并报决策正确性与开销。报告保留分母、样本数、缺失和失败原因。 |
| [0062](./0062-workbench-run-configuration.md) | 工作台：前端目录与运行配置 | accepted（2026-11-21，用户裁定） | 前端源码与网页开发规范在 `workbench_ui/`，服务只经固定 URL 提供静态资源。日常运行由地图、目标运动、实体组合和算法组成。功… |
| [0063](./0063-ground-start-self-occlusion.md) | 地面起步区分自车遮挡与环境未知 | accepted（2026-11-22，用户裁定） | 用曝光时刻的车体位姿与几何包络排除自车点。地面规划和安全层仅对当前车体、其 `0.3536 m` 量化误差带内已占据的细格使用这项证据；带内已… |
| [0064](./0064-dual-source-ground-obstacle-perception.md) | 地面障碍双源感知与单一放行 | accepted（2026-11-29，双源地面障碍感知正式验收全矩阵通过，见 [dual-source-ground-acceptance](../../experiments/dual-source-ground-acceptance/README.md#top)） | 下视深度和车体激光仍是默认地图证据源，分别建图；融合的规划地图是唯一放行来源，直连激光只否决，源失效时限速或停车。双源基线通过全矩阵验收与 M… |
| [0065](./0065-ground-local-controller-and-safety-decoupling.md) | 地面确定性局部避障控制器、安全层减速带解耦与激光射线穿透清除 | proposed（2026-12-01） | 地面侧新增零 ROS 依赖的 20 Hz C++ 确定性局部控制器 `local_dwa_se2`（经 `standalone_node` 与… |
| [0066](./0066-directional-perception-braking-envelope.md) | 方向化感知-制动包络与离散一步前向不变安全集 | proposed（2026-12-04） | 方向化感知-制动包络用常曲率制动管核验地图和直连激光证据。直连激光使用 72 扇区自由域，地图扇区的保守边界可由原始栅格复核。方向化与各向同性… |
| [0067](./0067-cbf-qp-baseline-and-safety-mode-boundary.md) | 外部安全滤波基线边界：独立 `safety_mode` 分流、双圆移位点 CBF-QP 与公式化 `fixed_tuned` | proposed（2026-12-04） | 在地面安全层 ADR-0045 与唯一执行口 ADR-0020 约束下，将共享基础设施闸（Gates ①–⑥、双源活性、实时看门狗、墙钟预算与… |

## 相关

- 文档分层、当前态与引用纪律：[ADR-0002](./0002-docs-source-of-truth-and-reference-discipline.md#top)
- ADR 写法、精简自足与提案权：[ADR-0050](./0050-adr-self-contained-and-proposal-rights.md#top)
- 新增 ADR 的模板：[`.agents/skills/domain-modeling/ADR-FORMAT.md`](../../.agents/skills/domain-modeling/ADR-FORMAT.md)
