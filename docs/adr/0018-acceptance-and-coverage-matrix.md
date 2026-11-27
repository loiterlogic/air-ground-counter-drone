<a id="top"></a>
# 验收判定与整链覆盖矩阵

> **结论**：回合 PASS 必须**三层全过**（完整性 / 命题 / 指标有效性），只匹配终态字符串不算通过；缺数据不剔分母、空集合不以 0 冒充；声明轴必须有**承载者登记**，无承载即拒绝运行；未执行的轴一律如实标 `uncovered` / `not_carried`。

## Status

accepted（2026-11-02）

## 背景

三类「绿灯不可信」同时存在：

- **跑批器假绿**：回合判定只看终态字符串，`started` / 缺摘要 / 子进程退出码 / 指标有效性都不进入 PASS；缺摘要的回合被剔出均值分母，空集合返回 0；按状态字符串等待**无本 run 关联**；`SIGKILL` 后无 `wait` 确认。
- **整链范围被夸大**：批量入口跑的是**轻量栈**（任务层 + 裁决器，无飞控 / 空中链路），却把「期望终态匹配」呈现为整链完成；「轻量通过」可能被误读为「整链 / GUI 验收」。
- **声明轴未执行**：场景登记了运动 / 障碍 / 感知 / 结局各轴，但运行参数没有对应实验因子——名义十几场景可能实为少量配置变种。

三者的共同后果是：**「PASS」不再意味着证据成立**。

## 决策

### (a) 三层验收判定，全必过方 PASS

`classify_acceptance_layers(result)` 输出三层布尔：

- **完整性层**：`started` **且** 子进程退出已确认 **且** 摘要存在 **且** 与本 run 关联（run 身份 + 终态窗口）；
- **命题层**：期望终态与期望原因均匹配；
- **指标层**：各指标为**有效数值**（非空 / 非「不适用」）。

`pass = 完整性 ∧ 命题 ∧ 指标`；只匹配终态**不再**单独决定 PASS。`main` 退出码以 `pass_count == n_episodes`（且 `n_episodes > 0`）为准。这就是**完整性硬门**：任一基础设施失败都不允许呈现绿灯。

### (b) 缺摘要 / 空指标集合诚实记账

`summarize_metrics(episodes)`（**不**剔除任何回合）：对每指标统计有效数 / 缺失数 / 缺失比例；均值**仅基于有效样本**；**空有效集合 → 「不适用」**（**不**返回 0）。新增指标完整性块承载完整性与缺失比例；失败场景如实列出（不含 `unsupported` 回合）。

### (c) 同一 run 关联与进程组回收

- **摘要唯一 id**：沿用 run 身份校验；**新增**终态窗口校验：记录**首个终态观测的墙钟时刻**，要求终态在**本次 start 调用之后**观测（越窗终态 = 旧回合污染）；未达终态记通过。
- **受限进程组回收 + 等待确认**：`pgid` 在启动子进程后即取（防 leader 先死无法反查组）；发中断信号 → 等待 → **无论 launch 是否已退，都补发强制信号**清理忽略中断的游离子进程 → 再等待 → 轮询至整组回收。仅回收**本 run 的进程组**（子进程 `start_new_session=True`）；**不**匹配裸名、**不**杀其它会话、**不**用 `rm -rf`。用 `wait` 取代固定 `sleep`——启动器在中断下先关闭节点（落盘摘要）再退出，故 `wait` 返回即摘要已落盘。
- **就绪门槛 = 服务就绪 + 真值新鲜**：要求起始服务就绪**且**车 / 目标真值旁路新鲜。原因：复位前置要求真值年龄在门限内，仅看服务存在会让 start 早于桥就绪 → 真值过期 → 重试耗尽 → 假 infra。**不以固定 `sleep` 代就绪**。

### (d) 覆盖矩阵：backend / mode × 各轴，逐轴标注

以「后端 × 模式 × 任务起始 × 己方接管 × 目标运动 × 真实终态」构造覆盖矩阵；每格标 **covered / uncovered / not_applicable** + **evidence 出处**（产物路径 / 源文件事实）+ 未覆盖的**如实原因**。矩阵由静态核验源文件（后端能力列）+ 读产物生成并落盘。

- **后端能力列**（源文件事实）：轻量 = 零飞控实例 / 零 agent / 无空中节点 / 无接管服务端；完整 = 双飞控实例 / 双 agent / 四个空中节点 / 有接管服务端。
- **未执行轴一律标 uncovered 并写明原因**；「己方接管」在轻量栈为 **not_applicable**（源事实：不含空中链路），**不**以命名推定已覆盖。

### (e) 同一 run 因果记录（探针，非节点代码）

探针在**已运行**的整链上执行，在**同一 run**（同 run_id、同进程时间线）回答五个问题：己方接管前控制器是谁、调交接服务后是否翻转、起始服务是否 OK、是否到达任一终态（墙钟看门狗、超时如实记未到达）、以及全程时间线（墙钟时刻 + 仿真时刻）。产物含因果记录（接管前后 / 目标运动分类 / 链路中断 / 终态名称与原因 / 是否到达）、装备事实（双实例配置 / agent 数 / 目标机 armed 与模式）与「整链是否执行」。**所有布尔均取自真实观测**，**不**伪造。

### (f) pass 命题化：pass 与明确验收命题强绑定

- 跑批器：每 episode 与批次报告加**后端标注**与**启动入口**；每 episode 加 `proposition`（由期望终态 / 原因 / 后端生成，例如「轻量栈在场景 X 达某终态（**非整链 / 非 GUI 验收**）」）与 `pass`（= 期望匹配 **且** 后端已标注）；报告加覆盖汇总块。
- 探针产物同样给 `proposition` 与 `pass`。
- **不**把「期望字符串匹配」自动等价为整链 / GUI 验收。

### (g) 轴 → 承载者登记与启动时校验

新增承载者登记文件，逐轴值映射到承载它的**节点 / 参数 / 文件**，并标 `supported` 与 `requires_air_link`：

- **目标运动** `static|linear|maneuver` → 目标机驱动（需空中链路）；
- **障碍** `none|static` → 按所选地图的几何派生，只用于运行覆盖登记；`dynamic` → `supported: false`；
- **感知** 三档 → 曾由融合节点 + 传感器通道文件承载；该节点与整条轴**已删除**（档位行为本就相同），登记一并移除（台账见[路线分支治理](../conventions/路线分支治理.md#rule)、[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)）；
- **结局** → 任务层（+ 链路中断监测节点）。

场景以 `support_status`（`supported` / `unsupported:<axis>`）登记完整配置是否有承载者。

**启动时校验 + 显式拒绝运行**：顶层 launch 对每个声明轴值查承载者登记；**无登记 / `supported:false` / `unsupported:<axis>` → 拒绝运行**并给出显式原因。**SHALL NOT** 以命名当执行。

**感知层不得合并成一句「感知通过」**：`perception_path` 恒为 `truth` 之后，
`/agc/targets`（`gt_adapter`，[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)）与
`/agc/map`（nadir 分割 + 深度）是**两条不同链路**，其可用性必须分别命题、分别记账
（跑批器落 `perception_evidence`，`definition_version = perception_evidence_v1`）：

| 命题 | 有承载时的量 | 无承载时 |
|---|---|---|
| 目标链路：真值通道的**时序契约** | `target_obs_latency_s` 的 p50 / p95 / max（+ 声明档的丢包率） | — |
| 目标链路：**检测能力** | 本仓**不做**目标识别 ⇒ 恒 `not_carried` | 不得记 `passed` |
| 障碍链路：**重建质量** | `set_iou_p50` / `boundary_jitter_p90_m` / `instance_drift_p50_m`（[ADR-0060](0060-static-navigation-performance-metrics.md#top) 口径，证据层而非规划层） | 无质量产物即 `not_carried` |

**不得**拿障碍源的到达节拍（`obstacles.msgs` / `gap_p50_s`）或 `/agc/map` 的占据格数冒充重建质量——
那是链路连通性，不是质量。缺质量产物时按本节 (g) 的 `not_carried` 纪律如实登记，
报告里必须能看出"这一项没测"，而不是让它混进"三层全过"。

### (h) 正负对照的承载实现

- **障碍**：选 `empty_field` 得到无障碍对照，选 `yard` 等带障碍地图得到完整障碍。Gazebo、感知、复位与空中自避障共用所选地图的几何。[ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)
- **目标运动**：整链由目标机驱动承载；空中节点参数改为「基参 + 场景覆盖**合并后注入**」（不再是独立配置文件）。

### (i) 运行时证据与「实际 == 声明」

顶层 launch 生成场景清单（声明轴 + 承载者 + 状态 + 实际生效参数 / 文件 + 断言 + 支持状态），经参数**单一注入**给运行日志并拷入 run 的 `config/`。launch 内**断言**实际生效参数 == 声明轴，不符即拒绝运行。

**轻量栈覆盖账本 `not_carried`**：承载者需空中链路而后端为轻量栈时，运动轴与感知轴在清单与报告中标 **`not_carried`**；跑批器对 `unsupported` 场景**拒绝运行**（跳过并记原因）。**不**把轻量栈的声明轴谎称为已执行。

### (j) 未覆盖轴的边界

- 只在 run 产物（报告 / 探针 / 覆盖矩阵）如实标注后端与模式，**不改**契约文字；headless 产物**只作辅助证据**，定性验收仍需 GUI 材料。
- 新增的仅为**非 ROS 接口**的 run 产物与**只读**探针；配套事件仍是标准消息型的**非命令者**话题；命中话题取值仍恰为单一标签；**未**新增第二 ROS 命令者；冻结 9 消息字段 / 顺序**未改**。
- 验收脚本：轻量 → 整链 → 核查三阶段；轴承载者核查（实跑各障碍 / 运动 / 感知档，采集清单与「无实体世界生成」产物，验证 `dynamic` 拒绝运行）；三层判定核查（三层判定 / 缺摘要 / 空集合 / 报告三层全过 / 脚本卫生 / 9 消息 ABI）。

## 不做什么

- **不**把「期望字符串匹配」当整链 / GUI 验收；**不**把轻量栈声明轴谎称为已执行。
- **不**改契约文字以允许 headless 验收（属契约裁定，非本批）。
- **不**把整链整段纳入批量跑批器（需双飞控，成本高）；改用**同一 run 探针**补证。
- **不**为动态障碍新建执行节点、**不**改世界物理；显式 `unsupported` 更诚实。
- **不**剔除缺摘要回合的分母，**不**以 0 冒充空集合。
- **不**用裸名 `pkill` / `rm -rf`；**不**改冻结 9 消息 ABI、**不**新增第二 ROS 命令者。
- **继续只看终态字符串匹配** —— 被否：缺摘要 / 缺日志 / 基础设施失败仍可假绿。
- **缺摘要剔除分母** —— 被否：选择性减少分母会系统性抬高成功率。
- **仅看状态字符串等待终态** —— 被否：无法区分本回合终态与旧回合污染。
- **中断后固定 `sleep` 再强杀** —— 被否：不确认退出，且固定等待非就绪协议。
- **维持现状（轻量通过视同整链完成、无后端 / 模式标注）** —— 被否：即整链范围的缺口。
- **仅文档标注、不改参数流** —— 被否：声明轴仍与执行脱节，因果结论仍无效。
- **为动态障碍新建执行节点 / 改世界物理** —— 被否：新增命令者或改物理触红线，且只需如实标注。
- **在场景登记里内联承载者** —— 被否：承载者与场景登记耦合、多场景共享轴值会重复。

## Consequences

- **正面**：回合 PASS 需三层全必过；缺摘要不剔分母且如实报缺失比例；终态以本 episode 窗口关联；进程组每步等待确认；声明轴必有承载者（缺则拒启动）；`dynamic` 明确 `unsupported`；无障碍 / 有障碍与感知各档有真实正负对照；轻量栈未执行轴如实标 `not_carried`；整链证据含起始 OK + 己方接管 + 目标运动 + 链路中断 + 真实终态，且与装备事实同源。
- **代价 / 限制**：新增字段均为 run 产物字段，未改 ABI；轻量栈**仍不执行**运动轴（如实标注，非冒充）；整链感知档的**观测级**证据需双飞控实跑方可产出，本批只保证承载接线与清单落地。
- **未决**：整链跑批器调用（含 GUI / 完整后端）属后续；三层判定的部分用例为**纯函数级**逻辑验证（不跑仿真），已如实标注。

## 代码位置

- 三层判定与度量：`scripts/tools/episode_runner.py`（`classify_acceptance_layers` / `summarize_metrics` / 进程组回收 / `wait_ready`）
- 因果探针：`scripts/tools/` 下的同 run 探针（[ADR-0018](0018-acceptance-and-coverage-matrix.md#top) 描述的 5 问）
- 覆盖矩阵：`scripts/checks/check_coverage_matrix.py`
- 承载者登记与拒绝运行：`src/agc_task/config/scenario_carriers.yaml`、`src/agc_task/launch/main.launch.py`
- 场景清单：`scene_manifest.json`（launch 生成 → `run_logger` 拷入 run `config/`）
- 核查：`scripts/checks/check_runner_acceptance_layers.py`、`check_scene_axis_carriers.py`

## 参考

- 契约：[#hard-constraints](0020-package-boundaries-and-runtime-topology.md#hard-constraints) / [#terminal-semantics](0014-task-fsm-and-scenario-transaction.md#terminal-semantics) / [#params](0020-package-boundaries-and-runtime-topology.md#params) / [#messages](0020-package-boundaries-and-runtime-topology.md#messages)
- 相关决策：[实验产物规范](../conventions/实验产物规范.md#top)（产物与证据纪律）、[ADR-0016](0016-episode-window-and-sample-validity.md#top)（窗口与样本有效性）、[ADR-0014](0014-task-fsm-and-scenario-transaction.md#top)（任务 FSM 与终态）、[ADR-0021](0021-gui-headless-equivalence.md#top)（GUI / headless 等价与平台冻结）、[ADR-0007](0007-scene-geometry-single-source-and-layout.md#top)（场景几何真源）
