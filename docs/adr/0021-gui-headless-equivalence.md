<a id="top"></a>
# GUI/headless 等价、确定性探针、平台冻结与地面 RViz 视觉基线

> **结论**：headless 只可用于规模统计，前提是通过 GUI ↔ headless **等价检验**（95% CI 完全落入 ±δ，禁止用「差异不显著」代替）；当前 gate 为 `not_evaluable_as_specified`，headless 规模统计**未授权**；平台状态为 `conditional` freeze，live 新旧 parity = `not_established`。GUI 侧显示另有地面 RViz 视觉基线（六层分组、语义色板、删除 `Odometry` display、episode 清理以 `/agc/task/episode` 为唯一依据，见 (l)），不改变等价判定口径。

## Status

accepted（2026-11-02，P1 专用等价口径于 2026-11-27 裁定）

## 背景

两件事曾被压在同一条写作里，证据却不可互替：**平台行为对照与冻结**、**修复后科研确证**。前者问「模式差异是否在可接受界限内」，后者须新预注册；用前者的数据回答后者，等于把探索性观察当确证。

平台范围的 GUI/headless 等价与 live 对照仍待建立。规模统计按已核验的配置和指标使用 headless。[P1 专用模式等价](#p1-mode-equivalence)覆盖冻结配置下的主指标。

## 决策

<a id="decision"></a>
### (a) 第一出口是可信实验平台，不是算法成果

最小平台产出「语义正确、可复现、可被训练的环境 + 一致的 train / eval 协议」，验收锚 = 同 seed 可复现 / 指标齐全。**RL 算法、网络、奖励、训练步数、论文问题不在入口出口内**（属 [ADR-0022](0022-research-propositions-and-decision-rule.md#top)）。

四件套：obs / action 版本化（`obs_version` + 归一化 + checkpoint 元数据 + 旧版本回放）、train / eval 终止与预算（超时一律失败、infra 单列不吞）、种子分解（spawn / sensor / channel / target / policy / physics 分离 + 派生规则）、单 worker 可重放（多 worker 隔离属 [ADR-0020](0020-package-boundaries-and-runtime-topology.md#multi-worker)）。

训练环境 = 同一 full 栈的参数化「训练视图」，**不建**独立简化训练环境——最致命的一类风险正是 train / eval 语义分叉。每条前置依赖须指向 `run_id` + 验收命题，不以「代码 / ADR 已记录」为满足。并行 / 向量化不在入口范围；包边界不动。

### (b) 两个互不替代的出口

- **出口一：平台行为对照与冻结**：GUI / headless 模式等价（前置）→ 行为事实对照（同场景、同 seed、[硬约束](0020-package-boundaries-and-runtime-topology.md#hard-constraints)的容差、终态语义一致）→ 平台冻结。
- **出口二：修复后科研确证**：在修复后平台上按**新预注册**重新检验科研命题，遵循三态语义与 MME 治理。

本篇定义平台与模式等价规则。[科研确证结果](0022-research-propositions-and-decision-rule.md#m)由研究命题 ADR 记录。

### (c) 模式等价：预声明设计、判定规则与执行闸门

- **pilot 预声明**：`src/agc_rl/config/gui_headless_plan.yaml`（version 1，`frozen_before_runs`，sha256 `3afa82c4…a292`）；P1 `s15_static_none_fov_capture` / `p1_coop` / seed 5、P2 `s08_static_none_nominal_capture` / `p2_rl_high` / seed 0，每场景每模式 5 次；固定 `backend=full`、普通单 worker、`--infra-retries 0`、`--obs-horizon-s 60`、`--timeout 240`、`--ready-timeout-s 180`、`--start-timeout-s 60`；**唯一差异**是 `--mode gui|headless`（gz `-r` vs `-s -r`，ROS 节点图相同），起始模式跨场景相反交替。每次 attempt 新 `run_id`，全部尝试保留（含 mission failure / timeout / infra），不重跑替代、不自动重试。pilot 只估 within-mode 散布与成本，**不是**等价判定。
- **结果口径**：逐 attempt 报终态 / `outcome_class`、active 可见率、active 窗口、首次可见时刻、最小净空、干预段数 / 拍比例 / 时长、RTF、墙钟、硬不变量。超时按契约算 mission 失败并留在分母；infra 单列；率类分母 = mission attempts；未发生事件记 `null` + `occurred=false` + occurrence rate，不插补。
- **判定**：`Δ = GUI − headless`；等价 iff 95% 双侧 CI **完全落入** `[−δ, +δ]`（等价检验，报两个单侧 p）。**禁止**以「差异检验不显著」「CI 覆盖 0」「pilot Δ 小」代替等价。δ 候选锚点：可见率 0.02、率类 0.05、时间 2 s、净空 0.20 m、干预比例 0.05。样本量 `n_per_mode = ceil((z_0.975 + z_0.80)^2 (σ_GUI^2 + σ_headless^2) / (δ − |Δ_pilot|)^2)`，多 co-primary 取最大 n；`|Δ_pilot| ≥ δ` 判为在该 δ 下不可行；成本上限每场景每模式 ≤40 attempts 且每场景正式墙钟 ≤6 h。正式等价设计须在 pilot 后冻结，**不得**在正式结果后回填 / 放宽 δ 或 n。
- **闸门**：**go** = 每场景 / 模式至少 3 个有效 mission attempts、`|Δ_pilot| < δ`、n ≤ 成本上限。**pass** = 全部 co-primary 的 CI 落入 ±δ、secondary 无未解释 material difference、infra 率不高于预声明上限、硬不变量无缺陷 ⇒ 授权 headless 用于规模统计，产物标 `backend` / `mode`，GUI 定性 / 关键场景验收仍保留。**fail / 不可行** = **不**授权，定位模式差异（RTF / 渲染 / 调度 / 启动时序）或改用 GUI 完成验证并记录成本，**不静默切换**。
- **infra 单列**：`cmd_vel_loopback_missing`（ground lifecycle 未 activate、无 shot）是独立 infra 项，**不归因于** GUI / headless 或隔离栈。

### (d) GUI 渲染后端：默认 `auto`，但只是部署默认

`gui_render_backend=auto|d3d12|software`，默认 **`auto`**；只在 GUI（`gz sim -r`）生效，headless 忽略。注入点为 `main.launch.py` → `world_bringup.launch.py` 的 gz 启动前 `SetEnvironmentVariable`，选择逻辑单一来源 `src/agc_sim/launch/gui_render_backend.py`。

- **`auto`**：WSL2（内核串含 `microsoft`/`wsl`）+ `/dev/dxg` + X11（`DISPLAY` 含 `:`）→ 注入 `MESA_LOADER_DRIVER_OVERRIDE=d3d12` + `GALLIUM_DRIVER=d3d12`；原生 Linux 保持系统默认 GL；无 `/dev/dxg` 或非 X11 不强行 D3D12。
- **`d3d12`**：显式强制 Mesa D3D12 + X11（不支持时 GUI 可能起不来）。
- **`software`**：显式强制 llvmpipe（`LIBGL_ALWAYS_SOFTWARE=1` + `MESA_LOADER_DRIVER_OVERRIDE=swrast` + `GALLIUM_DRIVER=llvmpipe`）。

**实际 renderer 必须逐 run 记录**：`episode_runner` 在 GUI 启动前记 OGRE 日志游标，启动后 / 结束后只解析**本 run 窗口内**新增的 `Device Name` / `GL_RENDERER`，写入 `arms.json` 与 `attempts.json`；读取失败 / 轮转 / 多值 → `null` + 状态，**不以批次 `render_backend` 回填**。

### (e) 确定性探针：固定 seed 仍存在执行级散布

对同一场景 / seed / 模式做 n=5 探针（`s15` / `p1_coop` / seed 5 / `backend=full` / `mode=headless`）。冻结判据互斥且先于测量：

| 极差 spread | 判定 |
|---|---|
| `< 0.01` | 分辨率内可重复 |
| `0.01 ≤ spread ≤ 0.27` | **观察到执行级散布** |
| `> 0.27` | 超出参考范围 |
| 样本不足 / 缺测 | 不判定 |

实测：首批 5 个有效 attempt 的 active 可见率极差 **0.0768**，active window 长度极差 **99.8 s**；独立重做批次 infra=0，可见率极差 **0.0710**、窗口长度极差 **33.5 s** ⇒ 两批均为 `execution_level_variability_observed`，方向一致。n=5 是描述性诊断，**不是**等价检验或因果识别，结果不外推到其它场景 / seed / 模式。

**结论**：`δ=0.02` 的等价目标在这套测量规格下停止推进，gate 记为 **`not_evaluable_as_specified`**——**不得**记为平台 fail 或跳过。仅凭窗口差异不能归因为调度，也不能证明某一等价界限在数学上不可达。下一规格候选为同 seed 复现率、或与终态无关的固定窗口 / 更长观测，具体由 (g)(i) 裁定。

<a id="measurement-amendment"></a>
### (f) co-primary 集合的现行口径

co-primary = **固定预算任务机会占比、任务成功率、超时率**；active 可见率降为 secondary（见 (i)）。新规格须先实现新记录器，再预声明新设计、界限、n 与成本；headless 规模统计**不授权**。

<a id="metric"></a>
### (g) 固定预算任务机会的度量口径（**记录器待建**）

> 现行实现中**没有**该记录器。下列口径是该指标**建成后**的规格，正式等价设计须先实现记录器再预声明，不得以规格代替实现。

- `t0` = 首个 `GROUND_APPROACH` 状态转换的仿真时刻；缺少可验证转换则不可计算。
- 固定评估预算 **T=60 仿真秒**，区间 `[t0, t0+T)`；这是**任务机会预算**，**并非**声称所有任务能存活 60 s。
- `τ` = 该任务首个已确认 mission 终态时刻；`I_OPP(t)` = 新鲜目标可见。
- `opp_exposure_s = ∫[t0,t0+T) 1(t<τ) I_OPP(t) dt`；`mission_opportunity_fraction = opp_exposure_s / T`。单回合取值 `[0,1]`，跨回合等权，**禁止**把所有回合拍数合并成总比例。到达 T 仍未终态时**只关闭测量积分**，任务照常继续至场景原有预算。

语义边界：终态后的剩余预算贡献 0；早终态须记录终态证据与 `post_terminal_budget_s`；`ABORTED` / infra 不静默当作正常早终态，须单列原因与可计算性。该指标是「任务结束前累计可见机会占预算的比例」，不是持续跟踪能力——必须联合完整任务成功率与超时率解释，**不能单独用它判断系统优劣**。

### (h) 时间权重、缺测与记录要求

积分必须按**仿真时间**加权，不能把逐拍到数 / `window_s` 当秒数（那是受 timer 频率影响的「采样拍/秒」）。

实现须记录 `t0`、τ、T、逐区间起止仿真时间、各源时间戳与谓词已知性；区间跨新鲜度到期时刻、终态或 T 时必须截断，**不得跨长间隙无限前向保持**。源过期而监听链仍正常是可观测的「不可用」，按既有谓词计 0；logger 掉线、时钟回退、源流 / 终态证据无法核验则属**测量缺失**。

记录 `known_preterminal_s`、`missing_preterminal_s`、`post_terminal_budget_s`，三者须覆盖固定 T，时序或覆盖不一致则拒绝计算。存在未知区间时点估计为 `null` 并给出识别界，**不能删除缺测回合再宣称等价**；**禁止事后决定**。新增指标须用带版本的独立字段，保留 `visibility_metrics` / `episode_window_metrics` 原语义。


### (i) 等价门的指标集合

| 地位 | 指标 | 分母 / 角色 |
|---|---|---|
| co-primary | `mission_opportunity_fraction`（**未实现**） | 固定 60 仿真秒；定义见 (g)。记录器未建，正式等价前须先实现 |
| co-primary | 任务成功率 | 完整任务的全部 mission attempts，含失败；不按结果筛选 |
| co-primary | 超时率 | 同一组全部 mission attempts；超时按既有契约裁决 |
| secondary | active 可见率、首次可见时刻 | 过程解释；不单独宣布等价 |
| 安全 / 完整性门 | 净空、干预、`shield_infeasible_rate`、`reset_failure_rate`、infra / 缺测率 | 沿用原定义；界限须预先声明 |

率类分母是任务数：其**值**依赖终态，其**分母**不依赖成功 / 超时类别。co-primary 之间可以相关，「全部通过」不要求彼此统计独立；只有成功 / 超时两类结果时两率互补，应识别冗余而非当作独立证据。active 可见率降为 secondary 是测量目的裁定，**不能**解释成由某个已观察方差证明任何预算下都不可能等价。

<a id="next"></a>
### (j) 现行出口状态（deferred）

平台冻结的 gate 为 **`not_evaluable_as_specified`**，整体 **`deferred`**。解除阻塞需要：实现并验证 (g)(h) 的记录器 → 预声明新 seed 网格与 seed 内执行重复的建模方式 → 选择等价界限、缺测规则与多指标推断方法 → 重新规划 n 与成本。

<a id="p1-mode-equivalence"></a>
#### P1 主实验的模式等价

- 在[固定的 P1 主条件](0022-research-propositions-and-decision-rule.md#ground-approach-cue)内核验。同一 seed 覆盖两臂和两种模式，共用启动、预算及记录口径。每个模式、臂、seed 组合在冻结的序列中出现一次，全部尝试逐条记账。GUI 用于必要配对和关键场景取证。
- **唯一统计等价门**为同 seed 的 `delta_headless − delta_gui`。每种模式的 `delta` 为 `RMSE(noncoop) − RMSE(coop)`。以完整四元组为单位，双侧 **95% 配对 t 区间**完全落在 **±0.005 m** 内才通过，报告两个单侧 p 值。区间和停跑条件均满足时，可在该冻结运行配置下用 headless 采 P1 σ 与确证样本。[P1 主指标与 0.02 m MME](0022-research-propositions-and-decision-rule.md#ground-approach-cue)
- **任务成功率与超时率逐臂逐模式报告**，列出分子、全部任务尝试分母及模式差。有完整模式配对时同时给出分歧计数。可用的单侧模式任务也进入各自分母。任务超时计为任务失败，infra 单列。率差用于报告。要求率差通过 ±5 个百分点等价门时，即使结果全一致也会超过通用成本上限。两臂 RMSE、净空、安全修正和缺测用于解释运行差异。此规则的证据域为该配置的 P1 主指标。
- 正式派发前用旧数据和同口径代码核算配对方差、功效、缺测余量及墙钟成本。先用已曝光 seed 做短整链核验，确认能够按臂取数。正式核验另行预注册并冻结新种子、顺序、最低完整四元组数、总尝试和墙钟上限。按冻结序列执行，结批后一次性计算区间。
- 现行 P1 配置的模式等价已通过。9 个完整四元组的 95% CI 为 [−0.003289, +0.002404] m。[配对证据](../../experiments/cooperative-air-tracking/README.md#p1-rmse-mode-equivalence)

<a id="p1-mode-stop"></a>
##### P1 等价的停跑条件

- **逐次检查**。每个组合结束并记录证据后，先查硬约束、运行身份、产物和清场。实际模式或臂配置错误、障碍或安全不变量失效、并发或串场、清场失败、任务数据无法与本回合关联，或任务尝试缺少可用主指标或完整的 60 s 主窗口，立即停报。完整窗口同时看 runner 观测到期和 logger 的仿真时钟达到 `window_start_s + window_s`。可见率末次采样落在窗口结束前的标记用于辅助诊断。
- **infra 容量**。预注册上限为每模式全部实际尝试的 **10%**。在途每次按该模式冻结的最大尝试数计算还能容忍的 infra 数。如果已超过该数，或扣除已无法补齐的 seed 后，完整四元组低于预注册最低数已不可避免，立即停报。结批用每模式实际尝试数验算 10%。infra 失败保留并使对应四元组缺失，任务超时也保留。窗口有效的任务成功、失败和超时均照常纳入配对主量与逐臂率。
- **预算与判定**。执行上限为冻结序列、每模式最多 40 次尝试且总墙钟最多 6 h。每次启动前检查剩余预算，以外层墙钟截止时间约束回合。触发停跑、完整四元组不足或 infra 超限时记 `not_evaluable_as_specified`。完整性达标后，区间未落入界限记等价未证成。所有尝试按原序列保留，禁止以重跑替换失败或按中间区间提前收工。

<a id="freeze"></a>
### (k) 平台冻结

平台状态 = **`conditional` freeze**：契约与可比行为事实冻结；live 对照 = `not_established`。

**冻结范围**：9 消息 / 服务、命名空间、坐标系（`agc_world` ENU）、终态语义、唯一执行口、安全层、[硬约束](0020-package-boundaries-and-runtime-topology.md#hard-constraints)。

**可比行为事实**：① `/agc/` 命名空间、`agc_world` 唯一基准、`drone/base_link` / `car/base_link`（禁止裸 `base_link`）；② 单一任务状态机，`TRACKING_SUCCESS` = 「抵近并持续跟踪」；③ 超时一律算失败，只有显式完成才算成功；④ 每 episode 轨迹相位复位到 t=0、`/use_sim_time=true`；⑤ 评估报告含 `shield_infeasible_rate` / `reset_failure_rate`；⑥ 尝试记账 `attempted = valid_task + infra_failure + aborted`、`valid_task = tracking_success + mission_failure`，固定样例不代表总体成功率。

`gui_render_backend=auto` 是**部署默认、非冻结条件**——冻结的是**选择逻辑**与「实际 renderer 必须逐 run 记录」这一证据要求。

**重新开启条件**：若获得可运行对照平台或可信对照 run 产物，另立对照任务按同场景 / 同 seed / 同口径重做。

<a id="rviz"></a>
### (l) 地面 RViz 视觉基线：六层分组、语义色板与 episode 边界

- 背景浅灰 `#EEF1F4`；色板各只有一个维护点（Marker 值在 `viz_markers.py` 常量、原生图层色在 `.rviz`，两处不复制）：活动路径 `#005DB8`（线宽 0.18、`Pose Style: None`）、历史轨迹 `#647784`、地面车 `#006F68`、己方 UAV `#51478E`、目标 UAV `#AA3746`（显示尺度 4.7 vs 4.0）、扫描点 `#9A5BC4`、静态几何 `#6B7887`、作业区边界 `#3E4650`；类别不只靠颜色，线宽 / 明度 / mesh 轮廓共同承担。
- 六组固定顺序：`World / Frame`（Grid 低对比、默认关；Axes 不在此组）、`Map / Risk`（`/agc/map`、`Draw Behind: true`、Alpha **0.72**，加默认开启的 `/agc/viz/markers/static`、alpha 0.45）、`Planning`（`/agc/ground/path`）、`Vehicles`（`/agc/viz/markers`）、`Sensing`（`/agc/ground/scan`）、`Evidence / Debug`（组级默认关，含 Axes、`/agc/map/evidence`）；Fixed Frame `map`，保存正俯视 / 斜视 3/4 / 近景跟随三个视角。
- **删除 `rviz_default_plugins/Odometry` 整条**（不是改 `Keep`）：`/agc/ground/odom` 话题保留（位姿输入），历史轨迹只由 `car_path` 单一 Marker 表达；任何 Pose / TF 箭头 display 不得进默认 preset，三机各一个模型 marker。
- episode 清理唯一依据 `/agc/task/episode`（`Int32`、transient_local，仅 start / reset 成功后递增）：值变即清 `car_path`，并显式 `DELETE` 旧 `(car_path, 1)` 与 `target_*_body`；**不用**"收到 odom"、**不用**时间倒退判断（暂停 / 跳时 / 晚订阅都会误判）。静态几何走独立 latched 发布器，晚订阅可重建。
- 可视化只读：清轨迹 / 删 marker 只走可视化输出，不向控制或规划话题发假路径 / 空速度；契约测试 `scripts/checks/self/test_rviz_config_contract.py`、`test_viz_markers_style.py` 锁死以上取值与「旧高饱和配色不得回流」。

## 不做什么

- 全平台冻结与在线 RL 保持 `deferred`。P1 的 headless 授权范围见[专用模式等价](#p1-mode-equivalence)。
- **不**把 `not_evaluable_as_specified` 记为平台 fail 或跳过；**不**用「不显著」代替「等价」。
- **不**在正式结果后回填 / 放宽 δ、n 或窗口长度；**不**删除缺测回合再宣称等价。
- **不**冒充对照等价通过；**不**把历史固定样例当总体成功率。
- **不**以 `auto` 代表 GPU 生效；**不**以批次 `render_backend` 回填逐 run renderer；**不**把 infra 归因于模式或隔离栈。
- **不**在入口阶段引入 vectorize / 重构包边界；**不**为直接绑定算法或论文成果写隐式 ADR。
- **直接绑定算法 / 论文成果** —— 被否：主线是系统论文、RL 为手段，会把未定科研问题写成隐式 ADR。
- **另建专用训练环境** —— 被否：语义分叉 + 转移验证成本高。
- **前置以「ADR 已记录」为准** —— 被否：与「实现已改 ≠ 证据已复现」矛盾。
- **用单次 GUI/headless 对比代替等价检验** —— 被否：n=1 的成功 GUI 已实测不可复现，「不显著」不能顶替等价。
- **继续硬跑正式等价** —— 被否：修正后 pilot 仍 `feasible=false`，应先做范围裁定。
- **以历史固定样例充当对照** —— 被否：无同场景 / 同 seed / 同中间件控制变量；范围缩为条件冻结。

## Consequences

- **正面**：两个问题不再混用证据；等价判定从「单次对比」升级为预声明等价检验；headless 规模统计有明确授权条件；infra 不再被误读为模式效应；平台冻结有明确的可比行为事实。
- **代价 / 限制**：pilot 至少 20 次整链 run，正式等价可能需要更多；GUI 墙钟与环境噪声可能使等价不可判定，需回退到 GUI 验证并记录成本；原始 live 对照目标未达成。
- **风险**：conditional freeze 容易被误读成「本平台已通过」——相关记录必须显式写 `not_established`。
- **已知混杂（已处理）**：默认 GUI 曾走 llvmpipe 软件渲染（`gz sim` CPU 267–281% vs headless 22%），强制 D3D12 + X11 后为真实 GPU、RTF 0.80–0.87；Wayland + D3D12 失败，本机 GPU-GUI 只能走 X11。软件渲染 + CPU 争抢是**已确认的性能混杂**，故修正前 pilot 的 `mode` 变量同时混入「渲染后端 + CPU 负载」，其数值不能用于冻结 δ / n，也不能读作语义不等价。
- **验证**：`scripts/checks/self/test_gui_headless_pilot.py`（预声明顺序、attempt 分类、未发生事件、等价判定、`--dry-run`）；`scripts/checks/self/test_gui_renderer_evidence.py`（逐 run renderer 证据）；`scripts/checks/self/test_gui_render_backend.py`（后端选择逻辑）。

## 代码位置

- 预声明与流程：`src/agc_rl/config/gui_headless_plan.yaml`、`gui_headless_gpu_plan.yaml`
- 渲染后端选择：`src/agc_sim/launch/gui_render_backend.py`
- 逐 run renderer 证据：`scripts/tools/gui_renderer_evidence.py`（snapshot + probe）
- 记录器与判定：`scripts/tools/episode_runner.py`、`src/agc_rl/agc_rl/`（obs / 终止 / 种子）

## 参考

- 契约：[#hard-constraints](0020-package-boundaries-and-runtime-topology.md#hard-constraints)、[#terminal-semantics](0014-task-fsm-and-scenario-transaction.md#terminal-semantics)、[#execution-port](0020-package-boundaries-and-runtime-topology.md#execution-port)
- 相关决策：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#multi-worker)、[ADR-0022](0022-research-propositions-and-decision-rule.md#top)、[ADR-0022](0022-research-propositions-and-decision-rule.md#top)、[ADR-0027](0027-uxrce-startup-reproducibility.md#top)、[实验产物规范](../conventions/实验产物规范.md#top)、[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)、[ADR-0025](0025-publishing-boundary-and-retirement.md#top)
