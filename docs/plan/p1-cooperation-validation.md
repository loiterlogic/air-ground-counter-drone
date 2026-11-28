# P1 协同收益确证计划

## 状态

P1 已完成并归档。seed 253–261 的 9 个独立配对给出 `falsified`。配对 RMSE 收益均值 −0.000582 m，95% CI [−0.002360, +0.001196] m，区间上限低于 0.02 m。全部 18 次任务成功且主窗完整。[正式裁定](../adr/0022-research-propositions-and-decision-rule.md#m) · [确证报告](../../experiments/cooperative-air-tracking/20261128-p1-cooperation-confirmatory/metrics/report.md)

<a id="tracking-milestone-baseline"></a>
## 空中跟随阶段基线

- 将确证批次的 `fd4d248` 作为阶段基线。空中跟随复测沿用固定 60 s 的水平参考误差 RMSE。选用默认关闭地面抵近提示所对应的 `noncoop` 作为固定对照配置。seed 253–261 的九次任务均成功，平均 RMSE 为 **0.038395 m**，范围 **0.036087–0.040694 m**。逐 seed 数值和两臂数据保存在[确证账本与判定](../../experiments/cooperative-air-tracking/20261128-p1-cooperation-confirmatory/metrics/guard/verdict.json)。
- 下一大阶段完成后，以冻结的 `yard`、`irregular`、`full`、独立跟踪臂、观测窗和 seed 运行升级版本。按同 seed 报告基线与升级版 RMSE 的差值和区间，并并列成功率、超时、缺测及安全观测。使用 headless 时核对升级版的运行配置是否仍在已验证等价范围内。[阶段复测口径](../adr/0022-research-propositions-and-decision-rule.md#tracking-milestone-repeat) · [原始运行配置](../../experiments/cooperative-air-tracking/20261128-p1-cooperation-confirmatory/config/preregistration.json)

## 目标与范围

先收口地面规划工作区，固定通过回归的代码基线，再验证 P1 两臂的测量可比性、估计配对差标准差 σ，最后按预注册完成确证。地面规划以现行单次 Hybrid A* 和已完成的等预算消融为交接依据。[地面规划裁定](../adr/0048-ground-hybrid-astar-se2-planner.md) · [等预算收口](../../experiments/ground-dual-channel-search/README.md#adaptation-completion)

## 执行顺序与出口

| 顺序 | 工作 | 出口判据 |
|---|---|---|
| 1 | 审查现有改动，按依赖拆为算法登记、跟踪器、实验结论及文档提交。联动的接口和调用方随同一提交。 | 提交前跑 `scripts/run/run_smoke.py`、`scripts/tools/adr_index.py --check` 和 `colcon build`、`colcon test`、`colcon test-result --all --verbose`。记录结果与基线 SHA，工作区在纳入本计划后干净。 |
| 2 | 固定合规两臂和共同条件后，交 dsh 做少量完整配对，核对共同参考的语义、窗口覆盖、时间戳配对和限幅对差值的影响。 | 两臂均能在同一口径下得到有效 RMSE。报告逐对差值、样本数、配对时差、误差分位数，以及上限附近和远离上限的误差分布。有可观测的限幅信号时，按限幅状态分层并说明各层贡献。若现口径由限幅支配，先定新口径和版本，再用隔离种子重做验证。 |
| 3 | 指标通过核验后，交 dsh 做 σ 预实验。使用同场景、同 seed 和共同外生随机流配对，报告 `RMSE(非协同) − RMSE(协同)` 的样本标准差。 | `experiments/` 下有逐对原始数据、有效配对数、失败及基础设施异常、代码和配置身份、σ 与依 [ADR-0022](../adr/0022-research-propositions-and-decision-rule.md) (g) 得出的 N。记录所用 α、目标功效、独立规划效应及其高于 0.02 m 的余量。若规划效应尚未定，报告各候选余量对应的 N，待锁定一个余量后再登记 N。 |
| 4 | 预注册提交后交 dsh 执行确证。锁定两臂配置、场景、主指标、阈值、N、统计方法和与预实验隔离的种子集。 | 预注册提交早于确证 run。按 [ADR-0022](../adr/0022-research-propositions-and-decision-rule.md) (f) 报告差值、95% CI 和 `supported`、`falsified` 或 `inconclusive`。`inconclusive` 附决断所需 N；同时报告次指标、失败、基础设施异常和证据路径。 |

## 基线与对照方案

- 收口基线为 `3f22a69`。在提交前的同一工作树完成 9 包 Release 构建、10 组冒烟、ADR 索引核查及全包测试。colcon 汇总 15,810 项，0 错误、0 失败、4,928 跳过。
- 采用[地面抵近侧提示对照](../adr/0022-research-propositions-and-decision-rule.md#ground-approach-cue)。实际配置只切换空中跟随器能否读取地面车里程计。两臂跟踪常开，使用 `track` 偏航、同一个跟踪参考话题和同一个记录器口径。两臂都在安全层修正之前计算 RMSE。[主指标定义](../adr/0022-research-propositions-and-decision-rule.md#air-tracking-dv)
- 既有无障碍批次沿用派发时的代码基线，数据用于链路诊断。主实验使用 `--scenes custom --world-map yard --target-motion irregular --backend full --safety-enforce off --research-arm coop|noncoop --obs-horizon-s 60`。两臂地面安全层记录判定、透传命令，恢复逻辑按自身进展与预算运行，空中自避障保留。核对 `world_obstacles=static`、地面 `enforce=false`、空中 `shield_enforced=true` 与两臂唯一的提示开关差异。
- 在带障碍条件下确认 `tracking`、`hold`、提示实际影响过参考、两臂观测窗完整及限幅贡献，再估计正式 σ。先用必要的 GUI 配对证据核验[模式等价](../adr/0021-gui-headless-equivalence.md#p1-mode-equivalence)，通过后用 `--mode headless` 执行批跑，确证种子与模式诊断及预实验隔离。
- 带障碍模式可行性核验未过。串行四次跨进程 trace 未复现 seed 216 的目标超龄簇。保持 0.5 s 新鲜度和负年龄拒绝。再现多话题交付停顿时保存异常前后的发布、回调和 `/clock`；参考单拍失效按跟踪器记录的本地时钟与源时戳复核。串场、探针覆盖、会话中断、启动失败都逐次记账。
- 使用原 DDS 策略在私有 tmpfs 复现同一条 Fast DDS 报错。空余 48 MiB 时创建成功，空余 1 MiB 时 17,564,192 字节的 `fallocate` 返回 `ENOSPC`。旧 LTTng 配置每进程实测额外占用约 282 MiB 的 `/dev/shm`，旧试次缺现场容量采样。正式等价关闭 LTTng，诊断若需 trace，将缓冲移至独立有余量的路径并记录容量。证据见带障碍实验目录。
- runner 对已明确拒绝的启动立即关闭进程组并保留基础设施记录。已发出请求但没收到回执时继续有界观察。等价使用干净源码与对应安装的串行整链。GUI 与 headless 每回合用相同的私有挂载命名空间和空 `/dev/shm`，沿用同一网络和 DDS 策略，防止残段随回合积累。每个 mode/arm/seed/attempt 使用独占 runner 目录。等价通过后才启动 σ。
- 旧正式等价批次记为 `not_evaluable_as_specified`。原率类门约需每模式 118 次有效回合，且本批 GUI 启动发生三次 infra。该批用于定位故障和规划新设计。221–232 已用，下一批新统计种子从 233 起。[带障碍证据](../../experiments/cooperative-air-tracking/README.md)
- 直接复用既有逐回合 summary 作量级诊断。完整两臂配对中，GUI 9 对的差值均值、SD 分别为 +0.000733 m、0.001808 m，95% 配对 t 区间为 [−0.000657, +0.002122] m。Headless 12 对的对应量为 +0.000341 m、0.003030 m、[−0.001584, +0.002266] m。两组区间的上限均在 0.0023 m 以内。该批种子用于模式诊断，结果仅用于估计量级和规划，正式 P1 三态判定仍使用独立预注册与种子。
- 把 headless 诊断 SD 的 95% 上界约 0.00515 m 代入配对正态模型的非中心 t 功效计算。真实收益分别为 0、0.010、0.015 m 时，要有至少 80% 概率使双侧 95% CI 上限低于 0.02 m，分别需 3、5、11 对。该敏感性量级用于估算确证成本，正式 N 依预注册规划效应与合规 σ 确定。
- 确证采用各臂首个 active 拍起 60 仿真秒的整链跟随误差。相位对齐敏感性需要两臂完整的逐拍平移窗，本批仅有聚合记录。
- [单臂限幅证据](../../experiments/air-tracking-metrics/README.md) 用于设计第二步诊断。现行 MME 为 0.02 m，任何口径调整依 [ADR-0022](../adr/0022-research-propositions-and-decision-rule.md) (e)、(h) 管理。
- 每个实验阶段按 [交接流程](../adr/0059-codex-dsh-handoff.md#flow) 给出基线、固定条件、验收和证据要求，由 dsh 决定具体采样、运行和重试。定量批跑依赖相同配置的 GUI 与 headless 等价证据，产物依 [实验产物规范](../conventions/实验产物规范.md#top) 归档，确证前完成预注册。

## 启动核验与正式批次派发条件

- GUI 启动由服务端直载和创建门后的独立客户端完成。任务时钟门采用事务内两次采样，沿用复位后数据新鲜度预算。隔离工作树已构建并通过回归。最小入口的 [`yard` 启动探针](../../experiments/cooperative-air-tracking/README.md#yard-gui-startup-check) 于 30.7 s 取得 GUI 证据后正常退出，确认 42 个障碍与两台实体。该入口未使用种子。PX4、任务层和模式等价仍待相应证据。
- 按[P1 专用模式等价](../adr/0021-gui-headless-equivalence.md#p1-mode-equivalence)进行预检。完整四元组的旧数据有 9 个，`delta_headless − delta_gui` 均值 −0.000247 m、SD 0.003707 m。排除冻结前有误启的 seed 221 后，8 个四元组的均值 −0.000003 m、SD 0.003886 m。以配对正态模型计算双侧 95% t 区间完全进入 ±0.005 m 的功效，对独立的样本均值与卡方分布的样本方差积分。用 `|μ|=0.00025 m`、`σ=0.004 m` 规划，9 个完整四元组功效 80.7%。候选固定网格为 10 个 seed、每模式 20 次、共 40 次，容许一个不完整四元组。按旧记录有效回合中位墙钟，约 60 分钟，其中 GUI 约 30 分钟。
- 敏感性验算中，`σ=0.005 m` 需 13 个完整四元组。旧 9 组估计的 σ 双侧 95% 区间上限约 0.00710 m，按这一上限需 24 个完整四元组，在 40 次/模式上限外。候选网格的功效依赖规划假设。短整链核验仅检验路径和数据完整性，样本不进入正式统计。
- 按旧 48 条尝试日志回查，45 条任务尝试都达到 runner 的观测时长，logger 的 `sim_end_s` 比主窗口终点晚 0.004–0.036 s。23 条的可见率 `truncated=true` 与末拍离终点至多 0.024 s 一致。正式核验逐条读取 runner 的 `summary_path`、该记录器的主指标及场景 manifest，使用[停跑条件](../adr/0021-gui-headless-equivalence.md#p1-mode-stop)区分主窗不足、末拍离散误差和 infra。
- 短整链使用已曝光的 seed 229，现场仅核验同 seed 的两臂和两模式，从先前失败的 GUI coop 组合开始。每次以独立 `run_id` 调用一次 runner，严格串行，使用私有空 `/dev/shm`。看到首个阻塞就留证并停止。短核验通过并验算预算后，再按冻结的完整性与统计规则提交新预注册、派发正式等价。
- 该短整链核验已于基线 `4ba00bb` 完成：seed 229 的四组合各一次尝试全部 `TRACKING_SUCCESS`，主窗完整（余量 +0.012…+0.036 s）、主指标 applicable、清场干净，无首个确定阻塞；旧 GUI coop 的 `clock_not_progressing` 未复现。单 seed 数字只作取数自检，n=1 无 CI，不构成等价结论。证据见[带障碍证据](../../experiments/cooperative-air-tracking/README.md#shortchain-229)。
- 正式等价采用 [seed 233–242 的预注册](../../experiments/cooperative-air-tracking/20261127-p1-rmse-mode-equivalence/config/preregistration.json)，每模式 20 次，至少 9 个完整四元组，外层预算 2 小时。[账本检查器](../../scripts/tools/p1_mode_equivalence.py)逐回合给出下一个冻结组合或停止原因，结批时计算一次配对区间。旧账本的回放在第二个无法闭合的 seed 228 处停止。
- [P1 专用模式等价已通过](../../experiments/cooperative-air-tracking/README.md#p1-rmse-mode-equivalence)。9 个完整四元组的模式差 95% CI 为 [−0.003289, +0.002404] m。按同一配置进入 headless σ 预实验。233–242 已用，后续从未使用的 243 起隔离 σ 和确证种子。
- σ 预实验以 `RMSE(noncoop) − RMSE(coop)` 的样本 SD 为目标。既有合规模式等价的 9 个 headless 配对，诊断 SD 为 0.002381 m，在配对正态假设下单侧 95% 上界为 0.004074 m。新预实验以单侧 95% 上界不宽于估计值的 1.8 倍为采样精度目标，对应至少 8 个完整配对。预先记录种子、尝试及停止规则。两臂和观测窗口保持等价配置，完整主窗的任务失败或超时照常纳入。依据点估计及保守上界报告多种规划余量对应的 N，正式 N 和确证种子随后独立登记。
- [σ 预实验已完成](../../experiments/cooperative-air-tracking/README.md#p1-headless-sigma)。用 seed 243–252 的 10 个完整配对估得 SD 0.001246 m，单侧 95% 上界 0.002050 m。正式规划 SD 取该上界与等价批次 headless 诊断上界的较大者，并向上取整至 0.0041 m。以距 0.02 m 门槛 0.005 m 的对称规划余量计算，8 个完整配对的有限样本 t 功效为 83.9%。
- [确证预注册](../../experiments/cooperative-air-tracking/20261128-p1-cooperation-confirmatory/config/preregistration.json)冻结 seed 253–261 的 9 对，至少保留 8 个完整对。按预声明顺序串行 headless，最多 18 次尝试。逐条核对窗口、身份、硬约束与进程清场，第二个种子无法配对即停。结批按配对区间判定三态并归档，规划样本量与实际收益门槛分别记录。
- 确证逐回合 summary 与冻结分析器的结果一致。预注册提交早于首跑约 167 秒，批次归档跨路径读取 86 个文件、0 差异。三阶段使用互斥种子，下一未用 seed 为 262。[证据和逐臂次指标](../../experiments/cooperative-air-tracking/README.md#p1-cooperation-confirmatory)
