<a id="goal"></a>
## 目标

科研主线（P1 / P2）在 [ADR-0022](../adr/0022-research-propositions-and-decision-rule.md#m) 下已到"需要用户裁定、不是工程任务"的位置。本文件只登记**裁定前必须先完成的工程前置**与**待裁定的问题**，不预判结论。

<a id="state"></a>
## 现行裁定（ADR-0022 (m)）

| 命题 | 结论 | 关键数字 |
|---|---|---|
| P1 协同观测 > 非协同观测 | `inconclusive`（方向一致且显著，但 CI 覆盖 MME 0.10） | s15 active FCO **+0.0804**，CI `[+0.0281, +0.1328]`，p=0.0046 |
| P2 规则高层职责分层 vs c2 | `falsified`，**保留 c2** | active FCO **−0.0561**，CI `[−0.0971, −0.0151]`，p=0.010 |

ADR-0022 明令：**不自行注册新版、不进在线 RL**。理由是没有独立工程 / 科学理由降低 MME，也没有预先定义的任务成功率保障；主命题 `inconclusive` + 副线 `falsified` + **火控状态机缺陷未修** ⇒ 规则高层优先。

<a id="scope"></a>
## 实施边界

- **不**注册新预注册版本、**不**下调 MME、**不**改 primary 终点（ADR-0022 (e)(h) 明令）。
- **不**把 P1 的 `inconclusive` 表述成"协同无效"，也**不**表述成"收益达到门槛"；须并列点估计 + CI + 决断所需样本量。
- **不**进在线 RL 训练。

<a id="steps"></a>
## 步骤（裁定前可做的工程前置）

1. **修火控状态机缺陷**：这是 ADR-0022 (m) 列为"规则高层优先"的直接理由之一，也是 (i) 最小动态火控闭环的前置。缺陷的具体表现与判据须先定位并写成可执行判据（`scripts/checks/` 或包内单测），不得只修不守。
2. **按 (l) 报出决断所需样本量**：对 P1 给出"若要判定收益是否 ≥ MME 0.10"所需的配对样本量，与现有样本数并列——这是让用户能裁定的输入，不是新结论。
3. **汇总待裁定问题**（交用户，不在本文件里自答）：
   - 是否新开预注册版本（P1 是否值得以更大样本重做）；
   - 若新开，样本量与资源从哪来（(g) 的规划量口径不变）；
   - P2 已 `falsified` 且保留 c2，是否就此关闭该副线。

<a id="exit"></a>
## 出口判据

- 火控状态机缺陷有可执行判据守着，且修复后该判据绿；ADR-0022 的"缺陷未修"表述按实际更新。
- 决断所需样本量有数字，并与现行样本数并列写入 ADR-0022 或对应实验 campaign 的 README。
- 三个待裁定问题已明确交到用户手上，且**没有**被自行裁决。

<a id="deps"></a>
## 依赖与并行

- **前置**：`ground-chain-intake`（在制品入库）——火控与 RL 改动会碰到同一批未提交文件。
- **不并行**：本链涉及 RL / 任务层，与整链实测链争仿真资源。
- **保持 deferred、不动**：[ADR-0021](../adr/0021-gui-headless-equivalence.md#next)（`not_evaluable_as_specified`，平台 `conditional` freeze）、[ADR-0024](../adr/0024-multi-worker-isolation.md#top)（并行扩容）、[ADR-0005](../adr/0005-px4-toolchain-and-link.md#top)（空目录重建）各自前置未清。

<a id="refs"></a>
## 相关

- 捕获奖励前置与最小动态火控：[ADR-0022](../adr/0022-research-propositions-and-decision-rule.md#top) 的「(i) 捕获奖励前置：最小动态火控」
- 入口前置能力 E1–E5：[ADR-0022](../adr/0022-research-propositions-and-decision-rule.md#top) 的「(j) 入口前置能力（先建、后实验）」
- 统计与配对协议：[ADR-0022](../adr/0022-research-propositions-and-decision-rule.md#top) 的「(l) 统计与配对协议、结论域边界」
