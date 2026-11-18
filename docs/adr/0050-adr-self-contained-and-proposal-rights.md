<a id="top"></a>
# ADR 写作与提案权：自足、单状态与规范边界

> **结论**：一篇 ADR 自足、Status 单行、取代即压缩、索引只列现行编号；规范只约束产出形态，不得用来否决技术提案。

## Status

accepted（2026-11-17）

## 决策

### (a) 一篇自足

读者只打开一篇 ADR 就应能回答：选了什么、为什么、关键数值与口径、边界（不做什么）、代码落在哪里。

- 背景只写**促成这个决定的事实**，不写过程叙事、轮次、评审编号。
- 决策写**现行结论**；被否方案只在理由不明显时留一行。
- 代码落点写**文件路径与符号**，不写「见某份过程文档」。
- 同一件事只写一次，不复述契约（引 ADR-0020 的稳定锚点）。

### (b) Status 一行

`## Status` 只写一行：`<状态>（<日期>，<来源>）`。状态取值只有 `accepted`、`deferred`、`superseded by ADR-NNNN`、`proposed`。

- 合并史、修订史、适用范围说明**不写进 Status**；合并与取代关系在正文用一句话交代。
- 合并篇里仍有暂缓项时，在该子节标 `**deferred**`，不改整篇 Status。

### (c) 取代即压缩

新 ADR 取代旧 ADR 时：

1. 新 ADR 写一句 `supersedes ADR-NNNN`，并说明**变了什么、为什么变**；
2. 旧 ADR **只保留**标题、`## Status`（`superseded by ADR-NNNN`）与一句「原结论由 ADR-NNNN 取代」；
3. 旧正文**删除**，不在旧篇里保留历史论证。

历史审计由 git 承担。

### (d) 只引用 ADR 编号

ADR 正文、代码、配置、规范与 README 中，决策引用只允许 `ADR-NNNN` 与稳定锚点；禁止 plan、评审、轮次、批次编号。数据标识不受此限。

### (e) 索引只列现行编号

`docs/adr/README.md` 由 `scripts/tools/adr_index.py` 生成，列出全部现行文件；`superseded` 只保留一行指针，不维护旧编号映射表；新增 ADR 后必须重跑生成器与 `--check`。

### (f) 规范不否决技术提案

规范只约束**产出形态**（目录、命名、文件格式、证据真实性、可复现性），不约束技术判断。

- 模型可提出代码实现、算法、项目架构、项目规范乃至 ADR 本身的变革。
- 提案以 ADR 草案（`Status: proposed（日期）`）或临时 plan 提交，至少含：现状与问题、方案、代价、验证方式。
- **现行 ADR 或规范不得作为拒绝提案的理由**；否决只可依据硬约束（ADR-0020）、安全、证据真实性、用户裁定。
- 提案被否也要在相关 ADR 的「不做什么」留一句结论与理由。

> 写作与引用规则正文：[文档与决策载体](../conventions/文档与决策载体.md#top)。

## 不做什么

- **不**逐字保留被取代 ADR 的正文；旧结论只留一行指针。
- **不**在 ADR 或索引里维护合并史、轮次、评审编号、旧编号映射表。
- **不**把 ADR 写成规格或任务清单；验收判据归测试与临时计划。
- **不**以「规范如此」否决技术提案。

## Consequences

- **正面**：读者只读一篇即可行动；ADR 与索引不再随合并史膨胀；提案不再被格式规则误伤。
- **代价**：被取代 ADR 的旧论证不再在正文可读，需查 git。

## 代码位置

- 索引生成与 `--check`：`scripts/tools/adr_index.py`
- ADR 模板：`.agents/skills/domain-modeling/ADR-FORMAT.md`
- 索引页：`docs/adr/README.md`

## 参考

- 信息分层与引用纪律：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)
- 规则正文：[文档与决策载体](../conventions/文档与决策载体.md#top)
- 不可变约束：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints)