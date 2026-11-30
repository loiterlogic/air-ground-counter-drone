<a id="top"></a>
# ADR 写作与提案权：精简自足、单一真源与提案权

> **结论**：ADR 只写决策、原因、接口/不变量与边界（软控 ~120 行，不复述代码与 YAML 参数）；单行 Status，改写现状并删旧细节而非叠补丁；禁止为文档形态新建形式检查脚本；规范不得否决技术提案。

## Status

accepted（2026-11-17）

## 决策

### (a) 精简自足，不复述代码
读者打开一篇 ADR 应快速看清：选了什么、为什么、关键不变量、不做什么、代码入口。
- **不复述真源**：参数默认值归 YAML，算法流程归代码，验收数据归测试与实验目录；文档只写代码里看不出的「为什么」与边界。
- **软控篇幅**：新写与改写目标 ~120 行，更新决策时直接改写现状并删旧细节，不往末尾叠补丁；历史存量超长 ADR 按**触及即瘦身**收敛，不在无关任务里批量返工；**不为篇幅或格式编写自动化警察脚本**。
- 背景只写促成决定的核心事实，不写轮次/评审过程叙事；历史由 git 承担。

### (b) Status 与并入
- `## Status` 保持单行：`<状态>（<日期>）`，取值 `accepted`、`deferred`、`superseded by ADR-NNNN`、`proposed`。
- 同一主题后续裁定优先并入已有 ADR 并压缩重写，被并入页整页删除不留墓碑页（编号留空不重用）。
- `docs/adr/README.md` 由 `scripts/tools/adr_index.py` 按需生成（结论列优先提取顶部 `> **结论**：` 导语），不再阻塞日常冒烟。

### (c) 只引用 ADR 编号与稳定锚点
ADR、代码与配置中的决策引用只用 `ADR-NNNN` 与稳定锚点，不引用临时计划、评审或轮次编号。

### (d) 提案权与规范边界
规范只服务于可读性与可维护性，不约束技术判断：
- 模型可随时以 `proposed` ADR 草案提议改进实现、算法、架构或规范（含现状、方案、代价、验证方式）。
- **现行 ADR 或规范不得作为拒绝提案的理由**；仅硬约束（[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints)）、安全、证据真实性与用户裁定能否决。

## 不做什么

- **不**把 ADR 写成代码说明书、参数全表或阶段验收流水账。
- **不**为文档字数、模板小节、注释行数编写或恢复形式警察脚本；踩过的坑优先沉淀为包内单测。
- **不**保留被取代页的墓碑文件或旧编号映射表。

## Consequences

- **正面**：大幅降低 Agent 与人类的阅读税，减少文档与代码脱节的维护成本。
- **代价**：历史论证与逐次演进细节需通过 `git log` 查阅。

## 代码位置

- 按需索引生成器：`scripts/tools/adr_index.py`
- 索引页：`docs/adr/README.md`
- 模板：`.agents/skills/domain-modeling/ADR-FORMAT.md`

## 参考

- 文档分层：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)
- 不可变约束：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints)
