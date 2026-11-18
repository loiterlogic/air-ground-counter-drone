<a id="top"></a>
# 论文方向解禁与私人文档隔离

> **结论**：论文方向正式立项，但与代码绝对隔离：私人材料不入库、不被任何代码或文档引用，本篇是唯一可提及其存在的例外。

## Status

accepted（2026-11-07）

## 决策

### (a) 论文方向正式立项

- 论文方向**正式立项**，可作为任务链的合法来源。
- 解禁**不等于**放行任意源码改造：每次改造仍按 [任务计划规则](../plan/README.md#plan-index) 单独立项，并遵守[路线分支治理](../conventions/路线分支治理.md#rule)与[契约真源](0020-package-boundaries-and-runtime-topology.md#hard-constraints)。
- 方向状态只由本篇承载；`AGENTS.md` 不承载方向状态。

### (b) 私人文档隔离（硬红线）

论文相关材料是**仅本人阅读的本机私人文档**，逐条为硬约束：

六条红线的逐条判据见 [文档与决策载体 #isolation](../conventions/文档与决策载体.md#isolation)；本节只保留决策：私人材料不入库、不被代码 / 文档引用、不进产物分类表。

**可判定判据**：删除该私人目录后，本仓构建、测试、演示、文档链接核查、`.gitignore` 之外的一切必须照常通过；在 `src/`、`scripts/`、配置、launch 中检索该目录名及其内文件名，命中数必须为 0。

### (c) 需要引用时怎么做

若某条决策确需「让本仓知道」相关约定，**只**新建或修订 ADR 承载，且只写规则；不在 ADR 里写私人材料的内容、路径或文件名。

> 操作规则正文：[文档与决策载体 #status](../conventions/文档与决策载体.md#status)。

## 不做什么

- **不**在本 ADR 或任何入库文件里写论文题目、贡献点、方法、实验结论、材料目录布局或文件命名。
- **不**推翻 [ADR-0022](0022-research-propositions-and-decision-rule.md#top) 的科研命题与判定规则。
- **不**把私人目录列为产物、技能、规范、归档或任何被本仓消费的类别。

## 代码位置

- 忽略规则：`.gitignore`（一条通配，不登记文件名）
- 校验：`scripts/checks/self/test_reference_discipline.py`（活跃区零命中检索）

## Consequences

- **正面**：方向状态有合法身份；隔离是显式硬红线且可判定；入库痕迹压到最小。
- **负面**：私人材料不入库 ⇒ 换机器丢失、无法 review / 回溯。这是用户明确选择。
- **中性**：`docs/adr/README.md` 由 `scripts/tools/adr_index.py` 生成。

## 参考

- 操作规则：[文档与决策载体 #status](../conventions/文档与决策载体.md#status)
- 科研命题与判定：[ADR-0022](0022-research-propositions-and-decision-rule.md#top)