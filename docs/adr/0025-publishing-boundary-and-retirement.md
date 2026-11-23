<a id="top"></a>
# 发布边界：公开仓库只含源码与文档

> **结论**：公开仓库只含源码、脚本、测试、文档与工具链索引；实验 run 产物、私人材料与本机参考树不入库；论文方向已立项，但私人材料只在本机、与代码绝对隔离（删目录后全仓照常通过、活跃区零命中）；退役物只删除，历史由 git 承担。

## Status

accepted（2026-11-02）

## 决策

### (a) 入库范围

`src/`、`scripts/`、`docs/`、`workbench_ui/`（[ADR-0062](0062-workbench-run-configuration.md#frontend)）、`.agents/`、`.handoff/README.md`（交接模板）、`AGENTS.md`、`toolchain/README.md`、模型资产（如 `wheel.stl`）。

### (b) 实验产物只留本机

- `experiments/*` 只放行 `experiments/README.md` 与各 campaign 的 `README.md`。
- `config/`、`metrics/`、`bag/`、`log/`、`figures/`、`_archive/` 不入 git；证据靠 manifest 与本地归档复核（[实验产物规范](../conventions/实验产物规范.md#top)）。
- 理由：run 产物含机器指纹与绝对路径，体积大、二进制不可 diff。

### (c) 不入库的其它内容

- 编辑器工作流（`.trae/`）、本机参考树（`reference/`、`refs/`）、`docs/temp/`、`scripts/temp/`。
- 私人材料与交接任务文件（`.handoff/tasks/`）。`.gitignore` 用精确规则排除，不得 `git add -f` 静默提交。

### (d) 论文方向立项与私人文档隔离

论文方向**正式立项**，可作为任务链的合法来源；方向状态只由本篇承载（`AGENTS.md` 不承载）。解禁**不等于**放行任意源码改造：每次改造仍按 [任务计划规则](../plan/README.md#plan-index) 单独立项，并遵守[路线分支治理](../conventions/路线分支治理.md#rule)与[契约真源](0020-package-boundaries-and-runtime-topology.md#hard-constraints)。

论文材料是**仅本人阅读的本机私人文档**，与代码**绝对隔离**（硬红线，逐条判据见 [文档与决策载体 #isolation](../conventions/文档与决策载体.md#isolation)）：不入库、不被任何代码 / 文档引用、不进产物分类表；`.gitignore` 用一条通配排除，不登记文件名。确需「让本仓知道」某条约定时**只**新建或修订 ADR 承载规则，ADR 里不写私人材料的内容、路径或文件名。

**可判定判据**：删除该私人目录后，本仓构建、测试、演示、文档链接核查、`.gitignore` 之外的一切必须照常通过；在 `src/`、`scripts/`、配置、launch 中检索该目录名及其内文件名，命中数必须为 **0**（门禁 `scripts/checks/self/test_reference_discipline.py` 的活跃区扫描）。私人材料不入库 ⇒ 换机器丢失、无法 review / 回溯，这是用户明确选择。

### (e) 退役物只删除

已停用的功能、目录、脚本一律**删除**：不留转发文件、不留软链、不迁归档目录。活文件里的引用先改；被删对象进 git 历史。退役台账见 [路线分支治理](../conventions/路线分支治理.md#current)。

### (f) 索引由脚本生成

`docs/adr/README.md` 由 `scripts/tools/adr_index.py` 生成；`scripts/README.md` 由 `scripts/checks/self/test_scripts_index.py` 核对；**不**手改。

> 操作规则正文：[目录与命名规范 #publishing](../conventions/目录与命名规范.md#publishing)。

## 不做什么

- **不**发布 run 产物、`.trae/`、私人文档、本机参考树。
- **不**设历史归档目录或保留被淘汰正文的副本。
- **不**把退役物留着「备用」；重启同一能力按新决策立项。
- **不**在任何入库文件写论文题目、贡献点、方法、实验结论、材料目录布局或文件命名；**不**把私人目录列为产物、技能、规范、归档或被本仓消费的类别。
- **不**手改 ADR 索引或脚本索引。

## Consequences

- **正面**：公开 clone 只含源码 / 文档，体积可控，本机路径不外泄；规范工具不需要历史白名单。
- **代价 / 限制**：公开 clone 不含 run 产物与私人材料，复核需在本机仓库进行。

## 代码位置

- 排除规则：`.gitignore`
- 链接与引用门禁：`scripts/checks/docs/docs_link_check.py`、`scripts/checks/self/test_reference_discipline.py`
- 退役台账：`scripts/checks/self/test_retirement_ledger.py`

## 参考

- 操作规则：[目录与命名规范 #publishing](../conventions/目录与命名规范.md#publishing)
- 实验产物：[实验产物规范](../conventions/实验产物规范.md#top)
- 文档载体：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)
- 并入：《论文方向解禁与私人文档隔离》
