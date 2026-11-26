# AGC Project AGENTS.md

> 本文件是项目的**唯一入口索引**与**决策纪律的元规则**，每次会话自动加载 —— 保持精简。
> **开工前必读 [ADR 索引](docs/adr/README.md#adr-index)**：它记录项目已定决策，并告诉你当前任务在项目中的记录与描述在哪。
> 现行版，随决策持续更新。

## 这是什么项目

AGC（空地协同无人机跟踪仿真）：同一世界、同一时钟下，无人机 + 地面车围绕统一任务定义的协同系统。
本仓是 **ROS1(Noetic) → ROS2 Jazzy 的全新重写**（不是逐包等价迁移）。项目根 `/home/chen/AGC`，colcon 根即项目根。

## 决策与提案（元规则）

> 只约束**代码与项目规范的形态**，不限制技术判断。细则见 [ADR-0050](docs/adr/0050-adr-self-contained-and-proposal-rights.md#top)。

1. **决策只进 ADR**：长期决策、算法思想、数值裁定只由 `docs/adr/` 记录并被引用；**同一主题优先并进现有 ADR 的一节，不为每条裁定单开一页**（[ADR-0050](docs/adr/0050-adr-self-contained-and-proposal-rights.md#top) (c)(g)）。代码/ADR/规范/README 不得引用任何非 ADR 决策编号（`Nx`、`Sx`、`R-xx`、`Wxx`、`Px-y`、`round-N` 等）。评审、轮次、一次性分析都是临时物：结束或进行中必须转 ADR 或删除，不得长期留存、不得被当作决策依据引用。
2. **ADR 自足、文档只写当前态**：读者只开一篇就能回答「选了什么/为什么/关键数值/边界/代码在哪」；Status 一行；不写合并史；被并入/取代的页**整页删除**（不留墓碑页、编号留空不重用），宿主末尾记一行《标题》。被淘汰的内容不展开、不归档；历史只由 git 承担。
3. **注释 ≤3 行**：只写做什么/为什么/注意点；可引 `ADR-NNNN`；不写决策过程、日期、实测复盘、轮次。
4. **提案权**：模型可提出代码实现、算法、架构、项目规范乃至 ADR 的变革，以 ADR 草案（`## Status` 为 `proposed（日期）`）提交，至少含现状与问题、方案、代价、验证方式。**现行 ADR/规范不得作为拒绝提案的理由**；只有硬约束、安全、证据真实性、用户裁定能否决。提案被否也要在相关 ADR 的「不做什么」留一句结论。
5. **临时脚本**：只由 `scripts/lib/` 的基础库生成，放 `scripts/temp/`，用完删除；通用能力回迁基础库；不得复制库代码。
6. **硬约束红线**：发现任一[硬约束](docs/adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints)未被满足，立即停止并报告，不得带错继续推进。

<a id="handoff"></a>
## Codex 与 dsh 交接

- Codex 与反重力（Antigravity）同级：都做复杂技术工作，都给 dsh 目标和验收要求，执行方法和实验次数由 dsh 决定。
- 各自通过桥接落盘并派发任务：Codex 用 `dsh-bridge`，反重力用 `dsh-bridge-antigravity`。dsh 按会话绑定回报——Codex 派发的用 `dsh-codex-report` 的 `report_to_codex`，反重力派发的用 `dsh-antigravity-report` 的 `report_to_antigravity`。双方通过[交接工作区](.handoff/README.md#top)保留任务和结果，桥接不可用时再由用户转交。
- 派发成功后结束本轮，收到回报再续接。完整规则见 [ADR-0059](docs/adr/0059-codex-dsh-handoff.md#flow)。

## 按需查（不预读）

- [ADR 索引](docs/adr/README.md#adr-index) — 全部现行决策的编号 / 标题 / Status / 结论，先扫表再点开 1–2 篇；开工前必读。
- [conventions/](docs/conventions/) — 已裁定的项目规范与规则（目录、命名、接口、测试、实验、路线分支等）；按任务自行查阅。
- **定位代码先查 CodeGraph**：本仓已索引（`.codegraph/`），理解/定位实现时先调 `mcp__codegraph__codegraph_explore`，再考虑 grep / 读文件；用法见 [codegraph 技能](.agents/skills/codegraph/SKILL.md)。
