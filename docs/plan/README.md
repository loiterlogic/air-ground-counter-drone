<a id="plan-index"></a>

# 任务计划（Plan）· 规则

> **本目录是临时工作区，不是真源。**
> 文件只回答「这一轮做什么、做到什么算完成」，任务结束即**删除**。
> 任何地方不得长期引用本目录——结论先写进永久归宿（[ADR](../adr/README.md#adr-index) / [工程规范](../conventions/) / [契约真源](../adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints)），再删文件。
> 约束仍只引用[契约真源](../adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints)，本目录**不复述**。

<a id="lifecycle"></a>
## 1. 生命周期：写完就删

```
立项（写 plan 文件） → 执行 → 结论归位 → 删除 plan 文件
```

| 阶段 | 允许做的事 | 禁止 |
|---|---|---|
| 立项 | 写 `docs/plan/<任务>.md`，至少含范围 / 出口判据 / 依赖 | 写约束条文；写会长期被引用的结论 |
| 执行 | 更新 plan；把**有用信息**随手记进永久归宿 | 让别的文档引用本目录；把 plan 当决策依据 |
| 结档 | 逐条确认结论已归位 → 删除文件 | 留「以备将来」；留历史记录（历史查 git） |

**判据**：删除 plan 文件**不得产生任何断链**。若会断，说明结论没归位——先归位，再删。

<a id="where"></a>
## 2. 结论写到哪里（按信息类别，唯一归属）

| 信息类别 | 永久归宿 | 说明 |
|---|---|---|
| **难以逆转的决策、算法思想、数值裁定** | [`docs/adr/`](../adr/README.md#adr-index) | 一篇 ADR 一个决策域；写法见 [ADR-0050](../adr/0050-adr-self-contained-and-proposal-rights.md#top) |
| **工程规范**（目录、命名、口径、分层） | [`docs/conventions/`](../conventions/) | 按主题一份；不复述契约 |
| **不可变约束 / 坐标系 / 终态 / 接口语义** | [契约真源](../adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints) | 唯一约束来源；下游只引用 |
| **能力边界 / 已知限制** | [根 README「已知边界」](../../README.md#已知边界当前能力范围) | 解读结果的前提 |
| **可执行判据** | `scripts/checks/` / `src/*/test/` | 结论固化为测试；入口见 ADR-0052 |
| **排障知识** | [`docs/conventions/整链排障速查.md`](../conventions/整链排障速查.md) | 按症状可搜 |
| **实验产物与结论** | `experiments/`，规则见 [实验产物规范](../conventions/实验产物规范.md#top) | campaign README 记问题与结论 |
| **过程编排史** | git | 不另设归档目录；`git log -- <路径>` 可取回 |

**反例（不得写入任何地方）**：任务内临时 TODO、逐轮汇报、被后续决策推翻的中间结论、「某轮试过但失败」的过程细节——除非它解释了一个仍生效的决策，那写进该 ADR 的 Consequences。

<a id="writing"></a>
## 3. plan 文件的结构

**建议骨架**（按需扩展，不强制四段；目标与出口判据必须可判定）：

```markdown
<a id="goal"></a>
## 目标        # 一句话：做完什么、为谁服务
<a id="scope"></a>
## 实施边界    # 明确不做的事
<a id="exit"></a>
## 出口判据    # 可判定：怎么算完成
<a id="deps"></a>
## 依赖与并行  # 前置、资源（是否独占仿真）、能否并行
```

**软控篇幅**：单次在办任务计划 ≤80 行，只写目标、实施边界、出口判据与当前阻塞，不写过程流水账与逐轮汇报；结论归位后删文件，plan 本身不被引用。

<a id="discipline"></a>
## 4. 文件类型与纪律

本目录允许两类临时文件（均非长期真源，不得被外部文档引用）：

1. **在办任务计划**（如 `plan.md`、`<topic>.md`）：具体任务的范围、出口判据与阻塞，结档即删。**一次只推进一条独占仿真资源的执行链**；尚未开工的方案草案可暂存本目录，但须在文首标明状态（未开工 / 阻塞等待），不得与主链静默并行改同一子系统。
2. **短期架构优化池（Backlog）**（如 `architecture-optimization.md`，全仓至多 1 份）：集中记录已识别、拟分阶段拆解的跨包结构性改进，允许含优先级清单；每落地一项须把结论归位到对应 ADR 与包内单测并勾销，清空即删。

通用纪律：
- Codex / 反重力与 dsh 按[交接流程](../adr/0059-codex-dsh-handoff.md#flow)接续。
- **按需查外部实现**：仅在引入新外部算法/库或排查卡壳时，先查同版本可运行实现与社区文档；常规业务改造直接看本仓代码，不得把未验证假设当结论。
- **未决事项不得静默假设**：挂到对应任务，或进 ADR。
- 遵守[契约红线](../adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints)，复核验收证据并记录失败。
- **失败如实登记**：`TIMEOUT` 就是失败（[硬约束 hc-4](../adr/0020-package-boundaries-and-runtime-topology.md#hc-4)）。

<a id="assets"></a>
## 5. 展示资产不放在本目录

演示图与结构图放各包 `share/` 或 `docs/conventions/assets/`；本目录只放临时计划与短期架构优化池。

## 6. 当前在办

本目录的文件列表即当前在办与待拆优化项；**不在别处另建第二状态表**。

目录只允许 `README.md` 与 `*.md`：不设子目录、不存 `assets/`、不放非 markdown 文件；任务结档或优化池清空时文件必须删除。
