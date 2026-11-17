<a id="top"></a>
# 文档真源分层与引用纪律

> **结论**：决策、规范、契约、计划各只有一个家；文档只写当前态、历史交给 git；跨文档引用只用稳定锚点与 ADR 编号，不维护旧编号对照表与并行真源。

## Status

accepted（2026-11-17）

## 背景

同一件事曾被写在多处：契约、进度、规格、决策各有一份状态表，改一处要追五处；跨文档引用用章节号，重排一次就全断。旧版为了「保留演进」要求历史正文与现行决策并存、用「适用关系」节标注现行，结果读者必须先判断哪一段还有效；`docs/archive/` 与历史规格又成了第二真源。本版改为：**只写当前态，历史交给 git**。

## 决策

### (a) 每类信息只有一个家

| 信息 | 家 |
|---|---|
| 不可变约束、坐标系、终态语义、接口语义 | [ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints) |
| 难以逆转的决策、算法思想、数值裁定 | `docs/adr/` |
| 当前任务的范围、出口判据与依赖 | `docs/plan/`（**临时**，结档即删） |
| 术语与边界 | [GLOSSARY.md](../../GLOSSARY.md) |
| 工程规范（目录、命名、产物生命周期） | `docs/conventions/` |
| 实验产物与证据 | `experiments/`，规则见 [ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top) |
| 可执行判据 | `tests/` 与各包内测试 |

下游**只引用、不复述**上游。契约类约束**只存在**于 ADR-0020，其他文件只给稳定锚点。

### (b) 文档只写当前态

- 文档描述**现在生效的行为与决定**，不写「以前如何、后来改成什么」的演进叙事。
- 被更新、替换、淘汰的内容**删除**，不归档、不设「历史规格」目录；`docs/archive/` 退役。
- 决策变化时，改写对应 ADR 或新开一篇取代（写法见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)），不留新旧并存的正文。
- 历史审计由 git 承担：`git log -- <路径>` 可取回任意版本。

### (c) 引用纪律

- 跨文档引用一律用**稳定锚点** `<文件>#<锚点>`；**禁止** `§` 章节号与「第 N 节」。
- 决策引用只允许 `ADR-NNNN`；禁止 `planxxx`、`Nx`、`Sx`、`R-xx`、`Wxx`、`Px-y`、`round-N` 等过程编号作为决策依据。
- 代码注释 ≤3 行，只写做什么/为什么/注意点，可引 `ADR-NNNN`；不写决策过程、日期、实测复盘。
- 链接必须可解析；删除文档时同步删除或改写指向它的引用，**不得**保留死链「供历史」。

### (d) 计划是临时物

`docs/plan/` 只放**当前在办**的任务文件，允许写详版（背景、方案、步骤、验证），但：

- 结论必须在删除前归位到 ADR、工程规范、术语表、测试或 README；
- 任何文件不得把 plan 当作决策依据引用；
- 结档即删；删除不得产生断链。

### (e) 不维护第二状态表

进度只存在于当前 plan 文件；ADR 的 `Status` 只表示决策状态（accepted / deferred / superseded / proposed），不表示实施进度。规格、checklist、README 不复制状态表。

### (f) ADR 写法另归一篇

本 ADR 只回答「决策住在哪里、引用怎么写」。ADR 的自足性、`Status` 单行、取代压缩、索引与提案权归 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)。

## 不做什么（边界）

- **不**保留被淘汰的正文、历史版本或「适用关系」并存段落。
- **不**设 `docs/archive/`、历史规格或任何第二真源来存放旧内容。
- **不**用章节号、过程编号、评审编号引用决策。
- **不**在删除文档后保留死链，也不以「历史证据」为由拒绝清理引用。
- **不**在多处维护状态表；ADR 状态不等于实施完成。

## Consequences

- **正面**：读者只看当前态即可行动；改一处只改一个家；链接与索引可机器校验；仓库不再随历史膨胀。
- **代价**：旧论证只能查 git；删除旧内容是一次性迁移成本。
- **约束**：删除任何文件前先清引用；文档链接检查与 ADR 索引 `--check` 为门禁。

## 代码位置

- 计划规则：`docs/plan/README.md`
- ADR 索引与生成器：`docs/adr/README.md`、`scripts/tools/adr_index.py`
- 链接门禁：`scripts/checks/docs/docs_link_check.py`；脚本索引：`scripts/checks/self/test_scripts_index.py`

## 参考

- ADR 写法、取代压缩与提案权：[ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)
- 不可变约束：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints)
- 实验产物与证据纪律：[ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top)
- 发布边界与退役清理：[ADR-0025](0025-publishing-boundary-and-retirement.md#top)