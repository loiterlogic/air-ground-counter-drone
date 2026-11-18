<a id="top"></a>
# 文档真源与引用纪律

> **结论**：每类信息只有一个家；文档只写当前态、历史交给 git；跨文档引用只用稳定锚点与 ADR 编号，不维护第二状态表与旧编号映射。

## Status

accepted（2026-11-17）

## 决策

### (a) 每类信息只有一个家

| 信息 | 家 |
|---|---|
| 不可变约束、坐标系、终态语义、接口语义 | [ADR-0020](0020-package-boundaries-and-runtime-topology.md#hard-constraints) |
| 代码 / 算法 / 架构 / 实现方案的裁决 | `docs/adr/` |
| 工程规范（目录、命名、格式、测试分层、实验收录、脚本组织） | `docs/conventions/` |
| 当前任务的范围、出口判据与依赖 | `docs/plan/`（临时，结档即删） |
| 术语与边界 | [GLOSSARY.md](../../GLOSSARY.md) |
| 实验产物与证据 | `experiments/`，规则见 [ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top) |
| 可执行判据 | `scripts/checks/`、`src/*/test/` |

下游**只引用、不复述**上游；契约类约束只存在于 ADR-0020。

### (b) 文档只写当前态

- 描述**现在生效**的行为与决定，不写演进叙事。
- 被更新、替换、淘汰的内容**删除**；不设历史规格目录，不做旧编号映射。
- 决策变化时改写对应 ADR 或新开一篇取代（写法见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)）。
- 历史审计由 git 承担。

### (c) 引用纪律

- 跨文档引用一律用稳定锚点 `<文件>#<锚点>`；禁止 `§` 章节号与「第 N 节」。
- 决策引用只允许 `ADR-NNNN`；禁止 plan、评审、轮次、批次编号作为依据。
- 代码注释 ≤3 行，只写做什么 / 为什么 / 注意点。
- 删除文档时同步删除或改写指向它的引用，不留死链。

### (d) 计划是临时物

`docs/plan/` 只放**当前在办**的任务文件；结论在删除前归位，任何文件不得把 plan 当决策依据；结档即删。

### (e) 不维护第二状态表

进度只存在于当前 plan 文件；ADR 的 `Status` 只表示决策状态，不表示实施进度。

> 操作规则正文：[文档与决策载体](../conventions/文档与决策载体.md#top)。本 ADR 只保留决策与边界。

## 不做什么

- **不**保留被淘汰的正文、历史版本或「适用关系」并存段落。
- **不**设历史规格目录或任何第二真源存放旧内容。
- **不**用章节号、过程编号、评审编号引用决策。
- **不**在多处维护状态表；ADR 状态不等于实施完成。

## Consequences

- **正面**：读者只看当前态即可行动；改一处只改一个家；链接与索引可机器校验。
- **代价**：历史论证只能查 git；删除任何文件前必须先清引用。

## 代码位置

- 计划规则：`docs/plan/README.md`
- ADR 索引与生成器：`docs/adr/README.md`、`scripts/tools/adr_index.py`
- 链接门禁：`scripts/checks/docs/docs_link_check.py`；引用纪律：`scripts/checks/self/test_reference_discipline.py`

## 参考

- ADR 写法、取代压缩与提案权：[ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)
- 规则正文：[文档与决策载体](../conventions/文档与决策载体.md#top)