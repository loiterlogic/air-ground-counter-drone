<a id="top"></a>
# 实验命名与收录标准

> **结论**：campaign 名 = 研究问题而非阶段；五条收录标准全满足才留；每个保留 campaign 必须有 README，索引与目录一致由门禁核对。

## Status

accepted（2026-11-17）

## 背景

`experiments/` 曾有 41 个 campaign、约 69,750 个文件，名称大量取自阶段/轮次编号（`n1-…`、`n3-…`、`w6-…`、`p1-1-r7`、`s07-…`、`m0-…`），离开过程台账就无法读懂；同题重复（`n3` 家族、`w7-rl` 与 `w7-rl-b`）没有合并规则；41 个 campaign 只有 10 个 README，多数目录只有原始产物、没有结论，也没有「什么该留」的判据。结果是目录既冗余又不可检索。

本 ADR 定两件事：**名字回答什么问题**，**什么样的实验才配留在仓库**。产物落盘与 run 身份的规则仍归 [ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top)。

## 决策

### (a) campaign 名 = 研究问题，不是阶段

- 格式：`^[a-z][a-z0-9]*(-[a-z0-9]+)*$`，长度 2–32，全小写英文与连字符。
- 名字必须让没读过过程台账的人看懂「这个 campaign 在研究什么」。
- **禁止**阶段/轮次/批次/里程碑编号：`n1`、`n3`、`w6`、`w7`、`p1`、`s07`、`m0`、`f1`、`g2`、`h0`、`round-` 等前缀或词。
- **禁止**泛词：`campaign`、`test`、`tmp`、`new`、`final`、`misc`。
- **禁止**版本后缀 `-v2`、`-b`；同一问题重跑且必须并存时，才用日期后缀 `-YYYYMMDD`，否则替换旧目录。

### (b) 一个 campaign = 一个问题

同一问题下只允许变化场景、种子与参数，这些变化体现为不同 run；换问题就新开 campaign。合并重复 campaign 时保留语义名，不保留旧名别名。

### (c) 收录标准：五条全满足才留

1. **问题可复用**：服务于决策、基线、回归、论文主张或能力边界，不是一次性调试。
2. **有引用**：被 accepted ADR、工程规范、README、论文主张或基线引用。
3. **可复现**：有入口命令、参数快照（`config/`）与证据 manifest。
4. **有结论**：ADR 或 campaign README 记了带数字的结论，不是只有原始产物。
5. **有完整 run**：至少一个 run 有结构化指标，不只是日志。

缺任一条：把需要的数字移入 ADR/README 后**删除** campaign。`_archive/` 里的本地 tar 不构成保留理由。

### (d) 每个保留的 campaign 必须有 README

`experiments/<campaign>/README.md`（入库），一页以内，包含：

- 问题与假设；
- 场景、种子、参数范围；
- 入口命令（可直接复制执行）；
- run 表（run_id / 场景 / 种子 / 结论指向）；
- **结论（带数字）**；
- 对应 ADR 链接；
- 保留理由（对应 (c) 的哪一条）。

### (e) run 与产物

沿用 [ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top)：`experiments/<campaign>/<run_id>/`；run_id 格式不变。**入库的只有记录文件**：`experiments/README.md` 与每个 campaign 的 `README.md`；`config/`、`metrics/`、`bag/`、`log/`、`figures/` 与 `_archive/` 均不入 git（[ADR-0025](0025-publishing-boundary-and-retirement.md#top) 的体积与机器指纹边界）。证据 manifest 与本地 `_archive/` 按 ADR-0006。

### (f) 索引即真源

`experiments/README.md` 用一张表列出全部 campaign：`campaign | 问题 | 状态 | ADR | 入口`。表与目录必须一致，由 `scripts/checks/check_experiments_layout.py` 核对；目录存在但表里没有 = 失败。

### (g) 迁移

现存 campaign 一次性改名到语义名、合并同题、删除不满足 (c) 的集合（删除集须经用户确认）；旧名不留别名，引用处同步更新。迁移完成后本 ADR 即生效，不再保留阶段编号名。

## 不做什么（边界）

- **不**用阶段/轮次编号命名，也不以「历史原因」保留旧名。
- **不**用 `-v2`/`-b` 表达版本；重跑用日期或直接替换。
- **不**保留只有原始产物、没有结论的 campaign。
- **不**把 `_archive/` 当仓库内容或保留理由。
- **不**用中文目录名；仓库路径保持 ASCII。

## Consequences

- **正面**：`ls experiments/` 即可读懂研究版图；每个 campaign 自带问题、入口与结论；删除有明确判据。
- **代价**：一次批量改名会打断旧路径引用，需要同步更新 ADR、README 与脚本；`git log --follow` 可追溯。
- **验证**：`scripts/checks/check_experiments_layout.py` 校验命名 regex、README 存在、空目录与索引一致。

## 代码位置

- 入库白名单：`.gitignore`
- 索引与记录：`experiments/README.md`、`experiments/<campaign>/README.md`
- 核对：`scripts/checks/check_experiments_layout.py`

## 参考

- 实验产物与证据纪律：[ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top)
- 文档真源与引用：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)
- ADR 写法与提案权：[ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)