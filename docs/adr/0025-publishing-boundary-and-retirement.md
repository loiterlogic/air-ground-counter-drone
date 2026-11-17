<a id="top"></a>
# 发布边界：公开仓库只含源码与文档

> **结论**：公开仓库只含源码、脚本、测试、文档与工具链索引；`experiments/` 只入库 README、`.trae/` 与规格不入库、`docs/archive/` 退役删除；历史由 git 承担，不设归档目录。

## Status

accepted（2026-11-02；2026-11-17 修订：`docs/archive/` 退役，改为「历史只由 git 承担」）

## 背景

项目推送到 GitHub 公开仓库后必须回答一个问题：**哪些是本仓产物，哪些只是本机研发过程物**。首轮推送把编辑器工作流（`.trae/`，73 文件 / 2.6 MB）与逐 run 的实验产物（4625 文件 / 152 MB，含 `config/` 快照、`git_diff.patch`、机器指纹与绝对路径）一起带了进去：既非可复现构建所需，又显著增大克隆体积并暴露本机路径。

同时存在一类**看起来该留、实际是第二真源**的东西：`docs/archive/` 曾同时收 Runbook、ROS1 基线与规格。保留它意味着每个规范工具都要为它开白名单（链接检查的 `HISTORICAL_PREFIXES`、引用纪律的 `EXCLUDED_MARKERS`、产物分类表），等于永久维持一条「这里可以引用历史」的例外。

## 决策

### (a) 公开仓库只放源码、脚本、测试、文档

入库：`src/`、`scripts/`、`docs/`、`.agents/`、`.coordination/`（台账，不含逐轮过程物）、`GLOSSARY.md`、`AGENTS.md`、`toolchain/README.md`、模型资产（如 `wheel.stl`）。

不入库且由 `.gitignore` **精确规则**排除：

```gitignore
/.trae/
/experiments/*
!/experiments/README.md
!/experiments/*/
/experiments/*/*
!/experiments/*/README.md
/experiments/_archive/
/docs/temp/
/docs/paper/
/reference/
/refs/
/scripts/temp/
```

- `experiments/` 只放行索引与各 campaign 的 `README.md`（无机器路径）；run 产物本地保留、不随 git 推送。
- `/reference/`（旧树）与 `/refs/`（外部参照项目）规则**保留**：用户可能从备份恢复，规则留着可避免再次出现数百 MB untracked。
- 体积与机器指纹的边界理由见 [ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top)。

### (b) 历史只由 git 承担

- **不设** `docs/archive/`、历史规格目录、旧编号映射表或任何第二真源。被取代、被淘汰的内容**删除**；需要时 `git log -- <路径>` / `git show <rev>:<路径>` 取回。
- 删除前先改引用，不留死链；不得以「历史证据」为由拒绝清理引用（[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)(c)）。
- 规格、评审快照、一次性过程物一律不迁归档目录，其**结论**归 ADR 正文。

### (c) 技能与协作资产放在 DSH 默认扫描根

- 项目技能整目录放 `.agents/skills/<name>/`，入库（无密钥、无本机路径、无生成物）。
- 技能里的工具名必须是当前真实存在的；需要环境事实时自己读文件 / 跑只读命令，不把「我该查什么」推给用户；工具缺失时给**明确的文件读取回退**，不假装调用不存在的工具。
- 协作三件套（`request` / `report` / `review`）入库，逐轮过程物与锁文件不入库（[ADR-0026](0026-leader-worker-collaboration-and-batch-authorization.md#top)）。

### (d) 退役物的处置只有一种：删除

已停用的功能（旧树、旧视觉路径、评审快照目录、暂停开关文件、占位规划器）一律**删除**，不留转发文件、不留软链、不迁归档。与「不重写历史」的分工是：**活文件里的引用先改，被删对象本身进 git 历史**。

- 「无活跃引用指向归档」的判据 = 没有旧路径、没有把历史当当前执行入口；为凑「零命中」而删掉有效的历史叙述等于伪造记录。
- 退役物清单与防复活闸门归 [路线分支治理](../conventions/路线分支治理.md#current)，由 `test_retirement_ledger.py` 机械核对。

### (e) 索引由脚本生成，不手改

`docs/adr/README.md` 由 `scripts/tools/adr_index.py` 生成，`--check` 是防漂移门禁；`scripts/README.md` 由 `test_scripts_index.py` 核对。**不**手改任一索引。

## 不做什么

- **不**发布 `experiments/` 的 run 产物、`.trae/`、规格、私人文档。
- **不**设 `docs/archive/` 或任何历史归档目录；**不**保留被淘汰正文的副本。
- **不**因换目录把被忽略的内容 `git add -f` 静默提交。
- **不**改写 git 历史之外的历史；引用与叙述按当前态写，审计由 git 承担。
- **不**把退役物留着「备用」；重启同一能力按新决策立项，不复活旧文件。
- **不**手改 ADR 索引或脚本索引。

## Consequences

- **正面**：公开仓库只含源码 / 文档，克隆体积从 ~150 MB 降到源码量级，本机路径与内部规格不外泄；规范工具不再需要历史白名单（检查面反而变大）；「暂停」「退役」都回到单一真源。
- **代价 / 限制**：公开 clone 不含实验 run 产物与私人材料，需要时必须在本机仓库操作；**旧树事实本机不可再核对**，对旧树的溯源只能引既有 ADR 正文记录。
- **验证**：`python3 scripts/checks/docs/docs_link_check.py` 返回 0；`git ls-files` 中无被忽略路径；`.gitignore` 规则与实际目录一一对应。

## 代码位置

- 排除规则：`.gitignore`
- 链接与引用门禁：`scripts/checks/docs/docs_link_check.py`、`scripts/checks/self/test_reference_discipline.py`
- 退役台账：`scripts/checks/self/test_retirement_ledger.py`、`docs/conventions/路线分支治理.md#current`

## 参考

- 文档真源与引用纪律：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)
- 实验产物与证据：[ADR-0006](0006-experiment-artifacts-and-evidence-discipline.md#top)
- 项目定位：[ADR-0001](0001-project-positioning-and-execution-scope.md#top)
- 协作机制：[ADR-0026](0026-leader-worker-collaboration-and-batch-authorization.md#top)
