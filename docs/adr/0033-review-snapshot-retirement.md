<a id="top"></a>
# 评审快照目录退役（`docs/reviews/`）

> **结论**：`docs/reviews/` 已删除且**不迁归档**；评审意见的结论归各 ADR 正文，历史原文由 `git show d793126:docs/reviews/...` 取回。

## Status

accepted（2026-11-06）

## 决策

- **删除** `docs/reviews/`：不留转发文件、不留软链、不迁 `docs/archive/`。取回方式是 `git show d793126:docs/reviews/<路径>` 或 `git log --all -- docs/reviews/`。
- **不迁归档的理由**：评审快照每条有结论的意见都已进 ADR 正文，副本属第二真源；而归档目录的语义是「只读查阅、不重写」，迁入等于再造一个必须开白名单的历史目录——正好与退役目的相反。
- **引用改写**：指向 `../reviews/...` 的链接删除，评审项**编号也不保留**（编号不可解析：释义表已随目录删除），改为该评审项的可读标题（如「运行身份与复现」）。历史事实「当时依据哪条评审」由标题保留，不需要查表。
- **防复活**：`docs/reviews` 登记进[路线分支治理](../conventions/路线分支治理.md#current)的退役台账，`scripts/checks/self/test_retirement_ledger.py` 的 `DELETED_PATHS` 断言其不存在，并禁止规范与测试工具里再出现该路径的规则（防「加白名单」式复活）。

## 不做什么

- **不**把评审快照迁进任何归档目录。
- **不**在 ADR 正文里保留 `R-` / `S-` / `F-` 之类评审项编号；活跃区一律零容忍（[引用与注释纪律](../conventions/引用与注释纪律.md#rule)）。
- **不**因为删目录而放宽引用纪律——恰恰相反，白名单项减少，检查面变大。

## Consequences

- **正面**：少一个历史目录、少 3 处白名单例外；引用纪律的检查面变大。
- **代价 / 限制**：原始评审全文不在工作区可读，需要时按 `git show` 取回；取回的是历史文本，其内部链接指向当时的文件，**不可直接当现状读**。
- **验证**：`git ls-files docs/reviews | wc -l` = 0；`docs_link_check.py` 返回 0；`test_retirement_ledger.py` 通过且删目录后变红。

## 代码位置

- 退役台账：`scripts/checks/self/test_retirement_ledger.py`（`DELETED_PATHS`）
- 引用纪律：`scripts/checks/self/test_reference_discipline.py`
- 链接检查：`scripts/checks/docs/docs_link_check.py`

## 参考

- 文档真源与引用纪律：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)
- 发布边界与退役清理：[ADR-0025](0025-publishing-boundary-and-retirement.md#top)
