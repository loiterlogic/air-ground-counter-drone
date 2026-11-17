<a id="top"></a>
# 脚本单树与基础库

> **结论**：仓库级脚本收成一棵树：lib ≤5 个基础库、checks 判据、run 入口、tools 工具、temp 一次性；不得再出现第二套测试树或归档脚本目录。

## Status

accepted（2026-11-17）

## 背景

仓库里同时存在根 `tests/`、`scripts/tests/`、`scripts/research/`、`scripts/archive/` 与 `scripts/` 顶层工具，合计约 40,054 + 24,835 行，接近全仓一半；70 个 `check_*.py`，69 个文件各自复制或导入 `checklib`。同一个「起仿真、判 PASS/FAIL、落证据」的流程被抄成多份，一次性脚本跑完不删，研究期脚本「暂停但保留」，最终没人能判断哪个是现行入口。

本 ADR 把脚本收成**一棵树 + 一个基础库**，并规定临时脚本的生死。

## 决策

### (a) 一棵树

仓库级可执行脚本与核查**全部**放在 `scripts/` 下；根 `tests/`、`scripts/tests/` 取消，`scripts/research/`、`scripts/archive/` 删除（不归档）。各包自带的测试留在 `src/<pkg>/test/`，不归本 ADR 管。

### (b) 目录角色

```
scripts/
├── README.md     索引（唯一入口）
├── lib/          共享基础库：可导入、无 CLI 副作用、≤5 个模块
├── checks/       PASS/FAIL 闸门：有退出码，分 offline / sim
├── run/          入口：run_smoke.py、demo、批量跑
├── tools/        长期操作/作者工具：人工运行，不参与冒烟
├── demo/         演示与出图工具
├── maps/         地图作者工具
├── tracking/     跟踪误差取证工具
└── temp/         一次性脚本：不入库，用完删除
```

新增顶层目录需要 ADR；不得再出现第二个测试树或「归档脚本」目录。

### (c) 依赖方向

- 任何目录都可以导入 `lib/`；`lib/` 只依赖标准库与第三方包。
- 脚本之间**不得**互相导入（`checks/`、`tools/`、`run/` 之间也不行）；共享逻辑一律下沉到 `lib/`。
- 不得复制 `lib/` 的代码到临时脚本或工具里。

### (d) 基础库上限 5 个模块

| 模块 | 职责 |
|---|---|
| `checklib` | 断言、PASS/FAIL/SKIP、退出码、结果汇总 |
| `ros_harness` | 启停仿真/节点、ROS 环境、进程与超时 |
| `evidence` | run 身份、manifest、归档与取回校验 |
| `report` | JSON/表格/Markdown 输出 |
| `cli` | 参数解析、路径与项目根解析 |

加第 6 个模块需要 ADR；模块职责重叠时先合并，不按脚本分家。

### (e) 命名

- `snake_case`；`checks/check_<subject>.py`、`run/run_<subject>.py`、`tools/<subject>.py`、`temp/tmp_<subject>.py`。
- `<subject>` 描述被检查/运行的对象，不带阶段、轮次、批次编号；≤40 字符；一个文件一个目的。
- 已有文件迁移时按角色改名，不保留旧名别名。

### (f) 临时脚本的生命周期

1. 需要一次性脚本：写 `temp/tmp_<subject>.py`，只导入 `lib/`，不复制逻辑。
2. 用完即删；`temp/` 不入库（`.gitignore`）。
3. 同一能力第二次被需要：提升为 `tools/`、`checks/` 或 `run/`，并在 README 登记。
4. 提升是常规操作，不需要新 ADR；改变目录角色、依赖方向或库上限才需要 ADR。

### (g) README 是索引，且被机器核对

`scripts/README.md` 用一张表列出**全部非 temp 文件**：`路径 | 用途 | 入口 | 对应 ADR`。表与文件系统不一致即失败，由 `scripts/checks/check_scripts_index.py` 在冒烟中断言。新增、移动、删除脚本必须同步改表。

### (h) 单一冒烟入口

`scripts/run/run_smoke.py` 是唯一冒烟入口，按 `offline` / `sim` 分组调度 `checks/`；`run_demo.sh test` 委托给它。不得再维护第二套 smoke 清单。

### (i) 数量上限

- `checks/` ≤22 个（合并同主题断言，不按场景拆）。
- `lib/` ≤5 个模块。
- 顶层目录固定为 (b)；新增需 ADR。
- 总量 ≤33,000 行是迁移预算，不是永久门禁；超过时先合并重复，而不是放宽上限。

## 不做什么（边界）

- **不**保留 `tests/`、`scripts/tests/` 两套测试树。
- **不**设 `scripts/archive/` 或 `scripts/research/`；一次性脚本用完删除，历史查 git。
- **不**允许脚本互相导入或复制 `lib/` 代码。
- **不**为单个脚本建独立环境或复制一份 harness。

## Consequences

- **正面**：找脚本只有一个入口；共享逻辑只有一份；临时脚本不再沉淀；冒烟只有一条命令。
- **代价**：一次大规模 `git mv` 会打断旧路径，需同步更新 ADR、README、`experiments/` 里的命令串；`git log --follow` 可追溯。
- **验证**：`check_scripts_index.py` 校验索引，`run_smoke.py` 校验 checks 可跑，引用纪律闸门校验路径可解析。

## 代码位置

- 目标树与说明：`scripts/README.md`
- 基础库：`scripts/lib/`
- 核查与入口：`scripts/checks/`、`scripts/run/run_smoke.py`

## 参考

- 文档真源与引用：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)
- ADR 写法与提案权：[ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)
- 实验命名与收录：[ADR-0051](0051-experiment-naming-and-retention.md#top)