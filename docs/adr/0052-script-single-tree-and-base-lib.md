<a id="top"></a>
# 脚本单树与基础库

> **结论**：仓库级脚本收成一棵树：`lib/` ≤5 个基础库、`checks/` 判据、`run/` 入口、`tools/` 工具、`temp/` 一次性；不得再出现第二套测试树或归档脚本目录。

## Status

accepted（2026-11-17）

## 决策

### (a) 一棵树

仓库级可执行脚本与核查**全部**放在 `scripts/` 下；根 `tests/`、`scripts/tests/` 取消；`scripts/research/`、`scripts/archive/` 不设。各包自带测试留在 `src/<pkg>/test/`。

### (b) 目录角色

| 目录 | 角色 |
|---|---|
| `lib/` | 共享基础库：可导入、无 CLI 副作用、≤5 个模块 |
| `checks/` | PASS/FAIL 闸门：有退出码，分 offline / sim |
| `run/` | 入口：`run_smoke.py`、demo、批量跑 |
| `tools/` | 长期操作 / 作者工具：人工运行，不参与冒烟 |
| `demo/` | 演示与出图 |
| `maps/` | 地图作者工具 |
| `tracking/` | 跟踪误差取证 |
| `temp/` | 一次性脚本：不入库，用完删除 |

新增顶层目录需要 ADR；不得再出现第二个测试树或「归档脚本」目录。

### (c) 依赖方向

- 任何目录都可以导入 `lib/`；`lib/` 只依赖标准库与第三方包。
- 脚本之间**不得**互相导入；共享逻辑一律下沉 `lib/`。
- 不得复制 `lib/` 代码到临时脚本或工具里。

### (d) 基础库清单与上限

`checklib`（断言 / 退出码 / 分类）、`grid_geometry`（栅格几何与 EDT）、`perception_quality`（感知质量指标）、`map_stability_recompute`（地图稳定性复算）。

每个模块只承担一类职责；新增模块须 ADR，职责重叠时先合并。

### (e) 临时脚本的生命周期

1. 需要一次性脚本：写 `temp/tmp_<subject>.py`，只导入 `lib/`。
2. 用完即删；`temp/` 不入库。
3. 同一能力第二次被需要：提升为 `tools/`、`checks/` 或 `run/`，并在 README 登记。
4. 提升是常规操作，不需要新 ADR；改变目录角色、依赖方向或库上限才需要 ADR。

### (f) README 是索引，且被机器核对

`scripts/README.md` 列出全部非 temp 文件（`路径 | 用途 | 入口 | 对应 ADR`）；表与文件系统不一致即失败，由 `scripts/checks/self/test_scripts_index.py` 核对。

### (g) 单一冒烟入口

`scripts/run/run_smoke.py` 是唯一冒烟入口，按 `offline` / `sim` 分组调度 `checks/`；`run_demo.sh test` 委托给它。不得维护第二套 smoke 清单。

### (h) 数量上限

- `checks/` 与 `lib/` 不设永久数量上限；新增前先查是否已有同类实现，能合并就合并。
- 顶层目录固定为 (b)。总行数是迁移预算，不是永久门禁。

> 操作规则正文：[目录与命名规范 #scripts-tree](../conventions/目录与命名规范.md#scripts-tree)。

## 不做什么

- **不**保留两套测试树。
- **不**设归档脚本目录或研究脚本目录；一次性脚本用完删除。
- **不**允许脚本互相导入或复制 `lib/` 代码。
- **不**为单个脚本建独立环境或复制一份 harness。

## Consequences

- **正面**：找脚本只有一个入口；共享逻辑只有一份；临时脚本不再沉淀。
- **代价**：移动脚本会打断旧路径，需同步更新 README 与引用。

## 代码位置

- 目标树与说明：`scripts/README.md`
- 基础库：`scripts/lib/`
- 核查与入口：`scripts/checks/`、`scripts/run/run_smoke.py`

## 参考

- 操作规则：[目录与命名规范 #scripts-tree](../conventions/目录与命名规范.md#scripts-tree)
- 文档载体：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)