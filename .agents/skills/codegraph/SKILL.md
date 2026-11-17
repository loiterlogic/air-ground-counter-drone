---
name: codegraph
description: 用本仓已建好的 CodeGraph 索引（.codegraph/）一次拿到符号源码 + 调用路径，替代多轮 grep/读文件的代码定位。当需要理解某段实现「怎么工作」、某个符号在哪儿、X→Y 的调用链、或改动的影响面时使用；只查单一已知字符串时用 grep 即可。
whenToUse: 要定位/理解代码实现（跨文件、调用链、影响面），或用户问「X 怎么实现的」「谁调用 Y」「改 Z 会影响什么」。
---

# CodeGraph（本仓已索引）

`.codegraph/` 已存在（392 文件 / 9.3k 节点），DSH 里注册为 MCP 工具。

## 用法

- 工具：`mcp__codegraph__codegraph_explore(query=...)`。`query` 写符号名、文件名或自然语言问题；**本仓可省略 `projectPath`**（默认 cwd）。
- 返回：相关符号的逐字带行号源码（按文件分组）+ 调用路径 + blast radius（含测试文件）。结果按「已 Read」处理，**不要重复打开同一文件**。
- 别用它做的事：只查一个已知字面量（用 grep）、通读一个具体小文件（用 read）。范围越宽、返回越大（单次 6–10k tokens），一次会话里合并问法。
- 索引维护（本地进程，不花模型 token）：

```bash
codegraph status                 # 是否过期
codegraph sync                   # 增量同步（大改后）
codegraph unlock                 # stale lock
codegraph explore "…"            # 终端侧等价查询
```

## 边界

- 它只覆盖**符号/调用层**事实；ADR、规范、实验结论不在图谱里 —— 那些走 `docs/adr/` 索引与 `docs/conventions/`。
- 索引目录 `.codegraph/` 已加入 `.gitignore`，不入库；`install/ build/ log/` 已被排除。