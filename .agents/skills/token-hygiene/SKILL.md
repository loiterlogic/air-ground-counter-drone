---
name: token-hygiene
description: 本仓的上下文与工具使用纪律：读文件先用 CodeGraph/grep 定位再按区间读，长输出在命令里就掐掉，宽探索交给子代理，最后只把结论留在主上下文。当任务要跨多文件/多包读代码、跑构建或测试、翻日志、做大范围检索时使用。
whenToUse: 需要读 >2 个文件、跑 colcon/pytest/ros2 之类会吐大量输出的命令、或跨 9 个包做检索/排障时。
---

# 上下文与工具纪律（本仓实测版）

目标只有一个：**让主上下文里留下结论和证据位置，而不是原始输出**。本仓 3 天实测：2491 步里 56.6% 的步跑在 >150k 上下文，吃掉 82.8% 的输入 token；工具结果中 `bash` 占 61%、`read` 占 26%。下面每条都对着这两个数字。

## 1. 读文件：先定位，再按区间读

- 先在 **CodeGraph** 里问（`mcp__codegraph__codegraph_explore`），`query` 写符号名/文件名，`maxFiles` 压到 **3–4**（默认 12 会整段吐源码）。结果按「已 Read」处理，不要重复打开同一文件。
- 只知道字面量就 `grep -n`；拿到行号后 `read offset=行-40 limit=120`，**别整文件读**。本仓 191 次 `read` 里 139 次是整文件读，平均 7.9k 字符。
- 整文件读只在两种情况下允许：文件 < 400 行，或你要逐字重写整个文件。
- 看日志/数据用窄切片：`sed -n '1,80p'`、`head/tail`、`grep -n`，不要 `cat` 大文件。

## 2. 长输出：在命令里就掐掉尾巴

每条会吐大量输出的命令自带过滤器，让**命令**替你裁，而不是事后靠工具压缩：

```bash
colcon build --packages-select agc_sim 2>&1 | tail -n 60
pytest -q tests 2>&1 | tail -n 40
ros2 launch ... 2>&1 | tee /tmp/launch.log | grep -E "error|Error|FAIL|warn" | head -40
git log --oneline -5        # 不要 git log
rg -n "pattern" src | head -30
```

- 构建/仿真/训练超过 ~2 分钟就 `run_in_background` + `job_output`，不要前台干等。
- 需要完整日志时写文件（`| tee /tmp/xxx.log`），后续用 `grep -n` 取证，不要把全文读回上下文。
- **不要把 >20 行脚本塞进 bash 参数**（本仓 524 次 heredoc、1.45M 字符）：写到 `scripts/temp/`（项目规则 5）或用 `edit` hunk。命令参数会留在历史里，每一步都被重放。

## 3. 宽探索：交给子代理，只要结论

何时下放：要跨 >2 个包找实现、要读 >5 个文件才能回答、要按类别翻一屏日志。主会话只保留结论，子会话的读量随它结束消失。

```text
subagent(description="定位 X 的实现与调用链",
  prompt="目标：回答 <一句话问题>。范围：src/agc_*。只读，不改文件。
         先用 codegraph_explore（maxFiles=3），再按行号读区间；不要整文件读、不要 cat。
         返回：≤15 行结论 + 每条结论的 文件:行 证据 + 你排除掉的假设（≤5 行）。")
```

- 子代理的 prompt 里写死「返回格式」和「不许改文件」，否则它会把中间过程回吐回来。
- 线程/分支式分析用 `subagent_fork` 没有时就 `subagent`；同一问题不要开两个子代理重复读同一批文件。

## 4. 留档而不是留话

阶段结论写进 ADR/plan/实验产物，后续会话读窄切片。**可再取回的内容（文件、ADR、CodeGraph 索引、后台日志）不留在对话里；唯一的证据（编译报错行、失败栈）必须留在上下文或日志里。**

## 度量

```bash
dsh-fast-mode-report --since 1d      # 输入/步、步/轮、TTFT
```

看三个数就够：每会话输入 token、>150k 上下文步占比、同一事实重复读的次数。前两个降下来才算有效。