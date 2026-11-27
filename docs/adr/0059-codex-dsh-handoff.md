<a id="top"></a>
# Codex、反重力与 dsh 分工及双向插件交接

> **结论**：Codex 与反重力（Antigravity）同级，负责复杂技术工作，dsh 自主执行实验与资料整理。双方各自的桥接插件派发任务、回报结果，交接文件保留可复核的记录，桥接不可用时由用户转交。

## Status

accepted（2026-11-20，用户裁定；2026-11-26 并入反重力）

## 决策

<a id="roles"></a>
### 分工

| 角色 | 职责 |
|---|---|
| Codex / 反重力 | 与用户分析问题，研究和实现算法，研究 `refs/` 并优化系统性能，诊断和修复复杂缺陷。需要实验、采集或常规调研时，写明要回答的问题和交付要求。两者同级，任一方派发即构成一次交接。 |
| dsh | 跑实验、采集和整理数据、编写实验脚本、做资料检索与归纳。自主决定执行方法、顺序、运行次数、重试和采样量。 |
| 用户 | 确定任务目标，裁定超出授权范围的事项，必要时协助恢复交接。 |

dsh 可修复根因明确、改动局部、能直接复验的浅显缺陷，例如实验脚本中的明显拼写或路径错误。涉及算法、接口、指标口径、跨模块行为或根因不明的缺陷，dsh 保留证据并写明待 Codex 或反重力处理的问题。浅显缺陷即使已经修复，也须留记录和复验结果。

Codex 与反重力定义技术问题、固定的对照条件、成功判据和所需交付物。实验执行方案和次数上限由 dsh 自行决定，发起方不设跑几次就停之类的执行预算。既有[硬约束](0020-package-boundaries-and-runtime-topology.md#hard-constraints)和[实验产物规范](../conventions/实验产物规范.md#top)适用于双方。发现硬约束违反时立即停下并报告。

发起方先用代码、现有证据和可行性计算解决可以离线判断的问题。新链路仍有运行疑点时，首份交接单只验证最小的待观测行为，以取得指定证据或定位首个阻塞为出口。正式批次另行派发，前提是关键链路已核验，并且所有验收门都能在既定成本内达到。

<a id="flow"></a>
### 交接流程

同一套流程由两个等价的桥接实现承载：Codex 用 `dsh-bridge`，反重力用 `dsh-bridge-antigravity`。两者的工具名、任务单、报告和收尾规则一致，差别只有回报通道。

1. 发起方通过其桥接的 `dsh_run_task` 以仓库根为工作目录派发。工具写入 `.handoff/tasks/<任务名>/request.md`，记录基线、目标、条件、成功判据、交付物和需续接的问题。派发文本包含任务名、任务单路径和回报要求。dsh 桌面端的 `dsh-agent-bridge` 接收任务并创建会话，把发起方会话号记进 `~/.dsh/codex-bindings.json`（`kind` 区分 `codex` 与 `antigravity`）作为回报绑定。
2. dsh 按任务单执行并复核，在同目录的 `report.md` 写入最终结论、实际版本与配置、复验依据、产物路径和待续接事项。做过浅显修复时，记录改动和复验结果。完成、阻塞或证据不足时，按绑定调用 `dsh-codex-report` 的 `report_to_codex` 或 `dsh-antigravity-report` 的 `report_to_antigravity`，把摘要和报告路径送回发起会话。报告默认写进派发时记录的任务名目录，发起方另给名字时以其为准。
3. 发起方确认派发成功后立即结束本轮回复，禁止挂起等待或轮询。收到 dsh 回报或用户要求续接时，读取最终报告，核对证据后继续。派发回执和工具写入的在途占位报告只证明已派发。恢复会话或遇到发送超时时，先查原会话及交接文件，确认未派发再重试，避免重复执行和覆盖已有材料。
4. 桌面桥接不可用时，`dsh-bridge` 与 `dsh-bridge-antigravity` 均可回退到 headless，发起方从任务目录读取结果。缺少会话绑定或回报失败时，dsh 保留最终报告并在自己的会话给出路径，发起方可直接查读。插件和文件交接均无法完成时，请用户转交任务单或报告路径。

<a id="workspace"></a>
### 工作区

`.handoff/` 在仓库根目录，`.handoff/README.md` 提供模板。任务材料按任务分目录，本地忽略。

Codex、反重力和 dsh 在任务进行中就把需要保留的内容放到对应位置。实验数据、日志和证据按[实验产物规范](../conventions/实验产物规范.md#top)落到 `experiments/`，需保留的脚本放到 `scripts/` 下对应目录，长期裁定写进相应 ADR，待办写进对应计划。交接单记录这些产物的路径，随任务进展补全。

任务完成后，由负责收口的一方确认所需产物已归位且报告已被接收方处理，再删除该任务的 `.handoff/tasks/<任务名>/` 整个目录。无需发起方续接的任务由 dsh 确认回报已处理后收口。需发起方续接的任务由发起方完成后清理。确实无法判断能否收口时，用提问工具向用户确认。

## Consequences

- 各方在各自会话工作。任务单提供完整的执行上下文，报告提供复核入口。
- 实时回报依赖会话绑定，共享的交接文件支持重启和 headless 情况下接续。
- 反重力与 Codex 的桥接是同构实现：新增一方只需一套 MCP server 和一个回报插件，dsh 侧不区分发起方。

## 代码位置

- 项目入口：[AGENTS.md](../../AGENTS.md#handoff)。
- 操作与模板：[交接工作区](../../.handoff/README.md#top)。
- 桥接实现：Codex 用 `/home/chen/.codex/mcp-servers/dsh-bridge/server.mjs`，反重力用 `/home/chen/.codex/mcp-servers/dsh-bridge-antigravity/server.mjs`（MCP 配置在 `~/.gemini/config/mcp_config.json`）。dsh 侧为 `~/.dsh/local-plugins/dsh-agent-bridge`、`dsh-codex-report`、`dsh-antigravity-report`。
- 发布边界：[ADR-0025](0025-publishing-boundary-and-retirement.md#top)，忽略规则在 `.gitignore`。
- 并入：《协作机制：同进程双模型分工与批次授权》
