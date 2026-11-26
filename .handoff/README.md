<a id="top"></a>
# Codex、反重力与 dsh 交接工作区

分工、执行权限和回报条件见 [ADR-0059](../docs/adr/0059-codex-dsh-handoff.md#top)。`tasks/` 在首次交接时创建。

```text
.handoff/
  README.md
  tasks/<任务名>/
    request.md    发起方派发时落盘
    report.md     dsh 写入最终结果
```

## 插件操作

1. 发起方用各自的桥接 `dsh_run_task` 派发，传入任务名、仓库根、任务正文和与任务单模板对应的字段：Codex 用 `dsh-bridge`，反重力用 `dsh-bridge-antigravity`。正文给出任务单路径，并要求 dsh 落盘报告和回报。桌面模式记录返回的 dsh 会话 ID。
2. dsh 先写最终 `report.md`，再按绑定调用回报工具，在 `summary` 中带上结论、报告路径和待接续事项：Codex 派发的用 `dsh-codex-report` 的 `report_to_codex`，反重力派发的用 `dsh-antigravity-report` 的 `report_to_antigravity`。省略可选的 `task_name` 时，报告写进派发时记录的任务名目录，回报只发送摘要。
3. 发起方收到派发回执后按 [ADR-0059](../docs/adr/0059-codex-dsh-handoff.md#flow) 结束本轮。接续时可用 `dsh_list_handoffs` 查任务、`dsh_read_report` 读结果，也可直接读任务目录。重启或派发超时后先查原任务。无法派发时先手动落盘任务单，再依 ADR 接续。

更新任一 DSH 插件后，确认桌面 profile 实际加载的 `node_modules` 副本也已刷新。派发的会话若提示「没有绑定」，先检查 `dsh-agent-bridge` 与对应回报插件对 `~/.dsh/codex-bindings.json` 的读写是否兼容（`kind` 区分 `codex` 与 `antigravity`），并保留任务目录中的最终报告供接续。

## `request.md` 模板

```markdown
# <任务名>

- 目标与背景：要回答的问题、为什么需要这个结果
- 工作基线：分支或提交、需使用的未提交改动或配置
- 条件与判据：必需的场景或对照条件、如何判定通过
- 交付物：发起方（Codex 或反重力）需要的证据、数据或脚本，以及已知的正式存放位置
- 回传：哪些结果会用于发起方的下一步
```

## `report.md` 模板

```markdown
# <任务名> · 结果

- 结论：通过、未通过或尚无法判定，列出实际观测
- 复核依据：实际版本、场景与配置、复现命令或数据来源、已归位的产物路径
- 问题与处理：异常或阻塞；如已修复，记录改动、复验与残余问题
- 待接续：发起方需要处理的问题或可供下一步使用的结果
```

结果通过时也记录必要的产物位置。发现异常即使已修复，也按上述模板写记录，并在回报里给出文件路径。

## 产物归位与清理

任务进行中，把需要保留的产物直接放到项目规定的位置，并在交接时给出路径。任务收口时，按 [ADR-0059 的工作区规则](../docs/adr/0059-codex-dsh-handoff.md#workspace)删除该任务的 `.handoff/tasks/<任务名>/` 整个目录。

