<a id="top"></a>

# ADR 轻量写法（本仓库）

规则本体见 [ADR-0050](../../../docs/adr/0050-adr-self-contained-and-proposal-rights.md#top) 与 [ADR-0002](../../../docs/adr/0002-docs-source-of-truth-and-reference-discipline.md#top)。
ADR 放 `docs/adr/`，四位编号递增、**不复用**（并入/取代后留空）。软控篇幅 **~120 行**（人机共识，不写形式检查脚本）。

## 精简自足（只写代码看不出的东西）

读者打开一篇 ADR 应快速看清：**选了什么、为什么、关键不变量/边界、不做什么、代码在哪**。
参数默认值归 YAML，算法流程归代码，验收数据归单测与 `experiments/`——ADR 不复述。

## 模板

```md
<a id="top"></a>
# {结论式标题：一句话说清选了什么}

> **结论**：{1–2 句概括现行裁定与核心边界}

## Status

accepted（YYYY-MM-DD）

## 决策

### (a) {子决定}

{选了什么、为什么、关键不变量/边界与失效条件；不抄参数表与代码流程}

## 不做什么 / 被否方案

- **{方案}** —— 否因：{具体理由，防日后重提}

## Consequences

- **正面 / 代价**：...

## 代码位置

- {核心文件 / 配置真源 / 对应单测}

## 参考

- {相关 ADR 与契约锚点，不复述其内容}
```

必备节：标题、`## Status`、`## 决策`、`## 代码位置`；其余按需省略。

## Status 与生命周期

- `## Status` 保持**单行**，不用 YAML frontmatter：`accepted（YYYY-MM-DD）`、`deferred（阻塞：…）`、`proposed（YYYY-MM-DD）`。
- **更新直接改写现状并删旧细节**，不往末尾叠补丁、不写过程流水、不引用 `plan` / 轮次 / 评审编号。
- **并入或取代即整页删除**，不留「由 ADR-NNNN 取代」墓碑页；编号留空不重用，历史查 git。
- **暂停 ≠ 废止**：被暂停路线的 ADR 保持 `accepted`。

## 门槛与索引

仅在**难以逆转 + 没上下文会奇怪 + 真实取舍**三条同时成立时才写 ADR；同一主题优先并入已有 ADR。
新增、改标题或删页后，按需运行索引生成器（非日常冒烟阻塞项）：

```bash
python3 scripts/tools/adr_index.py          # 重新生成 docs/adr/README.md
python3 scripts/tools/adr_index.py --check  # 校验索引一致（也含在 ./run_demo.sh test --only docs）
```
