#!/usr/bin/env python3
"""adr_index.py — 从 docs/adr/*.md 生成 ADR 索引（`docs/adr/README.md`）。

为什么自动生成
--------------
ADR 按主题维护当前态，手写索引必然漂移。索引只从**文件本身**读：

 * 编号：文件名前缀 `NNNN-`
 * 标题：文件内第一个 `# ` 一级标题
 * Status：`## Status` 节的第一段非空正文（保留完整原文，含括号里的日期/来源/限定）
 * 结论：优先取一级标题下方的 `> **结论**：…` 导语；缺失时回退到 `## 决策` / `## 背景与决策` / `## Decision` 节的首段（截断到一行）

**不猜状态**：状态就是 `## Status` 里写的原文；脚本不从标题或正文推断
`accepted`，也不把"暂停"当成"废止"（暂停事实由对应 ADR 承载，不改变 Status）。

用法
----
    python3 scripts/tools/adr_index.py            # 生成/覆盖 ADR 索引（docs/adr 下的 README）
    python3 scripts/tools/adr_index.py --check    # 只校验，索引与 ADR 不一致 -> 退出码 1
    python3 scripts/tools/adr_index.py --stdout   # 打印到标准输出，不写文件

退出码
------
 0 成功 / 校验通过
  1  校验不一致（`--check`）
 2 用法或环境错误

归属：`scripts/tools/`（长期工具，可重跑、结果确定），见 ADR-0052。
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

INDEX_NAME = "README.md"
NAME_RE = re.compile(r"^(\d{4})-(.+)\.md$")
H1_RE = re.compile(r"^# +(.+?)\s*$")
H2_RE = re.compile(r"^## +(.+?)\s*$")

STATUS_HEADINGS = ("status",)
DECISION_HEADINGS = ("决策", "背景与决策", "decision", "决策（已采纳 (b)）")
CONCLUSION_CALLOUT_RE = re.compile(r"^>\s*\*\*结论\*\*[：:]\s*(.*)$")

MAX_CONCLUSION = 72


def extract_callout_conclusion(text: str) -> str:
    """从首个二级标题之前的导语中提取 `> **结论**：…`（支持连续引用行）。"""
    lines = text.splitlines()
    chunks: list[str] = []
    collecting = False
    for raw in lines:
        if H2_RE.match(raw):
            break
        stripped = raw.strip()
        if not collecting:
            m = CONCLUSION_CALLOUT_RE.match(stripped)
            if m:
                collecting = True
                if m.group(1).strip():
                    chunks.append(m.group(1).strip())
        else:
            if stripped.startswith(">"):
                body = stripped[1:].strip()
                if not body or body.startswith("**"):
                    break
                chunks.append(body)
            else:
                break
    return " ".join(chunks)


def read_sections(text: str) -> tuple[str, dict[str, str], list[str]]:
    """返回 (一级标题, {二级标题: 该节正文}, 按出现顺序的二级标题列表)。"""
    lines = text.splitlines()
    title = ""
    sections: dict[str, list[str]] = {}
    order: list[str] = []
    current: str | None = None
    in_fence = False
    for raw in lines:
        if raw.lstrip().startswith(("```", "~~~")):
            in_fence = not in_fence
            if current is not None:
                sections[current].append(raw)
            continue
        if not in_fence:
            h1 = H1_RE.match(raw)
            if h1 and not title:
                title = h1.group(1).strip()
                continue
            h2 = H2_RE.match(raw)
            if h2:
                current = h2.group(1).strip()
                if current not in sections:
                    sections[current] = []
                    order.append(current)
                continue
        if current is not None:
            sections[current].append(raw)
    return title, {k: "\n".join(v) for k, v in sections.items()}, order


def first_paragraph(body: str) -> str:
    """取节内第一段非空正文（跳过标题行、水平线、显式锚点、列表与表头噪声）。

 * 以 `###` 子标题开头的节（合并篇常见：`## 决策` 后直接是 `### (a) …`）跳过子标题行本身，
 继续取子标题下的正文——否则索引「结论」列只会是子标题文字，读不出决定内容；
 * `<a id="…"></a>` 显式锚点行同理跳过（它是导航设施，不是结论）；
 * **表格**压成一句话；表头行（紧跟 `|---|` 分隔行的那行）跳过，否则结论列是列名碎片；
 * 列表项去掉行首 `- ` / `1. ` 标记，避免结论列出现悬空破折号。
    """
    lines = [raw.strip() for raw in body.splitlines()]
    chunks: list[str] = []
    for idx, line in enumerate(lines):
        if not line:
            if chunks:
                break
            continue
        if line.startswith(("---", "***", "___")) and len(line) <= 4:
            if chunks:
                break
            continue
        if not chunks and (line.startswith("#") or line.startswith("<a ")):
            continue  # 子标题 / 显式锚点：跳过，继续找正文
        if line.startswith("|"):
            cells = [c.strip() for c in line.strip("|").split("|")]
            cells = [c for c in cells if c and not set(c) <= {"-", ":"}]
            if not cells:
                continue  # 表格分隔行
            nxt = next((x for x in lines[idx + 1:] if x), "")
            if nxt.startswith("|") and set(nxt) <= set("|-: "):
                continue  # 表头行：下一行是分隔行
            line = " · ".join(cells)
        else:
            line = re.sub(r"^(?:[-*+]|\d+\.)\s+", "", line)
        if line:
            chunks.append(line)
    return " ".join(chunks)


def clean_status(text: str) -> str:
    text = text.strip()
    text = re.sub(r"^[-*]\s*", "", text)
    return text


def clean_conclusion(text: str) -> str:
    text = text.strip()
    # 只剥「列表标记 + 空白」；不能剥掉**加粗**开头的 `*`（旧写法会把 `**X**` 削成 `*X**`）
    text = re.sub(r"^(?:[-*+]|\d+\.)\s+", "", text)
    text = re.sub(r"^\([a-z]\)\s*", "", text)
    text = re.sub(r"\s+", " ", text)
    # 表格行压成一句话
    if text.startswith("|"):
        cells = [c.strip() for c in text.strip("|").split("|")]
        text = " · ".join(c for c in cells if c and not set(c) <= {"-", ":"})
    text = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", text)
    text = text.replace("|", "\\|")
    if len(text) > MAX_CONCLUSION:
        text = text[: MAX_CONCLUSION - 1].rstrip() + "…"
    return text


def collect(adr_dir: Path) -> list[dict[str, str]]:
    entries = []
    for path in sorted(adr_dir.glob("*.md")):
        if path.name == INDEX_NAME:
            continue
        match = NAME_RE.match(path.name)
        if not match:
            continue
        number, slug = match.group(1), match.group(2)
        raw_text = path.read_text(encoding="utf-8", errors="replace")
        title, sections, order = read_sections(raw_text)

        status = ""
        for heading in order:
            if heading.lower() in STATUS_HEADINGS:
                status = clean_status(first_paragraph(sections[heading]))
                break

        conclusion = clean_conclusion(extract_callout_conclusion(raw_text))
        if not conclusion:
            for heading in order:
                if heading.lower() in DECISION_HEADINGS:
                    conclusion = clean_conclusion(first_paragraph(sections[heading]))
                    if conclusion:
                        break
        if not conclusion:
            # 没有决策节：取第一段（单段式 ADR 的正文）
            for heading in order:
                if heading.lower() in STATUS_HEADINGS or heading.lower() == "date":
                    continue
                candidate = clean_conclusion(first_paragraph(sections[heading]))
                if candidate:
                    conclusion = candidate
                    break

        entries.append(
            {
                "number": number,
                "slug": slug,
                "file": path.name,
                "title": (title or slug).replace("|", "\\|"),
                "status": (status or "（未标注）").replace("|", "\\|"),
                "conclusion": conclusion or "—",
            }
        )
    return entries


def _ceiling(entries: list[dict[str, str]]) -> str:
    """本表里**最大**的 ADR 编号（4 位补零）—— 取**最大**而非"条数"（历史并入/删除会留空号）。"""
    nums = []
    for e in entries:
        m = re.match(r"(\d{4})", str(e.get("number") or e.get("file") or ""))
        if m:
            nums.append(int(m.group(1)))
    return "%04d" % max(nums) if nums else "0000"


def render(entries: list[dict[str, str]]) -> str:
    accepted = sum(1 for e in entries if e["status"].lower().startswith("accepted"))
    deferred = sum(1 for e in entries if e["status"].lower().startswith("deferred"))
    other = len(entries) - accepted - deferred
    lines = [
        '<a id="adr-index"></a>',
        "# ADR 索引（自动生成）",
        "",
        "> **本文件由 `scripts/tools/adr_index.py` 生成，请勿手改**；改了会被 `--check` 抓到。",
        "> 规则：编号与标题取自文件名与一级标题，`Status` 与「结论」取自各篇正文，**不推断、不改写**。",
        "> 用法：查决策先扫本表 → 只打开命中的 1–2 篇；**不要**靠 `grep` 全目录。",
        "> 全量决策仍以各 ADR 正文为准；本表只是索引。状态与写法见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)。",
        "> 本索引列出全部现行文件；被并入的编号留空、不重用，历史与合并关系由 git 回答。",
        "> **新裁定优先并进现有 ADR 并压缩重写，不单开一页**（并入即删页；写法与并入见 [ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)）。ADR 随主题增长，不随裁定次数增长。",
        "",
        "## 怎么用",
        "",
        "- 查决策先扫本表，再打开命中的 1–2 篇；写法与提案规则见 "
        "[ADR-0050](0050-adr-self-contained-and-proposal-rights.md#top)。",
        "- `Status` 与「结论」是正文摘录（不推断）；`accepted` 表示决策有效，不代表实施完成；"
        "`deferred` 不等于废止。",
        "",
        "## 统计",
        "",
        f"- 合计 **{len(entries)}** 篇：`accepted` {accepted} 篇、`deferred` {deferred} 篇"
        + (f"、其它 {other} 篇" if other else ""),
        "",
        "## 索引表",
        "",
        "| 编号 | 标题 | Status | 结论 |",
        "|---|---|---|---|",
    ]
    for e in entries:
        link = f"[{e['number']}](./{e['file']})"
        lines.append(f"| {link} | {e['title']} | {e['status']} | {e['conclusion']} |")

    lines.append("")
    lines.append("## 相关")
    lines.append("")
    lines.append("- 文档分层、当前态与引用纪律："
                 "[ADR-0002](./0002-docs-source-of-truth-and-reference-discipline.md#top)")
    lines.append("- ADR 写法、精简自足与提案权："
                 "[ADR-0050](./0050-adr-self-contained-and-proposal-rights.md#top)")
    lines.append("- 新增 ADR 的模板：[`.agents/skills/domain-modeling/ADR-FORMAT.md`](../../.agents/skills/domain-modeling/ADR-FORMAT.md)")
    lines.append("")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="生成/校验 docs/adr/README.md 索引")
    parser.add_argument("--check", action="store_true", help="只校验，不一致则退出码 1")
    parser.add_argument("--stdout", action="store_true", help="打印到标准输出，不写文件")
    parser.add_argument("--root", default=None, help="项目根（默认为本脚本上一级）")
    args = parser.parse_args(argv)

    root = Path(args.root).resolve() if args.root else Path(__file__).resolve().parents[2]
    adr_dir = root / "docs" / "adr"
    if not adr_dir.is_dir():
        print(f"[ERROR] 未找到 ADR 目录：{adr_dir}", file=sys.stderr)
        return 2

    entries = collect(adr_dir)
    if not entries:
        print(f"[ERROR] {adr_dir} 下没有匹配 NNNN-slug.md 的 ADR", file=sys.stderr)
        return 2

    rendered = render(entries)
    index = adr_dir / INDEX_NAME

    if args.stdout:
        print(rendered)
        return 0

    if args.check:
        if not index.is_file():
            print(f"FAIL：索引不存在：{index}", file=sys.stderr)
            return 1
        current = index.read_text(encoding="utf-8", errors="replace")
        if current.rstrip("\n") != rendered.rstrip("\n"):
            print("FAIL：docs/adr/README.md 与 ADR 不一致，请运行 `python3 scripts/tools/adr_index.py` 重新生成", file=sys.stderr)
            cur_lines = current.splitlines()
            new_lines = rendered.splitlines()
            for i in range(max(len(cur_lines), len(new_lines))):
                a = cur_lines[i] if i < len(cur_lines) else "<缺行>"
                b = new_lines[i] if i < len(new_lines) else "<缺行>"
                if a != b:
                    print(f"  首个差异在第 {i + 1} 行：", file=sys.stderr)
                    print(f"    索引：{a[:160]}", file=sys.stderr)
                    print(f"    期望：{b[:160]}", file=sys.stderr)
                    break
            return 1
        print(f"PASS：ADR 索引与 {len(entries)} 篇 ADR 一致")
        return 0

    index.write_text(rendered, encoding="utf-8")
    print(f"已生成 {index}（{len(entries)} 篇 ADR）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
