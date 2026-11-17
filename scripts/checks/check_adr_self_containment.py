#!/usr/bin/env python3
"""ADR 自足性核查：Status 单行、无合并史、无临时物引用、结论行非空（ADR-0050）。

只读；不修改 docs/adr/。退出码：0 通过，1 有违规，2 用法/环境错误。
"""
from __future__ import annotations

import argparse
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
ADR = os.path.join(ROOT, 'docs', 'adr')

STATUS_RE = re.compile(r'^## Status\s*$', re.M)
H2_RE = re.compile(r'^## ', re.M)

# Status 允许的取值前缀（ADR-0050 (b)）
ALLOWED_STATUS = ('accepted', 'deferred', 'superseded by ADR-', 'proposed')

# 合并史 / 旧编号 / 临时物引用：出现在 ADR 正文即失败
FORBIDDEN = (
    # 合并史：只禁「由 ADR-NNNN 合并 / 由 00xx 合并」这类记录，不禁「合并」作技术动词
    (re.compile(r'由\s*ADR-?\d{2,4}\s*合并'), '合并史'),
    (re.compile(r'由\s*\d{2,4}\s*合并'), '合并史'),
    (re.compile(r'^\s*合并映射', re.M), '合并映射表'),
    # 临时计划 / 归档被当作决策依据（以链接形式引用）
    (re.compile(r'\]\([^)]*docs/plan/'), '临时计划被引用为依据'),
    (re.compile(r'\]\([^)]*docs/archive/'), '归档被引用为依据'),
    # 评审编号 / 轮次 / 章节号
    (re.compile(r'\bR-\d{2,3}\b'), '评审编号'),
    (re.compile(r'round-\d+'), '轮次编号'),
    (re.compile(r'§\s*\d'), '章节号引用'),
)

REQUIRED_HEADINGS = ('## Status', '## 决策', '## 代码位置')


def read(path):
    with open(path, encoding='utf-8') as f:
        return f.read()


def sections(text):
    """返回 {二级标题: 正文}；标题保持原文（不含 `## `）。"""
    out = {}
    marks = list(H2_RE.finditer(text))
    for i, m in enumerate(marks):
        nl = text.find('\n', m.end())
        name = text[m.end():nl if nl >= 0 else len(text)].strip()
        end = marks[i + 1].start() if i + 1 < len(marks) else len(text)
        out[name] = text[nl + 1:end] if nl >= 0 else ''
    return out


def status_block(text):
    sec = sections(text)
    for name, body in sec.items():
        if name == 'Status':
            return body
    return None


def check_one(path):
    """返回问题列表（空 = 通过）。"""
    name = os.path.basename(path)
    text = read(path)
    problems = []
    warnings = []

    # 1) 必备小节
    for h in REQUIRED_HEADINGS:
        if not re.search(r'^%s\s*$' % re.escape(h), text, re.M):
            problems.append('缺必备小节 %r' % h)

    # 2) Status 单行且取值合法
    body = status_block(text)
    if body is None:
        problems.append('缺 ## Status')
    else:
        lines = [ln.strip() for ln in body.splitlines() if ln.strip()]
        if not lines:
            problems.append('Status 为空')
        else:
            if len(lines) > 1:
                problems.append('Status 不是一行（%d 行）' % len(lines))
            first = lines[0]
            if not first.startswith(ALLOWED_STATUS):
                problems.append('Status 取值非法：%r' % first[:40])

    # 3) 结论行（新格式；存量篇目作为告警列出，不判失败）
    if not re.search(r'^>\s*\*\*结论\*\*', text, re.M):
        warnings.append('缺「> **结论**」行')

    # 4) 禁内容（跳过围栏代码块）
    stripped = re.sub(r'^```.*?^```', '', text, flags=re.S | re.M)
    for pat, label in FORBIDDEN:
        m = pat.search(stripped)
        if m:
            problems.append('%s：%r' % (label, m.group(0)[:30]))

    # 5) 禁用索引里的合并映射
    if '合并映射' in text:
        problems.append('含合并映射表')

    return problems, warnings


def main(argv=None):
    ap = argparse.ArgumentParser(description='ADR 自足性核查（ADR-0050）')
    ap.add_argument('--adr-dir', default=ADR, help='ADR 目录（默认 docs/adr）')
    args = ap.parse_args(argv)

    if not os.path.isdir(args.adr_dir):
        print('[ERROR] ADR 目录不存在：%s' % args.adr_dir, file=sys.stderr)
        return 2

    files = sorted(f for f in os.listdir(args.adr_dir)
                   if re.match(r'^\d{4}-.*\.md$', f))
    if not files:
        print('[ERROR] ADR 目录下没有编号篇目', file=sys.stderr)
        return 2

    bad = []
    no_conclusion = []
    for f in files:
        problems, warnings = check_one(os.path.join(args.adr_dir, f))
        if problems:
            bad.append((f, problems))
        if warnings:
            no_conclusion.append(f)

    print('核查 %d 篇（Status 单行 / 必备小节 / 禁内容）' % len(files))
    if no_conclusion:
        print('  告警：%d 篇尚未使用「> **结论**」行（索引暂取决策首段，见 ADR-0050）'
              % len(no_conclusion))
    if bad:
        for f, problems in bad:
            for p in problems:
                print('  FAIL %s: %s' % (f, p))
        print('\nFAIL：%d 篇不合规' % len(bad))
        return 1
    print('PASS：全部合规')
    return 0


if __name__ == '__main__':
    sys.exit(main())
