#!/usr/bin/env python3
"""文档只写当前态：ADR / conventions 不得保留过程叙事与被取代正文（ADR-0002）。

只读。退出码 0 通过 / 1 违规 / 2 用法错误。
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ADR = ROOT / 'docs' / 'adr'
CONV = ROOT / 'docs' / 'conventions'
H2 = re.compile(r'^## +(.+?)\s*$', re.M)
MARKERS = re.compile(r'此前|当时|一度|本轮|上一轮|复盘|实测结果|历史沿革|原为|已修正')
SKIP_SECTIONS = ('不做什么', '被否', '边界')


def sections(text: str):
    marks = list(H2.finditer(text))
    out = []
    for i, m in enumerate(marks):
        start = text.find('\n', m.end())
        end = marks[i + 1].start() if i + 1 < len(marks) else len(text)
        body = text[start + 1:end] if start >= 0 else ''
        out.append((m.group(1).strip(), body, text.count('\n', 0, start) + 2))
    return out


def scan(path: Path, is_adr: bool):
    problems = []
    text = path.read_text(encoding='utf-8', errors='replace')
    blocks = sections(text)
    rel = path.relative_to(ROOT)
    status = next((b for h, b, _ in blocks if h == 'Status'), '')
    if is_adr and 'superseded by ADR-' in status:
        nonblank = sum(1 for line in text.splitlines() if line.strip())
        body_sections = [h for h, _, _ in blocks if h in ('背景', 'Consequences', '不做什么')]
        long_dec = [h for h, b, _ in blocks if h == '决策' and sum(1 for x in b.splitlines() if x.strip()) > 2]
        if nonblank > 12 or body_sections or long_dec:
            problems.append('%s: superseded 篇仍保留正文（只允许标题 / Status / 一句指针）' % rel)
    for heading, body, start in blocks:
        if any(k in heading for k in SKIP_SECTIONS):
            continue
        for i, line in enumerate(body.splitlines()):
            if '不写' in line or '禁止' in line:
                continue
            if MARKERS.search(line):
                problems.append('%s:%d %s（过程叙事）' % (rel, start + i, line.strip()[:60]))
    return problems


def main() -> int:
    problems = []
    for path in sorted(ADR.glob('[0-9]*.md')):
        problems += scan(path, True)
    for path in sorted(CONV.glob('*.md')):
        problems += scan(path, False)
    if problems:
        print('FAIL：文档只写当前态')
        for p in problems:
            print('  ' + p)
        return 1
    print('PASS：ADR / conventions 无过程叙事残留，superseded 篇已压缩')
    return 0


if __name__ == '__main__':
    sys.exit(main())
