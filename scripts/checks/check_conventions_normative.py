#!/usr/bin/env python3
"""conventions 只写规范：必须有来源 ADR、不得写过程叙事 / 决策裁定（ADR-0002、ADR-0050）。

只读。退出码 0 通过 / 1 违规 / 2 用法错误。
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONV = ROOT / 'docs' / 'conventions'
STATUS = re.compile(r'>\s*\*\*Status\*\*：.*来源.*ADR-\d{4}')
MARKERS = re.compile(r'此前|当时|一度|本轮|上一轮|复盘|历史沿革|建议值|实测结果')
HEADINGS = re.compile(r'建议值|实测结果|推导|裁定记录|历史')
H2 = re.compile(r'^#{2,3} +(.+?)\s*$', re.M)


def main() -> int:
    problems = []
    for path in sorted(CONV.glob('*.md')):
        text = path.read_text(encoding='utf-8', errors='replace')
        rel = path.relative_to(ROOT)
        if not STATUS.search(text[:1200]):
            problems.append('%s: Status 缺「来源 ADR-NNNN」' % rel)
        for m in H2.finditer(text):
            if HEADINGS.search(m.group(1)):
                problems.append('%s: 标题疑似决策/结果（%s）' % (rel, m.group(1)))
        for i, line in enumerate(text.splitlines(), 1):
            if '不写' in line or '禁止' in line or '不得' in line:
                continue
            if MARKERS.search(line):
                problems.append('%s:%d %s（过程叙事，应移入 ADR）' % (rel, i, line.strip()[:60]))
        if re.search(r'\]\([^)]*(GLOSSARY\.md|' + "'docs'" + r'/' + "'plan'" + r'/)', text):
            problems.append('%s: 不得链接术语表或临时计划' % rel)
    if problems:
        print('FAIL：conventions 只写规范')
        for p in problems:
            print('  ' + p)
        return 1
    print('PASS：conventions 均有来源 ADR，无过程叙事/决策裁定残留')
    return 0


if __name__ == '__main__':
    sys.exit(main())
