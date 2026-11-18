#!/usr/bin/env python3
"""临时物与退役目录：plan 目录只留 README；docs/archive、docs/reviews、根 tests/ 不得复活。

只读。退出码 0 通过 / 1 违规 / 2 用法错误。
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PLAN = ROOT / 'docs' / 'plan'
RETIRED = (ROOT / 'docs' / 'archive', ROOT / 'docs' / 'reviews', ROOT / 'tests')


def main() -> int:
    problems = []
    if not PLAN.is_dir():
        problems.append('plan 目录缺失')
    else:
        entries = sorted(p.name for p in PLAN.iterdir())
        if entries != ['README.md']:
            problems.append('plan 目录只能有 README.md，实际：%s' % ', '.join(entries))
    for path in RETIRED:
        if path.exists():
            problems.append('%s/ 不得存在（已退役目录）' % path.relative_to(ROOT))
    if problems:
        print('FAIL：临时物 / 退役目录')
        for p in problems:
            print('  ' + p)
        return 1
    print('PASS：docs/plan 只有 README；退役目录未复活')
    return 0


if __name__ == '__main__':
    sys.exit(main())
