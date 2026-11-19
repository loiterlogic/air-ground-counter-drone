#!/usr/bin/env python3
"""临时物与退役目录：plan 目录只放 README 与在办任务文件；docs/archive、docs/reviews、根 tests/ 不得复活。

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
    tasks = []
    if not PLAN.is_dir():
        problems.append('plan 目录缺失')
    else:
        for entry in sorted(PLAN.iterdir()):
            if entry.name == 'README.md' and entry.is_file():
                continue
            # 在办任务：目录顶层的 .md 文件（结档即删，见 plan/README.md#lifecycle）
            if entry.is_file() and entry.suffix == '.md':
                tasks.append(entry.name)
                continue
            # 子目录（assets/ 等）与其它文件类型不得留在临时工作区
            problems.append('plan 目录不得有 %s（只允许 README.md 与在办 *.md）'
                            % entry.name + ('/' if entry.is_dir() else ''))
    for path in RETIRED:
        if path.exists():
            problems.append('%s/ 不得存在（已退役目录）' % path.relative_to(ROOT))
    if problems:
        print('FAIL：临时物 / 退役目录')
        for p in problems:
            print('  ' + p)
        return 1
    if tasks:
        print('PASS：docs/plan 有 %d 个在办任务（%s）；退役目录未复活'
              % (len(tasks), ', '.join(tasks)))
    else:
        print('PASS：docs/plan 只有 README；退役目录未复活')
    return 0


if __name__ == '__main__':
    sys.exit(main())
