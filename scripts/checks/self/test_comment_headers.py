#!/usr/bin/env python3
"""注释纪律：源文件头注释块 ≤3 行（ADR-0002 / 文档与决策载体 #comments）。

只检查 `src/` 下自研源码（跳过内联第三方 `px4_msgs`）。文件头指文件开头、
第一行代码之前的注释块（C++ `//` / `/* */`，Python 模块 docstring 或 `#` 块）。
不启动外部进程、不读 ROS，纯静态。
"""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / 'src'
EXCLUDED = {'px4_msgs'}
SUFFIXES = {'.cpp', '.hpp', '.h', '.py'}


def _header(path: Path) -> tuple[int, int]:
    lines = path.read_text(encoding='utf-8', errors='replace').splitlines()
    i = 0
    while i < len(lines) and not lines[i].strip():
        i += 1
    if i >= len(lines):
        return 0, 0
    if path.suffix == '.py':
        if lines[i].lstrip().startswith(('"""', "'''")):
            quote = lines[i].lstrip()[:3]
            j = i + 1
            while j < len(lines):
                if quote in lines[j]:
                    return i, j + 1
                j += 1
            return i, len(lines)
        j = i
        while j < len(lines) and lines[j].lstrip().startswith('#'):
            j += 1
        return i, j
    j = i
    while j < len(lines):
        s = lines[j].strip()
        if s.startswith(('//', '/*', '*')) or not s:
            j += 1
        else:
            break
    return i, j


def test_source_header_comments_at_most_three_lines():
    problems = []
    for path in sorted(SRC.rglob('*')):
        if not path.is_file() or path.suffix.lower() not in SUFFIXES:
            continue
        if any(part in EXCLUDED for part in path.parts):
            continue
        start, end = _header(path)
        if start == end:
            continue
        lines = path.read_text(encoding='utf-8', errors='replace').splitlines()
        n = sum(1 for line in lines[start:end] if line.strip())
        if n > 3:
            problems.append('%s:%d 文件头注释 %d 行' % (
                path.relative_to(ROOT), start + 1, n))
    assert not problems, (
        '文件头注释必须 ≤3 行（ADR-0002；把推导/历史移入 ADR）：\n  '
        + '\n  '.join(problems[:40]))


if __name__ == '__main__':
    test_source_header_comments_at_most_three_lines()
    print('PASS：src 文件头注释均 ≤3 行')
