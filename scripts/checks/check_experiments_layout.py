#!/usr/bin/env python3
"""实验目录布局核查：命名、README、空目录与索引一致（实验产物规范）。

只读；不修改 experiments/。退出码：0 通过，1 有违规。
"""
from __future__ import annotations

import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXP = os.path.join(ROOT, 'experiments')
NAME_RE = re.compile(r'^[a-z][a-z0-9]*(-[a-z0-9]+)*$')
BANNED = {'campaign', 'test', 'tmp', 'new', 'final', 'misc'}
STAGE_PREFIX = re.compile(r'^(n\d+|w\d+|p\d+|s\d+|m\d+|f\d+|g\d+|h\d+|round-)')
SPECIAL = {'demo', '_archive'}
REQUIRED = ('## 问题', '## 结论', '## 保留理由')
ADR_LINK = re.compile(r'docs/adr/\d{4}-[a-z0-9-]+\.md')


def campaigns():
    out = []
    for name in sorted(os.listdir(EXP)):
        path = os.path.join(EXP, name)
        if os.path.isdir(path) and name not in SPECIAL:
            out.append((name, path))
    return out


def name_problems(name):
    bad = []
    if not NAME_RE.match(name):
        bad.append('命名不匹配 regex')
    if not (2 <= len(name) <= 32):
        bad.append('长度不在 2–32')
    if name in BANNED:
        bad.append('使用泛词')
    if STAGE_PREFIX.match(name):
        bad.append('使用阶段/轮次前缀')
    return bad


def readme_problems(path):
    readme = os.path.join(path, 'README.md')
    if not os.path.isfile(readme):
        return ['缺 README.md']
    text = open(readme, encoding='utf-8').read()
    bad = ['缺 %s' % h for h in REQUIRED if h not in text]
    if not ADR_LINK.search(text):
        bad.append('README 未链接任何 ADR')
    m = re.search(r'## 结论\s*(.*?)(?=\n## |\Z)', text, re.S)
    if m and not re.search(r'\d', m.group(1)):
        bad.append('## 结论 无数字（保留标准：带数字的结论）')
    return bad


def has_any_file(path):
    for _, _, files in os.walk(path):
        if files:
            return True
    return False


def empty_problems(path):
    bad = []
    if not has_any_file(path):
        bad.append('campaign 目录（除 README）无任何文件')
    else:
        runs = [d for d in os.listdir(path)
                if os.path.isdir(os.path.join(path, d)) and d != 'preregistration']
        if not runs:
            bad.append('没有任何 run 子目录')
        for run in runs:
            run_path = os.path.join(path, run)
            if not has_any_file(run_path):
                bad.append('%s/ 无任何文件' % run)
    return bad


def indexed_campaigns():
    readme = os.path.join(EXP, 'README.md')
    names = set()
    if not os.path.isfile(readme):
        return None
    for line in open(readme, encoding='utf-8'):
        m = re.match(r'\|\s*\[`?([a-z0-9_-]+)`?\]', line)
        if m:
            names.add(m.group(1))
    return names


def main():
    problems = []
    dirs = campaigns()
    by_name = dict(dirs)
    static = '--static' in sys.argv
    for name, path in dirs:
        msgs = name_problems(name) + readme_problems(path)
        if not static:
            msgs += empty_problems(path)
        for msg in msgs:
            problems.append('%s: %s' % (name, msg))

    table = indexed_campaigns()
    if table is None:
        problems.append('experiments/README.md 缺失')
    else:
        table.discard('_archive')
        expected = set(by_name) | {'demo'}
        for name in sorted(expected - table):
            problems.append('%s: 索引缺行' % name)
        for name in sorted(table - expected):
            problems.append('%s: 索引有行但目录不存在' % name)

    if problems:
        print('FAIL：实验目录布局')
        for p in problems:
            print('  ' + p)
        return 1
    mode = '静态（跳过本地 run 目录）' if static else '完整'
    print('PASS：%d 个 campaign 命名/README/结论/索引一致（%s）' % (len(dirs), mode))
    return 0


if __name__ == '__main__':
    sys.exit(main())
