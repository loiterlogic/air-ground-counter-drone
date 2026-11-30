#!/usr/bin/env python3
"""Verify the installed scene package exposes the public composition API."""

from __future__ import annotations

import ast
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MODULES = ROOT / 'src' / 'agc_task' / 'agc_task'
for package in ('agc_sim', 'agc_task'):
    sys.path.insert(0, str(ROOT / 'src' / package))

from agc_task import composition as facade  # noqa: E402


def _module_public_symbols(path: Path):
    """一个 `scene_*.py` 里定义的公开顶层函数与常量名。"""
    tree = ast.parse(path.read_text(encoding='utf-8'))
    names = set()
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and not node.name.startswith('_'):
            names.add(node.name)
        elif isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and not target.id.startswith('_'):
                    names.add(target.id)
    return names


def test_facade_re_exports_every_public_symbol():
    """判据 a：子模块的公开符号必须都能从门面取到。"""
    missing = {}
    for path in sorted(MODULES.glob('scene_*.py')):
        absent = sorted(n for n in _module_public_symbols(path) if not hasattr(facade, n))
        if absent:
            missing[path.name] = absent
    assert not missing, (
        '门面漏导出（调用方会到运行期才炸）：\n%s\n'
        '把缺的名字加进 composition.py 的 import 与 __all__。'
        % '\n'.join('  %s: %s' % (k, ', '.join(v)) for k, v in missing.items()))


def test_all_matches_actual_symbols():
    """判据 b：`__all__` 与实况一致（不得写进不存在的名字，也不得漏登记）。"""
    declared = set(facade.__all__)
    assert len(facade.__all__) == len(declared), '__all__ 有重复项'
    phantom = sorted(n for n in declared if not hasattr(facade, n))
    assert not phantom, '__all__ 里登记了不存在的名字：%s' % phantom

    actual = {n for n in dir(facade)
              if not n.startswith('_') and n not in ('os', 'sys')}
    undeclared = sorted(actual - declared)
    assert not undeclared, (
        '门面有公开符号未登记进 __all__：%s\n'
        '（要么加进 __all__，要么说明它不该公开）' % undeclared)
