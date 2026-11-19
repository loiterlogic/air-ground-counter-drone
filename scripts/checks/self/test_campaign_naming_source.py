#!/usr/bin/env python3
"""campaign 命名源头闸门 —— 配置值非法即测试失败，不等它变成目录。

**为什么存在**：`check_experiments_layout` 只查**已落盘**的目录。但目录名由
`run_logger` 从 `campaign:` 配置值直接建出，于是真正的源头在配置里。
2026-11 的实况是：门禁 11-17 上线，而 `base.yaml` 的 `campaign: w6-task-eval`
一直没改 —— 之后每次跑仿真都**新造一个**非法目录，没人拦，直到冒烟变红。
那时已生成 9 个 run，属于"既不该存在、又不能随手删"的证据目录。

本文件把闸门提到**建目录之前**：配置值非法 → 测试红 → 不必等 run 跑完。

判据：
  a 每个 `src/*/config/*.yaml` 的 `campaign:` 值符合实验产物规范 #5 的命名；
  b 配置里出现的 campaign 名必须**存在于** `experiments/` 或已登记为冻结历史。

不启动外部进程、不读 ROS，纯静态。
"""
from __future__ import annotations

import glob
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.realpath(__file__)))))
EXP = os.path.join(ROOT, 'experiments')
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'checks'))
import check_experiments_layout as layout  # noqa: E402  （命名规则的唯一实现）

CAMPAIGN_RE = re.compile(r'^\s*campaign:\s*["\']?([^"\'\s#]+)', re.M)


def _existing():
    return {d for d in os.listdir(EXP) if os.path.isdir(os.path.join(EXP, d))}


# 与 `check_experiments_layout.SPECIAL` 同源：脚手架类目录可以尚未创建。
def _allowed_absent(name):
    return name in layout.SPECIAL


def _config_values():
    out = []
    for path in sorted(glob.glob(os.path.join(ROOT, 'src', '*', 'config', '*.yaml'))):
        try:
            text = open(path, encoding='utf-8').read()
        except OSError:
            continue
        for m in CAMPAIGN_RE.finditer(text):
            out.append((os.path.relpath(path, ROOT), m.group(1),
                        layout.FROZEN_MARKER in text))
    return out


def test_all_config_campaign_names_are_legal():
    """判据 a：配置里的 campaign 值必须符合命名规范。

    这是「非法目录」的唯一上游 —— 值合法，目录才可能合法。
    """
    problems = []
    for rel, name, frozen in _config_values():
        # 冻结历史预声明：内容受 sha256 约束（改它等于伪造实验记录），
        # 且其 campaign 值只是当时的产物路径记录，今天不会再建目录。
        if layout.is_frozen_exempt(name, frozen, _existing()):
            continue
        for msg in layout.name_problems(name):
            problems.append('%s: campaign=%s → %s' % (rel, name, msg))
    assert not problems, (
        '配置里的 campaign 名非法（实验产物规范 #5；目录名由它决定）：\n  '
        + '\n  '.join(problems)
        + '\n改法：改配置的 campaign 值按被测能力命名，不要指望事后删目录。')


def test_config_campaign_names_exist_or_are_frozen():
    """判据 b：配置里的 campaign 名要么有目录，要么是冻结的历史预声明。

    新写的 `campaign: xxx` 却没有 `experiments/xxx/`，说明要么拼错、要么
    忘了建 campaign —— 两种都该在跑仿真之前发现。
    """
    existing = _existing()
    problems = []
    for rel, name, frozen in _config_values():
        if name in existing or layout.is_frozen_exempt(name, frozen, existing):
            continue
        if _allowed_absent(name):
            continue
        problems.append('%s: campaign=%s 无对应 experiments/%s/ 目录' % (rel, name, name))
    assert not problems, (
        '配置声明了不存在的 campaign（拼错或忘记建目录）：\n  ' + '\n  '.join(problems))


def test_layout_check_itself_passes_static():
    """判据 c：源头合法之后，目录布局本身的静态判据也必须绿。

    这一条把「配置侧」与「目录侧」串起来：只改一侧不算修好。
    """
    saved = sys.argv
    try:
        sys.argv = [sys.argv[0], '--static']
        rc = layout.main()
    finally:
        sys.argv = saved
    assert rc == 0, 'check_experiments_layout --static 未通过（见上面的 FAIL 明细）'
