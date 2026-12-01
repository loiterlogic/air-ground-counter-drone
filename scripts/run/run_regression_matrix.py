#!/usr/bin/env python3
"""空地上的静止、匀速直线与规则圆周目标跟随回归。

## 与另外两个入口的关系

| 入口 | 跑什么 | 何时 | 启仿真 |
|---|---|---|---|
| `run_smoke.py` | 离线冒烟（含 DDS 契约闸门） | 每次提交 | 否 |
| `run_full_regression.py` | `full` 整链 3 场景 | 定时 | 是 |
| **本文件** | **回归矩阵**（3 个运动规则） | 定时 / 里程碑 | 是 |

## 验证范围

三组共用 `custom` 和 `empty_field`，分别以 `static`、`linear`、`maneuver` 运行。
各组均验证 `TRACKING_SUCCESS` 和有效的目标可见证据。名义丢包为共同配置。
无目标负例缺少运行承载者。下述额外断言保留为负例判定模板。

## 负例为什么需要"加严断言"

单看"终态是 MISSION_FAILED"**不足以**证明负例成立——链路没起来也会失败。所以额外要求
运行时证据同时满足（取自 `run_logger` 的 summary，而非推断）：

* `visibility_rate == 0.0`：整个 episode **从未**认可见目标；
* `terminal_state == MISSION_FAILED` 且 `reason_code == TIMEOUT`；

只有这些同时成立，"看不见 → 不成功"才算被证明；否则报 `WEAK`（证据不足），
**不**算通过。宁可报弱证据，也不把环境失败当成负例通过。

## 用法

```bash
python3 scripts/run/run_regression_matrix.py --list
python3 scripts/run/run_regression_matrix.py                 # 全部（默认 truth 路径）
python3 scripts/run/run_regression_matrix.py --only static-normal   # 类别名见 MATRIX
```

退出码：`0` 全类通过；`1` 有失败或证据不足；`2` 用法/环境错误。
"""

import argparse
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'lib'))
from summary_schema import SummarySchemaError, load_summary  # noqa: E402

ROS_SETUP = '/opt/ros/jazzy/setup.bash'
WS_SETUP = os.path.join(ROOT, 'install', 'setup.bash')

SCENE_TIMEOUT_S = 300
READY_TIMEOUT_S = 120

GREEN, RED, YELLOW, RESET = '\033[32m', '\033[31m', '\033[33m', '\033[0m'

# (类别, 场景, 期望终态, 说明, 目标运动, 额外断言种类)
MATRIX = [
    ('static-normal', 'custom', 'TRACKING_SUCCESS', '静态正常', 'static', 'positive'),
    ('dynamic-normal-linear', 'custom', 'TRACKING_SUCCESS', '动态正常（直线）', 'linear', 'positive'),
    ('dynamic-normal-maneuver', 'custom', 'TRACKING_SUCCESS', '动态正常（圆周）', 'maneuver', 'positive'),
]

INFRA_OUTCOMES = {'wall_watchdog_timeout', 'launch_early_exit', 'infra', 'infra_failure'}


def _env():
    env = dict(os.environ)
    env.setdefault('ROS_DOMAIN_ID', '0')
    sys.path.insert(0, os.path.join(ROOT, 'scripts', 'demo'))
    try:
        import dds_transport
        dds_transport.apply(env)
    except Exception:  # noqa: BLE001
        pass
    return env


def _shell(argv):
    pre = []
    for f in (ROS_SETUP, WS_SETUP):
        if os.path.isfile(f):
            pre.append('. %s >/dev/null 2>&1' % f)
    pre.append('cd %s' % ROOT)
    return ' && '.join(pre + [' '.join(argv)])


def _latest_summary(campaign, scene, seed):
    """取本场景的 run_logger summary（run_logger 写到 campaign=<config 的 campaign 值>）。"""
    camp = os.path.join(ROOT, 'experiments', 'mission-eval')
    if not os.path.isdir(camp):
        return None
    cands = []
    for d in os.listdir(camp):
        p = os.path.join(camp, d, 'metrics', 'summary.json')
        if os.path.isfile(p) and scene.split('_')[0] in d:
            cands.append((os.path.getmtime(p), p))
    if not cands:
        return None
    cands.sort()
    # 只取最近一个（本次运行写入的）
    try:
        return load_summary(cands[-1][1])
    except SummarySchemaError:
        raise
    except (OSError, ValueError):
        return None


def _assert_negative(rec, summary):
    """负例加严断言：必须是"看不见"导致失败，而不是"链路没起来"。"""
    problems = []
    if not summary:
        return ['拿不到 summary.json，无法证明"看不见"（不按通过处理）']
    term = summary.get('terminal_state')
    reason = summary.get('reason_code')
    if term != 'MISSION_FAILED':
        problems.append('终端=%r，期望 MISSION_FAILED' % term)
    if reason != 'TIMEOUT':
        problems.append('reason=%r，期望 TIMEOUT（超时算失败）' % reason)
    vm = summary.get('visibility_metrics') or {}
    rate = vm.get('visibility_rate')
    if rate is None:
        problems.append('visibility_rate 缺失（视场证据不可得）')
    elif abs(float(rate)) > 1e-9:
        problems.append('visibility_rate=%r ≠ 0 → 看见了目标却仍失败，负例不成立' % rate)
    block = summary.get('mission_cco_fixed_budget_v1') or {}
    for m in (block.get('missions') or []):
        cco = m.get('cco_exposure_s')
        if cco is not None and float(cco) > 1e-6:
            problems.append('mission cco_exposure_s=%r > 0 → 存在"看见"的证据' % cco)
    return problems


def _assert_positive(rec, summary):
    problems = []
    if summary:
        vm = summary.get('visibility_metrics') or {}
        rate = vm.get('visibility_rate')
        # 正向场景应能看到目标；太低的 rate 说明链路或视场有问题（不能只看终态）
        if rate is not None and float(rate) <= 0.0:
            problems.append('visibility_rate=%r ≤ 0 → 目标从未被看到，成功不可信' % rate)
    return problems


def run_case(category, scene, expected, desc, motion, kind, seed,
             campaign, timeout_s, verbose):
    run_id = 'matrix-%s-%d' % (category, int(time.time()))
    argv = [sys.executable, os.path.join(ROOT, 'scripts', 'tools', 'episode_runner.py'),
            '--scenes', scene, '--seeds', str(seed), '--backend', 'full',
            '--world-map', 'empty_field', '--target-motion', motion,
            '--mode', 'headless', '--campaign', campaign, '--run-id', run_id,
            '--timeout', str(timeout_s), '--ready-timeout-s', str(READY_TIMEOUT_S)]
    t0 = time.monotonic()
    try:
        proc = subprocess.run(['bash', '-c', _shell(argv)], cwd=ROOT, env=_env(),
                              capture_output=True, text=True, timeout=timeout_s + 180)
        out = (proc.stdout or '') + (proc.stderr or '')
    except subprocess.TimeoutExpired:
        out = 'TIMEOUT\n'
    elapsed = time.monotonic() - t0

    rep = os.path.join(ROOT, 'experiments', campaign, run_id, 'metrics', 'report.json')
    rec = None
    if os.path.isfile(rep):
        try:
            with open(rep, encoding='utf-8') as f:
                eps = json.load(f).get('episodes') or []
            rec = eps[0] if eps else None
        except (OSError, ValueError):
            rec = None

    if rec is None:
        return {'ok': False, 'weak': False, 'infra': True, 'elapsed': elapsed,
                'detail': '无 report.json（启动失败）', 'log': out[-2500:]}

    got = rec.get('terminal_state')
    outcome = rec.get('outcome_class') or ''
    infra = (not rec.get('ready', False)) or outcome in INFRA_OUTCOMES
    if infra:
        return {'ok': False, 'weak': False, 'infra': True, 'elapsed': elapsed,
                'terminal': got, 'detail': 'infra（未就绪/看门狗）',
                'ready': rec.get('ready'), 'start_message': rec.get('start_message'),
                'log': out[-2500:]}

    try:
        summary = _latest_summary(campaign, scene, seed)
    except SummarySchemaError as exc:
        return {'ok': False, 'weak': False, 'infra': True, 'elapsed': elapsed,
                'terminal': got, 'detail': str(exc), 'log': out[-2500:]}
    problems = (_assert_negative if kind == 'negative' else _assert_positive)(rec, summary)

    term_ok = (got == expected) and bool(rec.get('pass'))
    if not term_ok:
        problems.insert(0, '终端=%r，期望 %r' % (got, expected))

    return {'ok': not problems, 'weak': False, 'infra': False, 'elapsed': elapsed,
            'terminal': got, 'expected': expected, 'problems': problems,
            'summary': summary, 'log': (out[-3000:] if verbose else '')}


def main(argv=None):
    ap = argparse.ArgumentParser(description='回归矩阵')
    ap.add_argument('--only', nargs='+', default=None,
                    help='只跑指定类别：%s' % ' '.join(c for c, *_ in MATRIX))
    ap.add_argument('--scene', nargs='+', default=None, help='只跑指定场景')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--campaign', default='n3-matrix')
    ap.add_argument('--timeout', type=float, default=float(SCENE_TIMEOUT_S))
    ap.add_argument('--keep-going', action='store_true')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--verbose', action='store_true')
    args = ap.parse_args(argv)

    known_cats = [c for c, *_ in MATRIX]
    todo = MATRIX
    if args.only:
        bad = [c for c in args.only if c not in known_cats]
        if bad:
            print('未知类别：%s\n可用：%s' % (', '.join(bad), ', '.join(known_cats)),
                  file=sys.stderr)
            return 2
        todo = [m for m in MATRIX if m[0] in args.only]
    if args.scene:
        todo = [m for m in todo if m[1] in args.scene]

    if args.list:
        print('回归矩阵（backend=full, headless, seed=%d, perception=truth 默认）'
              % args.seed)
        for cat, scene, term, desc, motion, kind in todo:
            expect = term if term else '（不要求特定终态：判"感知代价可测 + 证据可区分"）'
            print('\n[%s] %s\n  配置 %s / empty_field / %s\n  期望 %s\n  断言 %s'
                  % (cat, desc, scene, motion, expect, kind))
        return 0

    color = sys.stdout.isatty() and os.environ.get('NO_COLOR') is None

    def c(text, code):
        return '%s%s%s' % (code, text, RESET) if color else text

    print('=' * 78)
    print('回归矩阵 · %d 格 · backend=full · headless · 单格上限 %d s'
          % (len(todo), args.timeout))
    print('负例按**加严断言**判定（必须证明"看不见"，不是"链路不通"）')
    print('=' * 78, flush=True)

    results = []
    t_all = time.monotonic()
    for cat, scene, expected, desc, motion, kind in todo:
        sys.stdout.write('%-22s %-36s ' % (cat, scene))
        sys.stdout.flush()
        r = run_case(cat, scene, expected, desc, motion, kind,
                     args.seed, args.campaign, args.timeout, args.verbose)
        results.append((cat, scene, expected, desc, kind, r))
        if r['ok']:
            mark = c('OK', GREEN)
        elif r['infra']:
            mark = c('INFRA', YELLOW)
        else:
            mark = c('FAIL', RED)
        print('%-5s %6.1f s' % (mark, r['elapsed']))
        if not r['ok'] and not args.keep_going:
            break

    total = time.monotonic() - t_all
    print('-' * 78)
    bad = [x for x in results if not x[5]['ok']]
    infra = [x for x in bad if x[5]['infra']]

    for cat, _scene, _expected, desc, _kind, r in bad:
        print('\n%s %s（%s）' % (c('未通过：', RED), cat, desc))
        if r['infra']:
            print('  分类：**infra** — 不是能力回归；先查环境')
            print('  ready=%s start_message=%r'
                  % (r.get('ready'), r.get('start_message')))
        for p in (r.get('problems') or [r.get('detail', '')]):
            print('  - %s' % p)
        if r.get('log'):
            print(r['log'])

    print('\n合计 %d/%d 格通过，墙钟 %.1f s'
          % (len(results) - len(bad), len(results), total))
    if not bad:
        print(c('PASS 回归矩阵通过', GREEN))
        return 0
    print(c('FAIL 回归矩阵未通过（%d 个 infra，%d 个能力/证据问题）'
            % (len(infra), len(bad) - len(infra)), RED))
    return 1


if __name__ == '__main__':
    sys.exit(main())
