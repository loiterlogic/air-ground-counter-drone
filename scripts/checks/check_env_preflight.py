#!/usr/bin/env python3
"""AGC P0-1 启动前硬件渲染与宿主机环境强制自检（对标 AAS `check_requirements.sh`）。

校验项：
  1. 原生 Linux GPU 驱动（NVIDIA / `/dev/dri`）；
  2. OpenGL / EGL / D3D12 硬件加速（检出 `llvmpipe` / `swrast` 在非显式允许时直接退出失败）；
  3. `/dev/shm` 可用空间与 FastDDS 共享内存残留段；
  4. `/sys/class/net/lo/flags` 状态与 DDS 传输策略；
  5. `src/agc_sim/worlds/agc_world.sdf` 物理步长与冗余地面碰撞审计。

用法：
  python3 scripts/checks/check_env_preflight.py
  python3 scripts/checks/check_env_preflight.py --headless
  python3 scripts/checks/check_env_preflight.py --gui-render-backend software
  python3 scripts/checks/check_env_preflight.py --json
"""

import argparse
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))

import perf_profile as pp  # noqa: E402


def render_text(report, stream=None):
    stream = stream or sys.stdout
    for item in report['checks']:
        print('[%s] %-16s %s' % (item['status'], item['name'], item['detail']), file=stream)
        if item['status'] in (pp.FAIL, pp.WARN):
            for hint in item.get('hints') or []:
                print('       -> %s' % hint, file=stream)
    verdict = 'PASS' if report['ok'] else 'FAIL'
    counts = ' '.join('%s=%d' % (k, v) for k, v in sorted(report['counts'].items()))
    print('[preflight] %s (%s)' % (verdict, counts), file=stream)


def main(argv=None):
    ap = argparse.ArgumentParser(description='AGC P0-1 硬件渲染与运行环境启动前自检')
    ap.add_argument('--headless', action='store_true', help='按无 GUI 模式校验（仍校验 EGL/GPU）')
    ap.add_argument(
        '--gui-render-backend',
        default='auto',
        choices=('auto', 'software'),
        help='GUI 渲染后端（software 表示显式允许软件渲染）',
    )
    ap.add_argument(
        '--allow-software-render',
        action='store_true',
        help='显式允许 llvmpipe/swrast 软件渲染（非显式允许时检出即报错退出）',
    )
    ap.add_argument('--json', action='store_true', dest='as_json', help='输出结构化 JSON')
    args = ap.parse_args(argv)

    allow_sw = args.allow_software_render or pp.allow_software_from_env(
        os.environ, args.gui_render_backend)
    report = pp.run_preflight_checks(
        ROOT,
        want_gui=not args.headless,
        allow_software=allow_sw,
        gui_render_backend=args.gui_render_backend,
    )
    if args.as_json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        render_text(report)
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
