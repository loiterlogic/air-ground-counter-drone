#!/usr/bin/env python3
"""Check the same executable paths used by both PX4 launch entries. No ROS setup required."""

import argparse
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'agc_sim'))
from agc_sim.px4_runtime import toolchain_paths, toolchain_root  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=ROOT, help='仓库根')
    parser.add_argument('--agc-root', type=Path, help='工具链根，覆盖 AGC_ROOT 和 --root')
    args = parser.parse_args()
    try:
        root = toolchain_root(args.agc_root or os.environ.get('AGC_ROOT') or args.root)
        _, _, px4, agent = toolchain_paths(root)
    except RuntimeError as exc:
        print(f'FAIL {exc}', file=sys.stderr)
        return 1
    print(f'PASS PX4 {px4}')
    print(f'PASS Micro XRCE-DDS Agent {agent}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
