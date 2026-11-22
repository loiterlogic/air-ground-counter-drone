#!/usr/bin/env python3
"""`scripts/checks/` 验收核查的薄 runner。

约定：核查脚本退出码 0 = PASS、非 0 = FAIL（部分需拉起仿真 / SITL，故默认不接 CI）。

用法：
  python3 scripts/run/run_all.py                       # 列出全部
  python3 scripts/run/run_all.py --run check_dds_contract.py
  python3 scripts/run/run_all.py --all --timeout 600
"""

import argparse
import subprocess
import sys
from pathlib import Path

CHECKS = Path(__file__).resolve().parent.parent / "checks"

# 不是核查、不得进 runner 的文件：
# * `docs/` —— 子目录，由下面的显式补入处理（文档护栏本身是核查）；
# * `self/` —— pytest 风格离线单测，跑法是 `pytest`，不是退出码语义。
# 另两个不进自动集合（不是缺陷，是**工具类别**）：
# * `check_safety_calibration.py` —— 标定而非回归：脚本自述「另开终端起整链」，产出的是待人工确认的标定值；
#   无仿真时会以「30 s 内没收到 /clock」退出，接进 --all 只会把"没起链"记成回归失败。
# * `check_action_direction_escape.py` —— GUI 期活体探针，且依赖已退役的 `/collision_monitor/get_state`
#   （ADR-0045 自研安全层取代 Nav2），在当前架构下不可自动通过。
# * `check_safety_tiers_escape.py` —— 三档整链取证：要求 `/agc/task/start` 可用且车真在动，
#   无链时只会得到"档位序列为空"的 FAIL。
# 三者仍可显式跑：`python3 scripts/run/run_all.py --run check_safety_calibration.py`。
NOT_CHECKS = frozenset({
  "__init__.py",
  "check_safety_calibration.py",
  "check_action_direction_escape.py",
  "check_safety_tiers_escape.py",
})


def discover() -> list[str]:
    """`checks/*.py` + `checks/docs/*.py`（相对 `checks/` 的路径，跑的时候拼回）。"""
    names = [p.relative_to(CHECKS).as_posix() for p in CHECKS.glob("*.py")
             if p.name not in NOT_CHECKS]
    names += [p.relative_to(CHECKS).as_posix() for p in (CHECKS / "docs").glob("*.py")]
    return sorted(names)


def main() -> int:
    ap = argparse.ArgumentParser(description="scripts/checks 验收核查薄 runner")
    ap.add_argument("--run", nargs="+", metavar="NAME", help="运行指定核查")
    ap.add_argument("--all", action="store_true", help="运行全部核查")
    ap.add_argument("--timeout", type=int, default=600, help="单个核查超时秒数（默认 600）")
    args = ap.parse_args()

    tests = discover()
    if args.all:
        targets = tests
    elif args.run:
        unknown = [n for n in args.run if n not in tests]
        if unknown:
            print("未找到:", ", ".join(unknown))
            return 2
        targets = args.run
    else:
        for n in tests:
            print(n)
        print(f"\n共 {len(tests)} 个。用 --run NAME... 或 --all 运行。")
        return 0

    rc = 0
    for n in targets:
        print(f"\n=== {n} ===")
        try:
            p = subprocess.run([sys.executable, str(CHECKS / n)], timeout=args.timeout)
        except subprocess.TimeoutExpired:
            rc = 1
            print(f"[TIMEOUT] {n}（>{args.timeout}s）")
            continue
        if p.returncode != 0:
            rc = 1
            print(f"[FAIL] {n} (exit {p.returncode})")
    return rc


if __name__ == "__main__":
    sys.exit(main())
