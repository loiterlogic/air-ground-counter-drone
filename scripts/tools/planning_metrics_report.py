#!/usr/bin/env python3
"""按 ADR-0060 汇总固定路点的规划评测 JSON。"""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'lib'))
from planning_metrics import evaluate_benchmark  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    try:
        spec = json.loads(args.input.read_text(encoding='utf-8'))
        report = json.dumps(evaluate_benchmark(spec), ensure_ascii=False, indent=2, allow_nan=False)
        if args.out:
            args.out.write_text(report + '\n', encoding='utf-8')
        else:
            print(report)
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
