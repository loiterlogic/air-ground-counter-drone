#!/usr/bin/env python3
"""Replay one AGC module from a run. Exit 0=executed, 1=diff/failure, 2=missing input/error."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))
from blackbox_decode import DecodeUnavailable, mcap_paths  # noqa: E402


class MissingInput(ValueError):
    pass


def resolve_bag(run: Path, explicit: Path | None) -> Path:
    if explicit is not None:
        return explicit.resolve()
    manifest = run / 'blackbox_manifest.json'
    if manifest.is_file():
        recorded = (json.loads(manifest.read_text())['bag'].get('bag_dir'))
        if recorded:
            candidates = [run / 'bags' / Path(recorded).name, run / Path(recorded).name]
            candidates.append(run / recorded)
            for path in candidates:
                if path.is_dir() or path.is_file():
                    mcap_paths(path)
                    return path
    candidates = sorted({p.parent for p in (run / 'bags').glob('*/*.mcap')})
    if len(candidates) == 1:
        return candidates[0]
    raise MissingInput('未找到唯一 MCAP；使用 --bag 指向已有 MCAP 或 bag 目录')


def parameters(run: Path, module: str, optional=False) -> tuple[Path, dict]:
    path = run / 'config' / 'params_applied.yaml'
    if not path.is_file():
        if optional:
            return path, {}
        raise MissingInput(f'缺参数来源 {path}')
    values = yaml.safe_load(path.read_text())
    section = values.get(module, values.get('/' + module)) if isinstance(values, dict) else None
    if isinstance(section, dict) and isinstance(section.get('ros__parameters'), dict):
        return path, dict(section['ros__parameters'])
    if optional:
        return path, {}
    raise MissingInput(f'{path} 缺节点参数 {module}.ros__parameters')


def executable(package: str, name: str, explicit: Path | None) -> str:
    options = [str(explicit.resolve())] if explicit else [
        str(ROOT / 'install' / package / 'lib' / package / name),
        str(ROOT / 'install' / 'lib' / package / name), str(ROOT / 'build' / package / name), name]
    for option in options:
        if path := shutil.which(option):
            return path
    raise MissingInput(f'找不到 {name}；请先构建 {package} 或使用 --replay-bin')


def trace_file(run: Path, name: str, explicit: Path | None, hint: str) -> Path:
    locations = [explicit] if explicit is not None else [
        run / 'metrics' / name, run / name, run / 'run-artifacts' / 'metrics' / name]
    for file in locations:
        if file.is_file() and file.stat().st_size:
            return file.resolve()
    raise MissingInput(hint)


def level_one(args) -> tuple[int, dict]:
    trace = trace_file(args.run, 'safety_trace.jsonl', args.trace,
                       '缺 safety_trace.jsonl；启用 ground_safety_filter.trace_path')
    executable_path = executable('agc_ground', 'safety_replay', args.replay_bin)
    result = subprocess.run([executable_path, str(trace), '--verbose'], capture_output=True,
                            text=True, timeout=60, check=False)
    rc = result.returncode
    payload = {'trace': str(trace), 'binary': executable_path,
               'diff': result.stdout, 'diagnostic': result.stderr}
    digest = re.search(r'\bdigest=([0-9a-f]{16})\b', result.stdout)
    payload['digest'] = digest[1] if digest else None
    if args.expect_digest is not None:
        payload.update(expected_digest=args.expect_digest,
                       digest_matches=payload['digest'] == args.expect_digest)
        if rc == 0 and not payload['digest_matches']:
            rc = 1
    return rc, payload


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='原始 run 目录（不会被回放修改）')
    parser.add_argument('--module', required=True, choices=('safety', 'planner'))
    parser.add_argument('--trace', type=Path, help='显式 L1 输入 trace')
    parser.add_argument('--expect-digest', help='L1 safety：对照已保存的 16 位十六进制 digest')
    parser.add_argument('--replay-bin', type=Path, help='显式 L1/L2 回放二进制')
    parser.add_argument('--bag', type=Path, help='显式输入 MCAP / bag 目录')
    parser.add_argument('--sim-time', type=float, help='L2：指定 /clock 仿真秒值')
    parser.add_argument('--out', type=Path, help='JSON 输出新文件')
    args = parser.parse_args(argv)
    if args.sim_time is not None and (args.module != 'planner' or not math.isfinite(args.sim_time)
                                      or not 0 <= args.sim_time < 1_000_000_000):
        parser.error('--sim-time 仅用于 planner，要求有限非负的仿真秒')
    if args.expect_digest and (args.module != 'safety' or
                               not re.fullmatch(r'[0-9a-f]{16}', args.expect_digest)):
        parser.error('--expect-digest 仅用于 safety，要求 16 位小写十六进制')
    if args.module == 'planner' and args.sim_time is None:
        parser.error('planner 要求 --sim-time')
    if args.trace and args.module != 'safety':
        parser.error('--trace 仅用于 safety')
    args.run = args.run.resolve()
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    levels = {'safety': 'L1', 'planner': 'L2'}
    report = {'module': args.module, 'level': levels[args.module], 'run': str(args.run)}
    try:
        if not args.run.is_dir():
            raise MissingInput(f'run 目录不存在：{args.run}')
        if args.out and args.out.exists():
            raise MissingInput(f'不覆盖现有输出：{args.out}')
        if report['level'] == 'L1':
            rc, payload = level_one(args)
        else:
            from blackbox_replay_planner import replay_planner
            with tempfile.TemporaryDirectory(prefix='agc-planner-replay-') as temp:
                rc, payload = replay_planner(args, Path(temp))
        report.update(payload)
        report.setdefault('status', {0: 'executed', 1: 'failed', 2: 'invalid_input'}.get(rc, 'error'))
    except (MissingInput, DecodeUnavailable) as exc:
        rc, report['status'], report['diagnostic'] = 2, 'missing_input', str(exc)
    except (OSError, yaml.YAMLError, ValueError, LookupError, subprocess.SubprocessError) as exc:
        rc, report['status'], report['diagnostic'] = 2, 'error', str(exc)
    text = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + '\n'
    if args.out and not args.out.exists():
        try:
            with args.out.open('x', encoding='utf-8') as f:
                f.write(text)
        except OSError as exc:
            print(str(exc), file=sys.stderr)
            rc = 2
    print(text, end='')
    return rc if rc in (0, 1, 2) else 2


if __name__ == '__main__':
    # Support helper modules importing shared error/IO definitions without a second module instance.
    sys.modules['replay_from_blackbox'] = sys.modules[__name__]
    raise SystemExit(main())
