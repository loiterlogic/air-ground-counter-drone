#!/usr/bin/env python3
"""AGC 编译期告警与 Sanitizer 单测门禁。

针对六个核心 C++ 包：
1. 通过仓内便携 colcon mixin（`cmake/colcon_mixins/sanitizers.mixin`）在隔离目录
   （`build_san/<mode>` / `install_san/<mode>` / `log_san/<mode>`）开启
   `-Wall -Wextra -Wshadow` 与 `asan-ubsan` / `tsan` 构建，不污染主 `build/` / `install/`；
2. 逐模式运行 `colcon test`（`tsan` 在 Linux 上自动以 `setarch <arch> -R` 关闭单进程 ASLR，
   规避内核 6.6+ `vm.mmap_rnd_bits=32` 与 GCC `libtsan2` 的内存映射冲突）；
3. 汇总编译告警计数、测试结果与失败细节；任一模式构建失败或单测失败即返回非 0。

用法：
  python3 scripts/checks/check_sanitizers.py --mode asan-ubsan
  python3 scripts/checks/check_sanitizers.py --mode tsan
  python3 scripts/checks/check_sanitizers.py --mode all
  python3 scripts/checks/check_sanitizers.py --packages agc_ground agc_perception --ctest-regex golden
  ./run_demo.sh test --only sanitizers
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Mapping, Sequence

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from scripts.run.run_affected import (  # noqa: E402
    CORE_CPP_PACKAGES, FAST_MIXIN, affected_seeds, changed_paths, docs_only,
    fast_mixins, missing_upstream, package_closure, ros_command, run_existing_gtests,
    workspace_packages,
)

MIXIN_FILE = ROOT / 'cmake' / 'colcon_mixins' / 'sanitizers.mixin'
TSAN_SUPP_FILE = ROOT / 'cmake' / 'colcon_mixins' / 'tsan_thirdparty.supp'
VALID_MODES: tuple[str, ...] = ('asan-ubsan', 'tsan')

_WARNING_RE = re.compile(r':\d+:\d+:\s+warning:\s+.*?(?:\[(-W[^\]]+)\])?$')
_WARNING_FLAG_RE = re.compile(r'\[(-W[^\]]+)\]\s*$')


def ensure_colcon_ignore_markers(*, root: Path = ROOT) -> list[Path]:
    """确保 `build_san/`、`install_san/`、`log_san/` 根目录下均有 `COLCON_IGNORE`，防主构建误扫。"""
    markers: list[Path] = []
    for base_name in ('build_san', 'install_san', 'log_san'):
        base_dir = root / base_name
        base_dir.mkdir(parents=True, exist_ok=True)
        marker = base_dir / 'COLCON_IGNORE'
        if not marker.exists():
            marker.write_text('', encoding='utf-8')
        markers.append(marker)
    return markers


def workspace_dirs(mode: str, *, root: Path = ROOT) -> dict[str, Path]:
    if mode not in VALID_MODES:
        raise ValueError('未知 sanitizer 模式：%r（可用：%s）' % (mode, ', '.join(VALID_MODES)))
    return {
        'build': root / 'build_san' / mode,
        'install': root / 'install_san' / mode,
        'log': root / 'log_san' / mode,
    }


def build_colcon_build_cmd(mode: str,
                           packages: Sequence[str] = CORE_CPP_PACKAGES,
                           *,
                           root: Path = ROOT,
                           mixin_file: Path = MIXIN_FILE,
                           parallel_workers: int | None = None,
                           cmake_clean_cache: bool = False,
                           selector: str = '--packages-select',
                           acceleration: Sequence[str] = ()) -> list[str]:
    dirs = workspace_dirs(mode, root=root)
    cmd = [
        'colcon', '--log-base', str(dirs['log']), 'build', '--base-paths', 'src',
        '--build-base', str(dirs['build']), '--install-base', str(dirs['install']),
        '--mixin-files', str(mixin_file),
    ]
    if acceleration:
        cmd.append(str(root / FAST_MIXIN))
    cmd.extend(['--mixin', mode, *acceleration, selector, *packages,
                '--event-handlers', 'console_direct+', '--cmake-args', '-DBUILD_TESTING=ON'])
    if parallel_workers is not None and parallel_workers > 0:
        cmd.extend(['--parallel-workers', str(parallel_workers)])
    if cmake_clean_cache:
        cmd.append('--cmake-clean-cache')
    return cmd


def build_colcon_test_cmd(mode: str,
                          packages: Sequence[str] = CORE_CPP_PACKAGES,
                          *,
                          root: Path = ROOT,
                          ctest_regex: str = '',
                          ctest_exclude: str = '',
                          wrap_setarch: bool = True) -> list[str]:
    dirs = workspace_dirs(mode, root=root)
    cmd: list[str] = []
    if wrap_setarch:
        cmd.extend(tsan_prefix(mode))
    cmd.extend([
        'colcon',
        '--log-base', str(dirs['log']),
        'test', '--base-paths', 'src',
        '--executor', 'sequential',
        '--build-base', str(dirs['build']),
        '--install-base', str(dirs['install']),
        '--packages-select', *packages,
        '--event-handlers', 'console_direct+', '--return-code-on-test-failure',
    ])
    ctest_args: list[str] = [' --no-tests=error']
    if ctest_regex:
        ctest_args.extend(['-R', ctest_regex])
    if ctest_exclude:
        ctest_args.extend(['-E', ctest_exclude])
    return cmd + ['--ctest-args', *ctest_args]


def tsan_prefix(mode: str) -> list[str]:
    if mode == 'tsan' and platform.system() == 'Linux' and shutil.which('setarch'):
        return ['setarch', platform.machine(), '-R']
    return []


def sanitizer_env(mode: str,
                  *,
                  base_env: Mapping[str, str] | None = None,
                  detect_leaks: bool = True,
                  apply_dds: bool = True) -> dict[str, str]:
    env = dict(os.environ if base_env is None else base_env)
    env.setdefault('ROS_DOMAIN_ID', '0')
    if apply_dds:
        demo_dir = str(ROOT / 'scripts' / 'demo')
        if demo_dir not in sys.path:
            sys.path.insert(0, demo_dir)
        try:
            import dds_transport
            dds_transport.apply(env)
        except Exception:  # noqa: BLE001
            pass
    if not env.get('ROS_LOG_DIR'):
        env['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='agc-san-roslog-')
    if mode == 'asan-ubsan':
        asan_opts = [
            'detect_leaks=%d' % (1 if detect_leaks else 0),
            'halt_on_error=1',
            'abort_on_error=0',
            'print_stacktrace=1',
            'symbolize=1',
        ]
        env['ASAN_OPTIONS'] = ':'.join(asan_opts)
        env['UBSAN_OPTIONS'] = 'print_stacktrace=1:halt_on_error=1'
        env.pop('TSAN_OPTIONS', None)
    elif mode == 'tsan':
        tsan_opts = ['halt_on_error=1', 'second_deadlock_stack=1']
        if TSAN_SUPP_FILE.is_file():
            tsan_opts.append('suppressions=%s' % TSAN_SUPP_FILE)
        env['TSAN_OPTIONS'] = ':'.join(tsan_opts)
        env.pop('ASAN_OPTIONS', None)
        env.pop('UBSAN_OPTIONS', None)
    else:
        raise ValueError('未知 sanitizer 模式：%r' % mode)
    return env


def summarize_compiler_warnings(output: str) -> dict[str, Any]:
    by_flag: dict[str, int] = {}
    agc_warnings: list[str] = []
    for line in (output or '').splitlines():
        if ': warning:' not in line:
            continue
        if not _WARNING_RE.search(line):
            continue
        fm = _WARNING_FLAG_RE.search(line)
        flag = fm.group(1) if fm else '(unflagged)'
        by_flag[flag] = by_flag.get(flag, 0) + 1
        if '/src/agc_' in line or 'src/agc_' in line:
            agc_warnings.append(line.strip())
    return {
        'total_warnings': sum(by_flag.values()),
        'agc_source_warnings': len(agc_warnings),
        'by_flag': dict(sorted(by_flag.items())),
        'sample_agc_warnings': agc_warnings[:20],
    }


def sanitizer_packages(root: Path, paths: set[str], allowed: Sequence[str]) -> set[str]:
    workspace = workspace_packages(root)
    seeds = affected_seeds(paths, workspace)
    affected = set(workspace) if seeds is None else package_closure(root, '--packages-above', seeds)
    return affected.intersection(allowed)


def run_mode(mode: str,
             packages: Sequence[str],
             *,
             root: Path = ROOT,
             ctest_regex: str = '',
             ctest_exclude: str = '',
             detect_leaks: bool = True,
             skip_build: bool = False,
             fail_on_agc_warnings: bool = True,
             parallel_workers: int | None = None,
             timeout_s: int = 600) -> dict[str, Any]:
    ensure_colcon_ignore_markers(root=root)
    dirs = workspace_dirs(mode, root=root)
    env = sanitizer_env(mode, detect_leaks=detect_leaks)
    result: dict[str, Any] = {
        'mode': mode,
        'packages': list(packages),
        'build_base': str(dirs['build']),
        'install_base': str(dirs['install']),
        'build_ok': True,
        'test_ok': False,
        'warnings': {'total_warnings': 0, 'agc_source_warnings': 0, 'by_flag': {}, 'sample_agc_warnings': []},
        'build_elapsed_s': 0.0,
        'test_elapsed_s': 0.0,
    }

    san_setup = dirs['install'] / 'setup.bash'
    if not skip_build:
        t0 = time.monotonic()
        missing = missing_upstream(root, dirs['install'], set(packages))
        bootstrap = package_closure(root, '--packages-up-to', missing)
        acceleration, notes = fast_mixins(dirs['build'], set(packages) | bootstrap)
        if notes:
            print(f'[sanitizers/{mode}] ' + '; '.join(notes), file=sys.stderr)
        stages = []
        if missing:
            stages.append(('--packages-up-to', sorted(missing)))
        # Tests run only on core packages in the downstream closure. Use an
        # explicit selection so colcon won't instrument unrelated/Python consumers.
        stages.append(('--packages-select', list(packages)))
        out = ''
        for selector, selected in stages:
            bcmd = build_colcon_build_cmd(mode, selected, root=root,
                                          parallel_workers=parallel_workers, selector=selector,
                                          acceleration=acceleration)
            proc = subprocess.run(ros_command(bcmd), cwd=root, env=env, capture_output=True,
                                  text=True, timeout=timeout_s)
            out += (proc.stdout or '') + '\n' + (proc.stderr or '')
            result['build_elapsed_s'] = round(time.monotonic() - t0, 2)
            result['build_returncode'] = proc.returncode
            result['build_ok'] = proc.returncode == 0
            result['warnings'] = summarize_compiler_warnings(out)
            result['build_tail'] = '\n'.join(out.splitlines()[-30:])
            if not result['build_ok'] or (fail_on_agc_warnings and result['warnings']['agc_source_warnings']):
                result['pass'] = False
                result['warning_gate_failed'] = bool(result['warnings']['agc_source_warnings'])
                return result

    if not san_setup.is_file() or any(
        not (dirs['build'] / package / 'CTestTestfile.cmake').is_file() for package in packages
    ):
        result.update({'pass': False, 'test_tail': 'Missing sanitizer install or configured CTest tests'})
        return result

    t1 = time.monotonic()
    tcmd = build_colcon_test_cmd(
        mode, packages, root=root, ctest_regex=ctest_regex, ctest_exclude=ctest_exclude
    )
    proc_t = subprocess.run(ros_command(tcmd, san_setup), cwd=root, env=env,
                            capture_output=True, text=True, timeout=timeout_s)
    tout = (proc_t.stdout or '') + '\n' + (proc_t.stderr or '')
    result['test_elapsed_s'] = round(time.monotonic() - t1, 2)
    result['test_returncode'] = proc_t.returncode
    # The test verb reports fresh failures. Scanning the entire build tree
    # would pick up stale XML from unrelated packages or prior -R selections.
    result['test_ok'] = result['pass'] = proc_t.returncode == 0
    result['test_tail'] = '\n'.join(tout.splitlines()[-35:])
    return result


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description='AGC 核心 C++ 包编译告警与 Sanitizer 单测门禁')
    ap.add_argument('--mode', default='all', choices=['asan-ubsan', 'tsan', 'all'])
    ap.add_argument('--packages', nargs='+', choices=CORE_CPP_PACKAGES, default=list(CORE_CPP_PACKAGES))
    ap.add_argument('--affected', action='store_true', help='按 Git 变更筛选受影响的下游核心包')
    ap.add_argument('--base', default='HEAD', help='--affected 的 Git 比较基准（默认 HEAD）')
    ap.add_argument('--read-only', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--ctest-regex', default='', help='透传 ctest -R 正则过滤')
    ap.add_argument('--ctest-exclude', default='', help='透传 ctest -E 正则排除')
    ap.add_argument('--no-leak-check', action='store_true',
                    help='在受限容器中禁用 ASan LeakSanitizer（detect_leaks=0）')
    ap.add_argument('--skip-build', action='store_true', help='跳过编译，直接复用 build_san/<mode> 跑单测')
    ap.add_argument('--fail-on-agc-warnings', dest='fail_on_agc_warnings', action='store_true', default=True,
                    help='棘轮门禁（默认开启）：AGC 源码产生任意 -Wall/-Wextra/-Wshadow 告警即判失败')
    ap.add_argument('--allow-agc-warnings', dest='fail_on_agc_warnings', action='store_false',
                    help='临时关闭 AGC 编译告警阻断（仅排查期用）')
    ap.add_argument('--parallel-workers', type=int, default=None)
    ap.add_argument('--timeout', type=int, default=600)
    ap.add_argument('--json', action='store_true', help='输出 JSON 格式报告')
    args = ap.parse_args(argv)

    if args.timeout <= 0:
        ap.error('--timeout must be positive')
    modes = list(VALID_MODES) if args.mode == 'all' else [args.mode]
    reports = []
    all_ok = True
    try:
        packages = sorted(set(args.packages))
        if args.affected:
            paths = changed_paths(ROOT, args.base)
            packages = [] if not paths or docs_only(paths) else sorted(sanitizer_packages(ROOT, paths, packages))
            if not packages:
                print('[sanitizers] no affected core C++ packages', file=sys.stderr)
        if args.read_only:
            if args.ctest_regex or args.ctest_exclude or args.json:
                ap.error('--read-only supports only direct gtest execution, not CTest filters or JSON')
            for mode in modes if packages else []:
                dirs = workspace_dirs(mode)
                rc = run_existing_gtests(dirs['build'], dirs['install'] / 'setup.bash', packages,
                                         timeout=args.timeout, prefix=tsan_prefix(mode),
                                         env=sanitizer_env(mode, detect_leaks=not args.no_leak_check))
                if rc:
                    return rc
            return 0
        if packages and not args.skip_build and not MIXIN_FILE.is_file():
            raise RuntimeError(f'missing mixin: {MIXIN_FILE}')
        for mode in modes if packages else []:
            rep = run_mode(
                mode, packages, ctest_regex=args.ctest_regex, ctest_exclude=args.ctest_exclude,
                detect_leaks=not args.no_leak_check, skip_build=args.skip_build,
                fail_on_agc_warnings=args.fail_on_agc_warnings,
                parallel_workers=args.parallel_workers, timeout_s=args.timeout,
            )
            reports.append(rep)
            all_ok = all_ok and rep['pass']
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        print(f'[sanitizers] {exc}', file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps({'pass': all_ok, 'modes': reports}, indent=2, ensure_ascii=False))
    else:
        for rep in reports:
            status = 'PASS' if rep['pass'] else 'FAIL'
            w = rep['warnings']
            print('[sanitizers/%s] %s · build=%.1fs test=%.1fs · warnings(total=%d, agc=%d)' % (
                rep['mode'], status, rep['build_elapsed_s'], rep['test_elapsed_s'],
                w['total_warnings'], w['agc_source_warnings']))
            if rep.get('test_result_summary'):
                print(rep['test_result_summary'])
            if not rep['pass']:
                print('--- failure tail ---')
                print(rep.get('test_tail') or rep.get('build_tail') or '')
    return 0 if all_ok else 1


if __name__ == '__main__':
    sys.exit(main())
