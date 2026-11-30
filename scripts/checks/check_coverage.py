#!/usr/bin/env python3
"""Measure GCC line/branch coverage of AGC public-header candidates in an isolated build."""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ROS_SETUP = Path('/opt/ros/jazzy/setup.bash')
PACKAGES = ('agc_air', 'agc_control', 'agc_ground', 'agc_perception', 'agc_sim', 'agc_task')
CORE_HEADERS = (
    'src/agc_ground/include/agc_ground/safety_policy.hpp',
    'src/agc_task/include/agc_task/task_fsm.hpp',
    'src/agc_task/include/agc_task/start_transaction.hpp',
)
FLAGS = '-O0 -g --coverage'


def commands(root: Path, packages: list[str], gcc: str, gxx: str):
    colcon = ['colcon', '--log-base', str(root / 'log_cov')]
    common = ['--base-paths', str(root / 'src'), '--build-base', str(root / 'build_cov'),
              '--install-base', str(root / 'install_cov')]
    # agc_control is the only shared header dependency. Give GCC the same profile
    # filename when a consumer includes it through ament's install prefix.
    include_from = root / 'install_cov/agc_control/include'
    include_to = root / 'src/agc_control/include'
    cxx_debug = f'{FLAGS} "-fprofile-prefix-map={include_from}={include_to}"'
    build = [*colcon, 'build', *common, '--packages-up-to', *packages,
             '--cmake-args', '-DBUILD_TESTING=ON', '-DCMAKE_BUILD_TYPE=Debug', '-DAGC_SANITIZER=',
             f'-DCMAKE_C_COMPILER={gcc}', f'-DCMAKE_CXX_COMPILER={gxx}',
             '-DCMAKE_C_FLAGS=', '-DCMAKE_CXX_FLAGS=',
             f'-DCMAKE_C_FLAGS_DEBUG={FLAGS}', f'-DCMAKE_CXX_FLAGS_DEBUG={cxx_debug}',
             '-DCMAKE_EXE_LINKER_FLAGS=--coverage', '-DCMAKE_SHARED_LINKER_FLAGS=--coverage',
             '-DCMAKE_MODULE_LINKER_FLAGS=--coverage']
    test = [*colcon, 'test', *common, '--packages-select', *packages,
            '--return-code-on-test-failure', '--ctest-args', '-L', '^gtest$', ' --no-tests=error']
    return build, test


def isolated_dirs(root: Path) -> Path:
    for name in ('build_cov', 'install_cov', 'log_cov'):
        path = root / name
        if path.resolve() != path:
            raise ValueError(f'refusing redirected coverage workspace: {path}')
        path.mkdir(exist_ok=True)
        marker = path / 'COLCON_IGNORE'
        if marker.is_symlink():
            raise ValueError(f'refusing redirected colcon marker: {marker}')
        marker.touch(exist_ok=True)
    return root / 'build_cov'


def coverage_env(root: Path) -> dict[str, str]:
    env = os.environ.copy()
    # An already sourced primary/sanitizer overlay must not leak into this build.
    for key in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'LD_LIBRARY_PATH',
                'PATH', 'PKG_CONFIG_PATH', 'PYTHONPATH'):
        if key in env:
            env[key] = os.pathsep.join(p for p in env[key].split(os.pathsep) if p and
                                       not Path(p).resolve().is_relative_to(root))
    for key in ('GCOV_PREFIX', 'GCOV_PREFIX_STRIP', 'CFLAGS', 'CXXFLAGS', 'LDFLAGS'):
        env.pop(key, None)
    env['COLCON_DEFAULTS_FILE'] = os.devnull
    return env


def report_command(root: Path, gcovr: str, gcov: str, packages: list[str]):
    return [gcovr, '--config', os.devnull, '--root', str(root),
            '--filter', r'src/agc_[^/]+/include/.*\.hpp$',
            '--exclude-throw-branches', '--exclude-unreachable-branches',
            '--gcov-executable', gcov, '--json-summary', '-',
            *(str(root / 'build_cov' / package) for package in packages)]


def make_report(root: Path, data: dict, packages: list[str], core_line_min: float) -> dict:
    candidates = sorted(p.relative_to(root).as_posix() for p in
                        (root / 'src').glob('agc_*/include/*/**/*.hpp'))
    rows = {row['filename']: row for row in data['files']}
    uninstrumented = [name for name in candidates if not rows.get(name, {}).get('line_total')]
    selected = set(packages)
    warnings = []
    for name in CORE_HEADERS:
        if name.split('/')[1] not in selected:
            continue
        row = rows.get(name, {})
        if not row.get('line_total'):
            warnings.append(f'{name}: uninstrumented (0%*, no executable lines reported)')
        elif row['line_percent'] < core_line_min:
            warnings.append(f'{name}: {row["line_percent"]:.1f}% lines < {core_line_min:g}%')
    return {**data, 'packages_tested': packages, 'header_candidates': candidates,
            'uninstrumented_headers': uninstrumented, 'core_line_min': core_line_min,
            'warnings': warnings,
            'limitations': ('Public .hpp candidates are a path-based proxy, not proof of ROS-free code. '
                            'Uninstrumented headers are 0%* (unknown executable-line denominator); '
                            'the GCC line/branch totals exclude them and are not whole-repository coverage.')}


def run(root: Path, packages: list[str], core_line_min: float, timeout: int) -> int:
    if not ROS_SETUP.is_file():
        raise ValueError(f'missing {ROS_SETUP}; ROS 2 Jazzy underlay is required')
    gcc, gxx, gcov, gcovr = (shutil.which(name) for name in ('gcc', 'g++', 'gcov', 'gcovr'))
    if not all((gcc, gxx, gcov, gcovr)):
        raise ValueError('install GCC (gcc, g++, gcov) and gcovr')
    build_base = isolated_dirs(root)
    env = coverage_env(root)
    build, test = commands(root, packages, gcc, gxx)
    for phase, cmd in [('build', build), ('test', test)]:
        if phase == 'test':
            # A fresh measurement must not count executions from a previous test run.
            for package in packages:
                package_build = build_base / package
                if package_build.resolve() != package_build:
                    raise ValueError(f'refusing redirected package build: {package_build}')
                for counter in package_build.rglob('*.gcda'):
                    if not counter.resolve().is_relative_to(package_build):
                        raise ValueError(f'refusing coverage counter outside {package_build}: {counter}')
                    counter.unlink()
        print(f'coverage: {phase} ({", ".join(packages)})', flush=True)
        subprocess.run(['bash', '-c', '. "$1" >/dev/null && shift && exec "$@"',
                        'agc-coverage', str(ROS_SETUP), *cmd], cwd=root, env=env,
                       check=True, timeout=timeout)
    completed = subprocess.run(report_command(root, gcovr, gcov, packages), cwd=root, env=env,
                               text=True, stdout=subprocess.PIPE, check=True, timeout=timeout)
    report = make_report(root, json.loads(completed.stdout), packages, core_line_min)
    report['root'] = '.'  # gcovr stdout is rooted at cwd; the saved filenames are repo-relative.
    path = build_base / 'header_coverage.json'
    if path.is_symlink():
        raise ValueError(f'refusing redirected coverage report: {path}')
    path.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(f'coverage: GCC lines {report["line_percent"]:.1f}% ({report["line_covered"]}/{report["line_total"]}), '
          f'branches {report["branch_percent"]:.1f}% ({report["branch_covered"]}/{report["branch_total"]})')
    for name in report['uninstrumented_headers']:
        print(f'  0%* uninstrumented: {name}')
    for warning in report['warnings']:
        print(f'WARN: {warning}', file=sys.stderr)
    print(f'{report["limitations"]}\nReport: {path}')
    # A threshold warning is advisory; no coverage evidence at all is a tool failure.
    return 0 if report['line_total'] else 2


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--packages', nargs='+', choices=PACKAGES, default=list(PACKAGES),
                        help='C++ packages whose gtests run (default: all six)')
    parser.add_argument('--core-line-min', type=float, default=85,
                        help='per-header advisory line coverage threshold for safety/FSM/start transaction')
    parser.add_argument('--timeout', type=int, default=1800, help='time limit per phase (seconds)')
    args = parser.parse_args(argv)
    if not 0 <= args.core_line_min <= 100 or args.timeout < 1:
        parser.error('--core-line-min must be 0..100 and --timeout must be positive')
    try:
        return run(ROOT, sorted(set(args.packages)), args.core_line_min, args.timeout)
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
        print(f'coverage: {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
