#!/usr/bin/env python3
"""Build affected ROS packages, run their C++ unit tests and run read-only smoke."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path, PurePosixPath
import shlex
import shutil
import subprocess
import sys
import time
from typing import Iterable, Sequence

ROOT = Path(__file__).resolve().parents[2]
ROS_SETUP = Path('/opt/ros/jazzy/setup.bash')
FAST_MIXIN = Path('cmake/colcon_mixins/fast.mixin')
CORE_CPP_PACKAGES = (
    'agc_control', 'agc_sim', 'agc_perception', 'agc_air', 'agc_ground', 'agc_task',
)


def _git(root: Path, *args: str) -> bytes:
    proc = subprocess.run(['git', '-C', str(root), *args], capture_output=True, timeout=30)
    if proc.returncode:
        raise RuntimeError(f'git {args[0]}: {os.fsdecode(proc.stderr).strip()}')
    return proc.stdout


def changed_paths(root: Path, base: str = 'HEAD') -> set[str]:
    """Return both endpoints of renames, plus staged, unstaged and untracked paths.

    Compare the index with the requested commit and the worktree with the index
    separately: a staged edit undone in the worktree is still a change.
    Git failures are errors, never an empty successful diff.
    """
    if _git(root, 'rev-parse', '--show-prefix').rstrip(b'\n'):
        raise RuntimeError(f'not at the Git worktree root: {root}')
    commit = _git(root, 'rev-parse', '--verify', '--end-of-options', base + '^{commit}')
    diff = ('diff', '--name-only', '--no-renames', '--ignore-submodules=none', '-z')
    records = (
        _git(root, *diff, '--cached', commit.decode('ascii').strip(), '--'),
        _git(root, *diff, '--'),
        _git(root, 'ls-files', '--others', '--exclude-standard', '-z', '--'),
    )
    return {os.fsdecode(path) for data in records for path in data.split(b'\0') if path}


def docs_only(paths: set[str]) -> bool:
    return bool(paths) and all(path.startswith('docs/') for path in paths)


def affected_seeds(paths: Iterable[str], packages: dict[str, str]) -> set[str] | None:
    """Map changes to package names; None means the entire workspace is affected."""
    by_dir = {path: name for name, path in packages.items()}
    seeds = set()
    for path in paths:
        if path.startswith('docs/'):
            continue
        parts = PurePosixPath(path).parts
        pkg_dir = '/'.join(parts[:2])
        if not pkg_dir.startswith('src/') or pkg_dir not in by_dir:
            return None
        seeds.add(by_dir[pkg_dir])
    return seeds


def ros_command(cmd: Sequence[str], *overlays: Path) -> list[str]:
    # Positional argument forwarding avoids shell interpretation of user paths/regexes.
    setups = [str(path) for path in (ROS_SETUP, *overlays) if path.is_file()]
    return ['bash', '-c', 'while [ $# -gt 0 ] && [ "$1" != -- ]; do '
            '. "$1" >/dev/null || exit; shift; done; shift; exec "$@"',
            'agc-ros-env', *setups, '--', *cmd]


def _colcon_list(root: Path, *args: str) -> list[str]:
    cmd = ['colcon', '--log-base', '/dev/null', 'list', '--base-paths', 'src', *args]
    proc = subprocess.run(ros_command(cmd), cwd=root, capture_output=True, text=True, timeout=60)
    if proc.returncode or proc.stderr.strip():
        raise RuntimeError('colcon list: ' + (proc.stderr or proc.stdout).strip())
    return [line for line in proc.stdout.splitlines() if line]


def workspace_packages(root: Path) -> dict[str, str]:
    packages = {}
    for line in _colcon_list(root):
        fields = line.split('\t')
        if len(fields) != 3:
            raise RuntimeError(f'unexpected colcon package record: {line!r}')
        name, path, _ = fields
        packages[name] = Path(path).as_posix()
    if not packages:
        raise RuntimeError('colcon discovered no packages in src/')
    return packages


def package_closure(root: Path, selector: str, names: Iterable[str]) -> set[str]:
    selected = set(names)
    if not selected:
        return set()
    result = set(_colcon_list(root, '--names-only', selector, *sorted(selected)))
    if not selected <= result:
        raise RuntimeError(f'colcon {selector} did not select: {", ".join(sorted(selected - result))}')
    return result


def missing_upstream(root: Path, install: Path, targets: set[str]) -> set[str]:
    """Upstream workspace packages not built in this install (isolated or merged)."""
    upstream = package_closure(root, '--packages-up-to', targets) - targets
    return {name for name in upstream if not any(
        (prefix / 'share' / 'colcon-core' / 'packages' / name).is_file()
        for prefix in (install, install / name)
    )}


def cmake_cache(build: Path, package: str) -> dict[str, str]:
    cache = build / package / 'CMakeCache.txt'
    if not cache.is_file():
        return {}
    values = {}
    for line in cache.read_text(encoding='utf-8').splitlines():
        key, sep, value = line.partition('=')
        if sep and key.startswith('CMAKE_'):
            values[key.split(':', 1)[0]] = value
    return values


def fast_mixins(build: Path, packages: Iterable[str]) -> tuple[list[str], list[str]]:
    """Select available tools without implicitly replacing an existing CMake generator."""
    caches = [cmake_cache(build, name) for name in packages]
    generators = {cache.get('CMAKE_GENERATOR') for cache in caches if cache.get('CMAKE_GENERATOR')}
    mixins, notes = [], []
    ninja = shutil.which('ninja')
    ccache = shutil.which('ccache')
    if not ninja and any('Ninja' in generator for generator in generators):
        raise RuntimeError(f'{build} contains Ninja caches but ninja is unavailable')
    if generators - {'Ninja'}:
        notes.append('keeping cached generators (to switch to Ninja, explicitly rebuild/clear CMake caches)')
    elif ninja and ccache:
        mixins.append('fast-ninja')
    else:
        notes.append('Ninja/ccache unavailable; using existing/default generator')
    if shutil.which('mold'):
        mixins.append('linker-mold')
    elif shutil.which('ld.lld'):
        mixins.append('linker-lld')
        notes.append('mold unavailable; using lld')
    else:
        notes.append('mold/lld unavailable; using existing/default linker')
    return mixins, notes


def build_command(root: Path, selector: Sequence[str], mixins: Sequence[str],
                  cmake_args: Sequence[str] = ()) -> list[str]:
    cmd = ['colcon', 'build', '--base-paths', 'src', '--symlink-install', *selector]
    if mixins:
        cmd += ['--mixin-files', str(root / FAST_MIXIN), '--mixin', *mixins]
    return cmd + ['--cmake-args', '-DBUILD_TESTING=ON', *cmake_args]


def gtest_command(packages: Iterable[str]) -> list[str]:
    return [
        'colcon', 'test', '--base-paths', 'src', '--packages-select', *sorted(packages),
        '--return-code-on-test-failure', '--event-handlers', 'console_direct+',
        '--ctest-args', '-L', '^gtest$', ' --no-tests=error',
    ]


def gtest_invocations(build: Path, packages: Iterable[str], timeout: int = 30):
    """Yield (executable argv, cwd, timeout) for the workspace's ament gtests.

    Run the binaries, not the CTest/ament runner: the latter writes XML and
    Testing/ logs into build/. Use CTest only to read its registered inventory.
    """
    for package in sorted(packages):
        pkg_build = build / package
        if not (pkg_build / 'CTestTestfile.cmake').is_file():
            raise RuntimeError(f'{package}: no configured CTest tests; build with BUILD_TESTING=ON')
        output = subprocess.run(
            ['ctest', '--test-dir', str(pkg_build), '-L', '^gtest$', '--show-only=json-v1'],
            capture_output=True, text=True, check=True, timeout=timeout,
        )
        tests = json.loads(output.stdout)['tests']
        if not tests:
            raise RuntimeError(f'{package}: no gtests registered')
        for test in tests:
            props = {prop['name']: prop['value'] for prop in test['properties']}
            wrapper = test.get('command', [])
            if '--command' not in wrapper or props.keys() - {
                'LABELS', 'REQUIRED_FILES', 'TIMEOUT', 'WORKING_DIRECTORY', 'DISABLED',
            } or props.get('DISABLED'):
                raise RuntimeError(f'{package}: unsupported gtest registration: {test["name"]}')
            cmd = [arg for arg in wrapper[wrapper.index('--command') + 1:]
                   if not arg.startswith('--gtest_output=')]
            if not cmd or not os.access(cmd[0], os.X_OK) or any(
                not Path(path).is_file() for path in props.get('REQUIRED_FILES', [])
            ):
                raise RuntimeError(f'{package}: missing gtest executable: {test["name"]}')
            yield cmd, Path(props.get('WORKING_DIRECTORY', pkg_build)), props.get('TIMEOUT', timeout)


def run_existing_gtests(build: Path, setup: Path, packages: Iterable[str], *,
                        timeout: int = 300, env: dict[str, str] | None = None,
                        prefix: Sequence[str] = ()) -> int:
    if not setup.is_file():
        print(f'[cpp_unit] missing {setup}; build the workspace first', file=sys.stderr)
        return 2
    # GTEST_OUTPUT from the caller must not reintroduce writes to build/.
    env = dict(os.environ if env is None else env)
    for key in ('GTEST_OUTPUT', 'GTEST_FILTER', 'GTEST_TOTAL_SHARDS', 'GTEST_SHARD_INDEX',
                'GTEST_SHARD_STATUS_FILE', 'GTEST_REPEAT'):
        env.pop(key, None)
    deadline = time.monotonic() + timeout
    try:
        for cmd, cwd, test_timeout in gtest_invocations(build, packages):
            remaining = min(test_timeout, deadline - time.monotonic())
            if remaining <= 0:
                raise RuntimeError(f'overall C++ test timeout ({timeout}s)')
            argv = [*prefix, *cmd]
            print('+ ' + shlex.join(argv), flush=True)
            rc = subprocess.run(ros_command(argv, setup), cwd=cwd, env=env, timeout=remaining).returncode
            if rc:
                return rc if rc > 0 else 128 - rc
    except (OSError, RuntimeError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        print(f'[cpp_unit] {exc}', file=sys.stderr)
        return 2
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cpp-unit', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--timeout', type=int, default=300, help=argparse.SUPPRESS)
    parser.add_argument('--base', default='HEAD', help='compare worktree/index against this Git ref (default HEAD)')
    parser.add_argument('--dry-run', action='store_true', help='print planned commands without building or testing')
    args = parser.parse_args(argv)
    if args.cpp_unit:
        return run_existing_gtests(ROOT / 'build', ROOT / 'install/setup.bash',
                                   CORE_CPP_PACKAGES, timeout=args.timeout)
    try:
        paths = changed_paths(ROOT, args.base)
        if not paths:
            print('[fast] no changes')
            return 0
        if docs_only(paths):
            print('[fast] docs-only; run ./run_demo.sh test --only docs')
            return 0

        packages = workspace_packages(ROOT)
        seeds = affected_seeds(paths, packages)
        targets = set(packages) if seeds is None else package_closure(ROOT, '--packages-above', seeds)
        if not targets:
            raise RuntimeError('non-documentation changes selected no packages')
        missing = missing_upstream(ROOT, ROOT / 'install', targets)
        bootstrap = package_closure(ROOT, '--packages-up-to', missing)
        mixins, notes = fast_mixins(ROOT / 'build', targets | bootstrap)
        if notes:
            print('[fast] ' + '; '.join(notes), flush=True)
        if seeds is None:
            print('[fast] workspace-wide change; building all packages and running all default smoke groups')
        print('[fast] affected packages: ' + ', '.join(sorted(targets)), flush=True)

        workspace_types = {cache['CMAKE_BUILD_TYPE'] for name in packages
                           if 'CMAKE_BUILD_TYPE' in (cache := cmake_cache(ROOT / 'build', name))}
        if len(workspace_types) > 1:
            raise RuntimeError('main CMake build types already differ; reconcile build/ before the fast loop')
        cmake_args = [f'-DCMAKE_BUILD_TYPE={next(iter(workspace_types))}'] if workspace_types else []
        selector = [] if seeds is None else ['--packages-above', *sorted(seeds)]
        commands = []
        if missing:
            commands.append(build_command(ROOT, ['--packages-up-to', *sorted(missing)], mixins, cmake_args))
        commands.append(build_command(ROOT, selector, mixins, cmake_args))
        native = targets.intersection(CORE_CPP_PACKAGES)
        if native:
            commands.append(gtest_command(native))
        commands.append([sys.executable, str(ROOT / 'scripts/run/run_smoke.py'), '--fast', '--base', args.base])
        for cmd in commands:
            print('+ ' + shlex.join(cmd), flush=True)
            if args.dry_run:
                continue
            if cmd[:2] == ['colcon', 'test']:
                for package in native:
                    if not (ROOT / 'build' / package / 'CTestTestfile.cmake').is_file():
                        raise RuntimeError(f'{package}: no configured CTest tests; build with BUILD_TESTING=ON')
            executable = ros_command(cmd, ROOT / 'install/setup.bash') if cmd[0] == 'colcon' else cmd
            rc = subprocess.run(executable, cwd=ROOT).returncode
            if rc:
                return rc if rc > 0 else 128 - rc
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        print(f'[fast] {exc}', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
