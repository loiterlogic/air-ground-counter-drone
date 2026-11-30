#!/usr/bin/env python3
"""Run clang-tidy on changed AGC C++ lines using existing colcon compile databases."""

import argparse
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
from functools import cache
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if __name__ == '__main__':
    sys.path.insert(0, str(ROOT))

from scripts.run.run_affected import changed_paths

SOURCES = {'.cpp', '.cc', '.cxx'}
HEADERS = {'.hpp', '.h', '.hh', '.hxx'}
HEADER_FILTER = r'^.*/src/agc_[^/]+/include/.*'
HUNK = re.compile(rb'^@@ -\d+(?:,\d+)? \+(\d+)(?:,(\d+))? @@', re.M)
INCLUDE = re.compile(r'^\s*#\s*include\s*(["<])([^">\n]+)[">]', re.M)
DIAGNOSTIC = re.compile(r'^(.+?):(\d+):\d+: (?:warning|error):', re.M)
INCLUDE_OPTIONS = ('-isystem', '-iquote', '-idirafter', '-I')


def agc_path(relative: Path) -> bool:
    parts = relative.parts
    return len(parts) >= 3 and parts[0] == 'src' and parts[1].startswith('agc_')


def public_header(relative: Path) -> bool:
    return (agc_path(relative) and len(relative.parts) >= 5 and
            relative.parts[2:4] == ('include', relative.parts[1]) and relative.suffix in HEADERS)


def git(root: Path, *args: str) -> bytes:
    return subprocess.run(['git', '-C', str(root), '--literal-pathspecs', *args], check=True,
                          capture_output=True, timeout=30).stdout


def changed_lines(root: Path, base: str) -> dict[Path, list[list[int]]]:
    paths = changed_paths(root, base)
    commit = git(root, 'rev-parse', '--verify', '--end-of-options', f'{base}^{{commit}}').strip().decode()
    untracked = set(git(root, 'ls-files', '--others', '--exclude-standard', '-z').split(b'\0'))
    changes = {}
    for name in sorted(paths):
        relative = Path(name)
        if not agc_path(relative) or (relative.suffix not in SOURCES and not public_header(relative)):
            continue
        path = root / relative
        if not path.is_file() or path.is_symlink():
            continue
        if os.fsencode(name) in untracked:
            count = len(path.read_bytes().splitlines())
            ranges = [[1, count]] if count else []
        else:
            diff = git(root, 'diff', '--no-ext-diff', '--no-textconv', '--no-renames', '--text',
                       '-U0', commit, '--', name)
            ranges = []
            for first, count in HUNK.findall(diff):
                start, size = int(first), int(count or b'1')
                if size:
                    ranges.append([start, start + size - 1])
        if ranges:
            changes[path] = ranges
    return changes


def include_directory(root: Path, directory: Path) -> Path:
    """Use live source headers instead of copied headers from an AGC install overlay."""
    try:
        parts = directory.relative_to(root).parts
    except ValueError:
        return directory
    if not parts or not (parts[0] == 'install' or parts[0].startswith('install_')):
        return directory
    for part in parts[1:]:
        source = root / 'src' / part / 'include'
        if part.startswith('agc_') and (source / part).is_dir() and directory.name == 'include':
            return source
    return directory


def compile_entries(root: Path, build_base: Path):
    """Merge colcon package databases without changing compile working directories."""
    entries, include_dirs, keys = [], {}, set()
    databases = sorted(build_base.glob('agc_*/compile_commands.json'))
    if not databases:
        raise ValueError(f'{build_base}: no agc_*/compile_commands.json; build with -DCMAKE_EXPORT_COMPILE_COMMANDS=ON')
    for db in databases:
        rows = json.loads(db.read_text(encoding='utf-8'))
        if not isinstance(rows, list):
            raise ValueError(f'{db}: expected a compile database array')
        for row in rows:
            directory = (db.parent / row['directory']).resolve()
            source = (directory / row['file']).resolve()
            if not source.is_relative_to(root) or not agc_path(source.relative_to(root)):
                continue
            if source.suffix not in SOURCES or not source.is_file():
                continue
            argv = list(row['arguments']) if 'arguments' in row else shlex.split(row['command'])
            folders = []
            i = 1
            while i < len(argv):
                option = next((p for p in INCLUDE_OPTIONS if argv[i].startswith(p)), '')
                if not option:
                    i += 1
                    continue
                value = argv[i][len(option):]
                start = i
                if not value:
                    i += 1
                    value = argv[i]
                folder = (directory / value).resolve()
                live = include_directory(root, folder)
                folders.append(live)
                # ament may pass workspace headers as SYSTEM; analyze them, not third-party headers.
                if option == '-isystem' and live.is_relative_to(root / 'src'):
                    option = '-I'
                if live != folder or not argv[start].startswith(option):
                    argv[start:i + 1] = [option, str(live)]
                    i = start + 1
                i += 1
            key = (source, directory, tuple(argv))
            if key not in keys:
                keys.add(key)
                include_dirs.setdefault(source, []).append(tuple(dict.fromkeys(folders)))
                entries.append({'directory': str(directory), 'file': str(source), 'arguments': argv})
    if not entries:
        raise ValueError(f'{build_base}: no existing AGC C++ TUs in compile databases')
    return entries, include_dirs


def select_units(root: Path, changes: dict[Path, list[list[int]]], entries, include_dirs):
    """Follow literal includes transitively from build-known TUs, never guess a compiler command."""
    sources = {Path(entry['file']) for entry in entries}
    headers = {path for path in changes if path.suffix in HEADERS}
    units = sources & changes.keys()
    missing = {path for path in changes if path.suffix in SOURCES and path not in sources}
    if not headers:
        return units, missing

    @cache
    def neighbors(path, search_dirs):
        children = []
        for quote, name in INCLUDE.findall(path.read_text(encoding='utf-8', errors='replace')):
            directories = (path.parent, *search_dirs) if quote == '"' else search_dirs
            for directory in directories:
                child = directory / name
                if child.is_file():
                    child = child.resolve()
                    if child.is_relative_to(root) and agc_path(child.relative_to(root)):
                        children.append(child)
                    break
        return children

    found = set()
    for source in sorted(sources):
        for directories in include_dirs[source]:
            visited, pending = set(), [source]
            while pending:
                path = pending.pop()
                if path in visited:
                    continue
                visited.add(path)
                pending.extend(neighbors(path, directories))
            if headers & visited:
                units.add(source)
                found.update(headers & visited)
    return units, missing | (headers - found)


def run(root: Path, build_base: Path, base: str, executable: str, timeout: int) -> int:
    changes = changed_lines(root, base)
    if not changes:
        print('clang-tidy: no changed AGC C++ lines')
        return 0
    entries, include_dirs = compile_entries(root, build_base)
    units, missing = select_units(root, changes, entries, include_dirs)
    for path in sorted(missing):
        print(f'clang-tidy: no compiled TU for {path.relative_to(root)}', file=sys.stderr)
    if not units:
        return 2
    tool = shutil.which(executable)
    if not tool:
        raise ValueError(f'{executable} not found; install clang-tidy')
    line_filter = [{'name': str(path), 'lines': lines} for path, lines in changes.items()]
    with tempfile.TemporaryDirectory(prefix='agc-clang-tidy-') as tmp:
        Path(tmp, 'compile_commands.json').write_text(json.dumps(entries), encoding='utf-8')
        result = subprocess.run([tool, '-p', tmp, f'--config-file={root / ".clang-tidy"}',
                                 f'--header-filter={HEADER_FILTER}', f'--line-filter={json.dumps(line_filter)}',
                                 *map(str, sorted(units))], cwd=root, text=True, capture_output=True,
                                timeout=timeout)
    if result.stdout:
        print(result.stdout, end='')
    if result.stderr:
        print(result.stderr, end='', file=sys.stderr)
    if result.returncode or missing:
        return 2
    for name, number in DIAGNOSTIC.findall(result.stdout + '\n' + result.stderr):
        path = (root / name).resolve()
        if any(first <= int(number) <= last for first, last in changes.get(path, ())):
            return 1
    print(f'clang-tidy: {len(changes)} changed C++ files, {len(units)} TUs, no changed-line findings')
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base', default='HEAD', help='compare this Git commit with the worktree')
    parser.add_argument('--build-base', default=Path('build'), type=Path,
                        help='colcon build base (e.g. build_san/asan-ubsan)')
    parser.add_argument('--clang-tidy', default='clang-tidy', help='clang-tidy executable')
    parser.add_argument('--timeout', default=120, type=int, help='clang-tidy time limit (seconds)')
    args = parser.parse_args(argv)
    if args.timeout < 1:
        parser.error('--timeout must be positive')
    try:
        return run(ROOT, (ROOT / args.build_base).resolve(), args.base, args.clang_tidy, args.timeout)
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, IndexError, subprocess.SubprocessError) as exc:
        detail = getattr(exc, 'stderr', None)
        print(f'clang-tidy: {os.fsdecode(detail).strip() if detail else exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
