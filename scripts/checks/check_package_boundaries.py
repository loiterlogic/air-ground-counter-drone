#!/usr/bin/env python3
"""Read-only colcon package roster and source-declared CMake boundary check."""

import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if __name__ == '__main__':
    sys.path.insert(0, str(ROOT))

from scripts.tools.dep_audit import DEP_TAGS, audit, cmake_commands, dependency_cycles

# docs/conventions/包边界.md §1, including the vendored interface package.
PACKAGES = frozenset({
    'agc_air', 'agc_control', 'agc_ground', 'agc_msgs', 'agc_perception',
    'agc_rl', 'agc_sim', 'agc_task', 'px4_msgs',
})
CONTROL_USERS = {'agc_air', 'agc_ground'}
# Existing shared header utilities (QoS, clock and map identity), not plugin links.
UTILITY_TARGETS = {
    'agc_perception': {'agc_perception_components', 'test_map_adapter_core'},
    'agc_sim': {'sim_step_controller'},
    'agc_task': {'task_manager', 'scenario_reset', 'run_logger', 'link_loss_gate',
                 'target_takeoff_guard'},
}
TARGET_COMMANDS = {'ament_target_dependencies', 'target_link_libraries'}
REFERENCE_COMMANDS = TARGET_COMMANDS | {
    'find_package', 'link_libraries', 'ament_export_dependencies', 'ament_export_libraries',
}
VARIABLE = re.compile(r'\$\{([A-Za-z0-9_]+)\}')
IDENTIFIER = re.compile(r'[A-Za-z_][A-Za-z_0-9]*')


def colcon_roster(root: Path) -> dict[str, Path]:
    result = subprocess.run(['colcon', '--log-base', '/dev/null', 'list', '--base-paths', 'src'],
                            cwd=root, check=True, capture_output=True, text=True, timeout=30)
    roster = {}
    for line in result.stdout.splitlines():
        name, path, _ = line.split('\t')
        if name in roster:
            raise ValueError(f'duplicate colcon package: {name}')
        roster[name] = root / path
    return roster


def allowed_tag(src: str, dst: str, tag: str) -> bool:
    if src in {'agc_msgs', 'px4_msgs'} or src == dst:
        return False
    if dst == 'agc_msgs':
        return src != 'agc_control'
    if dst == 'px4_msgs':
        return (src, tag) in {('agc_air', 'depend'), ('agc_task', 'exec_depend')}
    if tag == 'exec_depend':
        return True  # runtime edges never authorize a CMake link
    if dst == 'agc_control':
        return src in CONTROL_USERS or src in UTILITY_TARGETS
    # Existing test-only perception → ground replay and snapshot fixture.
    return (src, dst, tag) == ('agc_perception', 'agc_ground', 'test_depend')


def allowed_reference(src: str, dst: str, command: str, target: str) -> bool:
    if src == dst:
        return True
    if src in {'agc_msgs', 'px4_msgs'}:
        return False
    if dst == 'agc_msgs':
        return src != 'agc_control'
    if dst == 'px4_msgs':
        return src == 'agc_air'
    if dst == 'agc_control':
        return src in CONTROL_USERS or (
            src in UTILITY_TARGETS and (command == 'find_package' or
            (command == 'ament_target_dependencies' and target in UTILITY_TARGETS[src]))
        )
    return False


def words(args, values):
    """Resolve ordinary set/list(APPEND) references, not arbitrary CMake code."""
    pending, visited = list(args), set()
    while pending:
        arg = pending.pop()
        yield from IDENTIFIER.findall(arg)
        for var in VARIABLE.findall(arg):
            if var not in visited:
                visited.add(var)
                pending.extend(values.get(var, ()))


def cmake_violations(root: Path, roster: dict[str, Path]) -> set[str]:
    commands = {}
    libraries = defaultdict(set)
    for package, directory in roster.items():
        commands[package] = []
        for file in sorted({*directory.rglob('CMakeLists.txt'), *directory.rglob('*.cmake')}):
            for command, args in cmake_commands(file):
                if args:
                    commands[package].append((file, command, args))
                    if command == 'add_library' and IDENTIFIER.fullmatch(args[0]):
                        libraries[args[0]].add(package)

    problems = set()
    for package, entries in commands.items():
        values = defaultdict(set)
        for _, command, args in entries:
            if command == 'set':
                values[args[0]].update(args[1:])
            elif command == 'list' and len(args) > 1 and args[0].upper() in {'APPEND', 'PREPEND'}:
                values[args[1]].update(args[2:])
        for file, command, args in entries:
            if command not in REFERENCE_COMMANDS:
                continue
            target = args[0] if command in TARGET_COMMANDS else ''
            references = args[1:] if target else args[:1] if command == 'find_package' else args
            location = file.relative_to(root)
            for word in set(words(references, values)):
                package_word = re.sub(r'_(?:LIBRARIES|TARGETS|INCLUDE_DIRS|DIR)$', '', word)
                if package_word.startswith(('agc_msgs__rosidl_', 'px4_msgs__rosidl_')):
                    package_word = package_word.split('__', 1)[0]
                if package_word in roster and not allowed_reference(package, package_word, command, target):
                    problems.add(f'{location}: {command}({target or word}) → 禁止依赖 {package_word}')
                library = word if word in libraries else word.removeprefix('lib')
                if library not in libraries:
                    library = word.removeprefix('l')  # -l<target>
                owners = libraries.get(library, set())
                if owners and package not in owners and library not in roster:
                    problems.add(f'{location}: {command}({target or word}) → 禁止链接内部库 {library}'
                                 f' ({", ".join(sorted(owners))})')
    return problems


def check(root: Path) -> list[str]:
    roster = colcon_roster(root)
    problems = {f'colcon 未发现规定包 {name}' for name in PACKAGES - roster.keys()}
    problems.update(f'colcon 发现未规定包 {name}' for name in roster.keys() - PACKAGES)
    if problems:
        return sorted(problems)

    edges = {}
    for package, path in roster.items():
        if path.resolve() != (root / 'src' / package).resolve():
            problems.add(f'{package}: 包位置应为 src/{package}，实际为 {path}')
            continue
        manifest = ET.parse(path / 'package.xml').getroot()
        if manifest.findtext('name', '').strip() != package:
            problems.add(f'{path}/package.xml: 包名与 colcon 不一致（{package}）')
        edges[package] = set()
        for entry in manifest:
            dst = (entry.text or '').strip()
            if entry.tag not in DEP_TAGS or dst not in roster:
                continue
            edges[package].add(dst)
            if not allowed_tag(package, dst, entry.tag):
                problems.add(f'{package}: <{entry.tag}> 禁止依赖 {dst}')
    if len(edges) != len(roster):
        return sorted(problems)
    # The existing audit already checks AGC cycles; this also includes px4_msgs.
    _, direct_problems = audit(root / 'src')
    problems.update(direct_problems)
    problems.update('依赖环：' + ' → '.join(cycle) for cycle in dependency_cycles(edges))
    problems.update(cmake_violations(root, roster))
    return sorted(problems)


def main() -> int:
    try:
        problems = check(ROOT)
    except (OSError, ValueError, SyntaxError, ET.ParseError, subprocess.SubprocessError) as exc:
        detail = getattr(exc, 'stderr', None)
        print(f'包边界无法检查：{detail.strip() if detail else exc}', file=sys.stderr)
        return 2
    if problems:
        print('包边界检查失败：\n  ' + '\n  '.join(problems), file=sys.stderr)
        return 1
    print(f'包边界检查通过：{len(PACKAGES)} 个包、清单依赖与 CMake 链接')
    return 0


if __name__ == '__main__':
    sys.exit(main())
