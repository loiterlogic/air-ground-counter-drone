#!/usr/bin/env python3
"""Read-only check of direct dependency declarations and ADR-0020 package boundaries.

This scans source declarations, not evaluated CMake or a built workspace. It
checks literal targets, package namespaces and conventional ament variables.
"""

import ast
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / 'src'
# CMake name → rosdep key / vendor package.
FIND_ALIAS = {
    'Eigen3': 'eigen', 'OpenCV': 'libopencv-dev', 'gz-sim8': 'gz_sim_vendor',
    'gz-plugin2': 'gz_plugin_vendor', 'gz-transport13': 'gz_transport_vendor',
    'gz-msgs10': 'gz_msgs_vendor', 'nlohmann_json': 'nlohmann-json-dev',
}
PY_DEPS = {
    'yaml': 'python3-yaml', 'launch': 'launch', 'launch_ros': 'launch_ros',
    'ament_index_python': 'ament_index_python', 'rclpy': 'rclpy', 'xacro': 'xacro',
}
DEP_TAGS = {
    'depend', 'build_depend', 'build_export_depend', 'exec_depend', 'test_depend',
    'buildtool_depend', 'buildtool_export_depend', 'doc_depend',
}
BUILD_TAGS = DEP_TAGS - {'exec_depend', 'doc_depend'}
PUBLIC_PACKAGES = {'agc_msgs', 'agc_control'}
FORBIDDEN = {'bt_navigator', 'nav2_bt_navigator'}

# Tokenize simple CMake commands, keeping quoted values intact, including '#'.
_CMAKE_TOKEN = re.compile(r'#\[(=*)\[(?s:.*?)\]\1\]|#[^\n]*|"(?:\\.|[^"\\])*"|[()]|[^\s()"#]+')
_PACKAGE_REF = re.compile(r'(?<![\w])agc_[a-z0-9_]+')


def cmake_commands(path):
    if not path.is_file():
        return []
    tokens = (token[0] for token in _CMAKE_TOKEN.finditer(path.read_text(encoding='utf-8'))
              if not token[0].startswith('#'))
    commands = []
    for name in tokens:
        if next(tokens, None) != '(':
            continue
        args = []
        depth = 1
        for token in tokens:
            depth += (token == '(') - (token == ')')
            if depth == 0:
                break
            args.append(token.strip('"'))
        commands.append((name.lower(), args))
    return commands


def python_dependencies(pkg_dir):
    for path in sorted(pkg_dir.rglob('*.py')):
        testing = any(part in {'test', 'tests'} for part in path.relative_to(pkg_dir).parts[:-1])
        for node in ast.walk(ast.parse(path.read_bytes(), filename=str(path))):
            if isinstance(node, ast.Import):
                names = (alias.name for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.level == 0:
                names = (node.module,)
            else:
                continue
            for name in names:
                key = PY_DEPS.get(name.split('.', 1)[0])
                if key:
                    yield key, testing


def dependency_cycles(edges):
    """Return concrete cycle paths in the local package graph."""
    active, done, cycles = [], set(), []

    def visit(pkg):
        if pkg in active:
            cycles.append(active[active.index(pkg):] + [pkg])
        elif pkg not in done:
            active.append(pkg)
            for dep in sorted(edges[pkg]):
                visit(dep)
            active.pop()
            done.add(pkg)

    for pkg in sorted(edges):
        visit(pkg)
    return cycles


def audit(src):
    manifests = {}
    cmake = {}
    for path in sorted(src.glob('agc_*/package.xml')):
        package = ET.parse(path).getroot()
        name = package.findtext('name').strip()
        manifests[name] = (path.parent, {(el.tag, (el.text or '').strip())
                                       for el in package if el.tag in DEP_TAGS})
        cmake[name] = cmake_commands(path.parent / 'CMakeLists.txt')

    library_owners = {args[0]: pkg for pkg, commands in cmake.items()
                      for command, args in commands if command == 'add_library' and args}
    nonpublic = manifests.keys() - PUBLIC_PACKAGES
    edges = {pkg: {dep for _, dep in tags if dep in manifests}
             for pkg, (_, tags) in manifests.items()}
    problems = set()
    for pkg, (folder, tags) in manifests.items():
        def report(message):
            problems.add(f'{pkg}: {message}')

        build_deps = {dep for tag, dep in tags if tag in BUILD_TAGS}
        for tag, dep in tags:
            if dep in FORBIDDEN:
                report(f'禁止依赖 {dep}（<{tag}>）')
            if dep in nonpublic and tag not in {'exec_depend', 'test_depend', 'doc_depend'}:
                report(f'业务包 {dep} 不允许 <{tag}>；运行编排使用 <exec_depend>')

        for command, args in cmake[pkg]:
            if not args:
                continue
            if command == 'find_package':
                dep = args[0]
                if FIND_ALIAS.get(dep, dep) not in build_deps:
                    report(f'find_package({dep}) → 未声明构建/测试依赖 {FIND_ALIAS.get(dep, dep)}')
            if command in {'find_package', 'ament_target_dependencies', 'target_link_libraries',
                           'link_libraries', 'ament_export_dependencies', 'ament_export_libraries'}:
                refs = args[1:] if command in {'ament_target_dependencies', 'target_link_libraries'} else args
                for arg in refs:
                    for forbidden in FORBIDDEN:
                        if re.search(rf'(?<![\w]){forbidden}(?![\w])', arg):
                            report(f'{command} → 禁止依赖 {forbidden}')
                    for ref in _PACKAGE_REF.findall(arg):
                        package_ref = ref.rstrip('_').removesuffix('_libraries')
                        if package_ref in nonpublic and package_ref != pkg:
                            report(f'{command} → 禁止业务包依赖 {package_ref}')
                    for item in re.split(r'[:/;<>]', arg):
                        library = item.removeprefix('-l').removeprefix('lib').split('.')[0]
                        owner = library_owners.get(library)
                        if owner and owner != pkg and library not in PUBLIC_PACKAGES:
                            report(f'{command} → 禁止链接 {owner} 内部库 {library}')
            if pkg == 'agc_air' and 'agc_air_lib' in args and (
                    command in {'ament_export_libraries', 'export'} or
                    (command == 'install' and args[0] == 'TARGETS')):
                report(f'{command} → agc_air_lib 不得安装或对外导出')

        for key, testing in set(python_dependencies(folder)):
            allowed = {'depend', 'exec_depend'} | ({'test_depend'} if testing else set())
            if not any((tag, key) in tags for tag in allowed):
                report(f'Python import → 未声明依赖 {key}')

    for cycle in dependency_cycles(edges):
        problems.add('依赖环：' + ' → '.join(cycle))
    return len(manifests), sorted(problems)


def main():
    try:
        count, problems = audit(SRC)
    except (OSError, SyntaxError, ET.ParseError) as exc:
        print(f'依赖 lint 无法读取源码：{exc}', file=sys.stderr)
        return 1
    if not count or problems:
        print('依赖 lint 发现问题：')
        for problem in problems or ['找不到 agc 包清单']:
            print('  - ' + problem)
        return 1
    print(f'依赖 lint 通过：{count} 个 agc 包，直接依赖声明与 ADR-0020 包边界')
    return 0


if __name__ == '__main__':
    sys.exit(main())
