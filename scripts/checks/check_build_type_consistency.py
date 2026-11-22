#!/usr/bin/env python3
"""核查同一工作区中已构建 CMake 包的构建类型。"""

import argparse
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


def _build_type(cache: Path) -> str:
    with cache.open(encoding='utf-8') as stream:
        for line in stream:
            key, separator, value = line.partition('=')
            if separator and key.startswith('CMAKE_BUILD_TYPE:'):
                return value.rstrip('\r\n')
    return ''


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir', type=Path, default=ROOT / 'build',
                        help='构建目录（默认仓库根的 build/）')
    args = parser.parse_args(argv)
    caches = sorted(args.build_dir.glob('*/CMakeCache.txt'))
    if not caches:
        print('未构建，跳过')
        return 0

    try:
        types = {cache.parent.name: _build_type(cache) for cache in caches}
    except (OSError, UnicodeError) as exc:
        print('无法读取 CMake 缓存：%s' % exc, file=sys.stderr)
        return 2

    if len(set(types.values())) == 1:
        build_type = next(iter(types.values()))
        print('CMAKE_BUILD_TYPE 一致（%d 个包，%s）' % (len(types), build_type or '<空>'))
        return 0

    print('CMAKE_BUILD_TYPE 不一致：', file=sys.stderr)
    for package, build_type in types.items():
        print('  %s: %s' % (package, build_type or '<空>'), file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
