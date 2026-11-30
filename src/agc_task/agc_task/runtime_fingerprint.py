"""Location-independent inventory of installed system and Python runtime dependencies."""

from __future__ import annotations

import hashlib
import importlib.metadata
import json
import platform
import re
import subprocess


def _inventory(versions: list[str]) -> dict:
    canonical = '\n'.join(versions) + '\n'
    return {'sha256': hashlib.sha256(canonical.encode('utf-8')).hexdigest(),
            'packages': versions}


def dpkg_inventory() -> dict | None:
    try:
        result = subprocess.run(
            ['dpkg-query', '-W', '-f=${db:Status-Status}\t${binary:Package}=${Version}\n'],
            check=True, capture_output=True, text=True, timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    packages = sorted(line.partition('\t')[2] for line in result.stdout.splitlines()
                      if line.startswith('installed\t'))
    return _inventory(packages) if packages else None


def python_inventory() -> dict:
    # Retain precedence for duplicate distributions, but exclude environment paths.
    by_name: dict[str, list[str]] = {}
    for dist in importlib.metadata.distributions():
        name, version = dist.metadata.get('Name'), dist.version
        if name and version:
            key = re.sub(r'[-_.]+', '-', name).lower()
            by_name.setdefault(key, []).append(version)
    interpreter = platform.python_implementation() + ' ' + platform.python_version()
    return _inventory([f'python={interpreter}', *(
        f'{name}={version}' for name in sorted(by_name) for version in by_name[name])])


def capture() -> dict:
    return {'schema': 1, 'dpkg': dpkg_inventory(), 'python': python_inventory()}


if __name__ == '__main__':
    import sys

    inventory = capture()
    if sys.argv[1:] == ['--hashes']:
        for kind in ('dpkg', 'python'):
            print(inventory[kind]['sha256'] if inventory[kind] else '-')
    else:
        print(json.dumps(inventory, ensure_ascii=True))
