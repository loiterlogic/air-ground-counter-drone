#!/usr/bin/env python3
"""Record the final worker image and its build-time package inventory via local Docker."""

import argparse
import hashlib
import io
import json
from pathlib import PurePosixPath
import re
import subprocess
import tarfile


IMAGE_ID = re.compile(r'sha256:[a-f0-9]{64}')
CONTAINER_ID = re.compile(r'[a-f0-9]{64}')
PACKAGE_LINE = re.compile(r'[a-z0-9][a-z0-9+.-]*(?::[a-z0-9-]+)?=[!-~]+')
PACKAGE_FILE = '/opt/agc-runtime-packages.txt'


def docker(*argv):
    return subprocess.check_output(['docker', *argv], timeout=30)


def inspect(kind, ref):
    entries = json.loads(docker(kind, 'inspect', '--', ref))
    if not isinstance(entries, list) or len(entries) != 1 or not isinstance(entries[0], dict):
        raise ValueError(f'expected exactly one Docker {kind}: {ref}')
    return entries[0]


def read_package_file(image_id):
    # Read from a fresh, never-started container of this image. The episode's
    # writable layer and mounts cannot supply a different inventory, and no
    # executable from the image needs to run.
    reader_id = docker('create', '--pull=never', '--network=none', '--read-only',
                       '--entrypoint=/bin/false', image_id).decode('ascii').strip()
    if not CONTAINER_ID.fullmatch(reader_id):
        raise ValueError('Docker did not return an immutable inventory reader ID')
    try:
        raw = docker('cp', f'{reader_id}:{PACKAGE_FILE}', '-')
        with tarfile.open(fileobj=io.BytesIO(raw), mode='r:') as archive:
            entries = archive.getmembers()
            if (len(entries) != 1 or entries[0].name != PurePosixPath(PACKAGE_FILE).name
                    or not entries[0].isfile() or not 0 < entries[0].size <= 4 * 1024**2):
                raise ValueError('expected exactly one regular package inventory file')
            with archive.extractfile(entries[0]) as file:
                return file.read()
    finally:
        docker('container', 'rm', '--', reader_id)


def capture(container_ref):
    container = inspect('container', container_ref)
    image_id = container.get('Image', '')
    container_id = container.get('Id', '')
    if not IMAGE_ID.fullmatch(image_id) or not CONTAINER_ID.fullmatch(container_id):
        raise ValueError('Docker did not return immutable container and image IDs')
    image = inspect('image', image_id)
    if image.get('Id') != image_id:
        raise ValueError('Docker returned a different image than the one used by the container')
    raw = read_package_file(image_id)
    packages = raw.decode('ascii').splitlines()
    if (not packages or packages != sorted(set(packages))
            or raw != ('\n'.join(packages) + '\n').encode('ascii')
            or any(not PACKAGE_LINE.fullmatch(line) for line in packages)
            or len({line.partition('=')[0] for line in packages}) != len(packages)):
        raise ValueError('image package inventory is missing or not canonical')
    return {
        'schema': 1,
        'container_id': container_id,
        'configured_image': container.get('Config', {}).get('Image'),
        'image_id': image_id,
        'repo_digests': sorted(set(image.get('RepoDigests') or [])),
        'dpkg': {'sha256': hashlib.sha256(raw).hexdigest(), 'packages': packages},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('container', help='name or ID of the episode container (before removal)')
    args = parser.parse_args()
    try:
        print(json.dumps(capture(args.container), indent=2))
    except (OSError, ValueError, TypeError, tarfile.TarError, subprocess.SubprocessError) as exc:
        parser.exit(1, f'worker image evidence: {exc}\n')


if __name__ == '__main__':
    main()
