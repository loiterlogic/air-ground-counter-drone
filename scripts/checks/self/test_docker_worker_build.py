"""Offline tests for final Docker image evidence and verify network ownership."""

import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'docker'))
import worker_image_evidence as evidence  # noqa: E402


IMAGE = 'sha256:' + 'a' * 64
CONTAINER = 'b' * 64
READER = 'c' * 64
NETWORK = 'd' * 64
PACKAGES = b'libfmt9:amd64=9.1.0+ds1-2\nros-jazzy-fastcdr=2.2.8-1noble.moved\n'


def archive_inventory(raw, *, symlink=False):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w') as tar:
        entry = tarfile.TarInfo('agc-runtime-packages.txt')
        if symlink:
            entry.type = tarfile.SYMTYPE
            entry.linkname = '/etc/passwd'
            tar.addfile(entry)
        else:
            entry.size = len(raw)
            tar.addfile(entry, io.BytesIO(raw))
    return buf.getvalue()


@pytest.mark.parametrize('bad', ['', 'mismatched-id', 'noncanonical', 'symlink'])
def test_image_evidence_uses_container_image_id_and_reads_only_its_build_inventory(monkeypatch, bad):
    calls = []
    digest = 'agc/worker@sha256:' + 'e' * 64

    def docker(*args):
        calls.append(args)
        if args == ('container', 'inspect', '--', 'running-worker'):
            return json.dumps([{'Image': IMAGE, 'Id': CONTAINER,
                                'Config': {'Image': 'agc-worker:local'}}]).encode()
        if args == ('image', 'inspect', '--', IMAGE):
            return json.dumps([{'Id': IMAGE if bad != 'mismatched-id' else 'sha256:' + 'f' * 64,
                                'RepoDigests': [digest]}]).encode()
        if args == ('create', '--pull=never', '--network=none', '--read-only',
                    '--entrypoint=/bin/false', IMAGE):
            return (READER + '\n').encode()
        if args == ('cp', f'{READER}:{evidence.PACKAGE_FILE}', '-'):
            return archive_inventory(b'unversioned\n' if bad == 'noncanonical' else PACKAGES,
                                     symlink=bad == 'symlink')
        assert args == ('container', 'rm', '--', READER)
        return b''

    monkeypatch.setattr(evidence, 'docker', docker)
    if bad:
        with pytest.raises(ValueError, match='different image|inventory'):
            evidence.capture('running-worker')
    else:
        assert evidence.capture('running-worker') == {
            'schema': 1, 'image_id': IMAGE, 'container_id': CONTAINER, 'repo_digests': [digest],
            'configured_image': 'agc-worker:local',
            'dpkg': {'sha256': hashlib.sha256(PACKAGES).hexdigest(),
                     'packages': PACKAGES.decode().splitlines()},
        }
    assert calls[-1] == (('image', 'inspect', '--', IMAGE) if bad == 'mismatched-id'
                         else ('container', 'rm', '--', READER))


@pytest.mark.parametrize(('run_status', 'cleanup_status', 'expected'), [(0, 0, 0), (7, 0, 7), (0, 1, 1)])
def test_verify_network_is_owned_private_and_cleaned(tmp_path, run_status, cleanup_status, expected):
    log = tmp_path / 'commands'
    docker = tmp_path / 'docker'
    docker.write_text(f'''#!/bin/bash
printf '%s\\n' "$*" >> "$LOG"
case "$1 $2" in
  'build --quiet') printf '%s\\n' '{IMAGE}' ;;
  'network create') printf '%s\\n' '{NETWORK}' ;;
  'run --rm') exit {run_status} ;;
  'network rm') exit {cleanup_status} ;;
  *) exit 91 ;;
esac
''')
    docker.chmod(0o700)
    env = dict(os.environ, PATH=f'{tmp_path}:{os.environ["PATH"]}', LOG=str(log))
    result = subprocess.run(['bash', 'scripts/run/verify_in_docker.sh'], cwd=ROOT, env=env,
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == expected, result.stderr
    build, create, run, delete = log.read_text().splitlines()
    assert '--target verify' in build and '--load' in build
    assert create.startswith('network create --driver bridge --internal --label agc.verify.owner=')
    owner, name = create.split()[-2:]
    assert name == 'agc-verify-' + owner.partition('=')[2]
    assert f'--network {NETWORK}' in run and run.endswith(' ' + IMAGE)
    assert 'AGC_DDS_TRANSPORT_POLICY=subnet-shm' in run and 'LOCALHOST' not in run
    assert delete == f'network rm -- {NETWORK}'


def test_apt_package_names_float_only_for_ros(monkeypatch, tmp_path):
    docker = ROOT / 'docker'
    lock = dict(line.split('=', 1) for line in (docker / 'runtime-apt.lock').read_text().splitlines())
    assert not any(name.startswith('ros-jazzy-') for name in lock)
    dockerfile = (docker / 'worker.Dockerfile').read_text()
    assert 'ros-jazzy-fastcdr ros-jazzy-fastrtps' in dockerfile
    assert not any(word.startswith('ros-jazzy-') and '=' in word for word in dockerfile.split())

    spec = importlib.util.spec_from_file_location('agc_build_toolchain', docker / 'build-toolchain.py')
    builder = importlib.util.module_from_spec(spec)
    monkeypatch.syspath_prepend(str(ROOT / 'scripts/tools'))
    spec.loader.exec_module(builder)
    monkeypatch.setattr(builder, 'ROOT', tmp_path)
    calls = []
    monkeypatch.setattr(builder, 'run', lambda *args: calls.append(args))
    builder.install_build_dependencies({
        'dds_versions': {'ros_fastrtps': 'not-an-apt-version', 'ros_fastcdr': 'likewise',
                         'host_fmt': lock['libfmt9'], 'host_spdlog': lock['libspdlog1.12']},
        'container': {'genmsg_wheel': 'dummy-requirement'},
    })
    assert calls[0] == ('apt-get', 'install', '-y', '--no-install-recommends',
                        'ros-jazzy-fastrtps', 'ros-jazzy-fastcdr',
                        f'libfmt-dev={lock["libfmt9"]}',
                        f'libspdlog-dev={lock["libspdlog1.12"]}')
