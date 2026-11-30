#!/usr/bin/env python3
"""Build the pinned external tools in the Docker builder, not in the host checkout."""

import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from urllib.parse import urlparse

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts' / 'tools'))
from toolchain_pin_check import (  # noqa: E402
    DDS_PKG, pin_hash, project_path, read_pins, sha256_file,
)


ROOT = Path(__file__).resolve().parents[1]
ROS = Path('/opt/ros/jazzy')
OUTPUT = Path('/out/opt/agc-toolchain')


def run(*args, cwd=None):
    subprocess.run(args, cwd=cwd, check=True)


def output(*args, cwd=None):
    return subprocess.check_output(args, cwd=cwd, text=True).strip()


def install_build_dependencies(pins):
    versions = pins['dds_versions']
    # Let the Jazzy repository resolve rebuild stamps; the source check still
    # validates the upstream DDS versions. Keep Noble fmt/spdlog dev and runtime
    # libraries on the same versions (the dev packages depend on them exactly).
    packages = [DDS_PKG[key] for key in ('ros_fastrtps', 'ros_fastcdr')]
    packages.extend(f'{DDS_PKG[key]}={versions[key]}' for key in ('host_fmt', 'host_spdlog'))
    run('apt-get', 'install', '-y', '--no-install-recommends', *packages)
    requirement = ROOT / 'genmsg.requirements.txt'
    requirement.write_text(pins['container']['genmsg_wheel'] + '\n', encoding='utf-8')
    run(sys.executable, '-m', 'pip', 'install', '--no-cache-dir', '--no-deps', '--require-hashes',
        '--only-binary=:all:', '--target', '/opt/agc-build-python', '-r', requirement)


def checkout(pins):
    sources = {}
    for repo in pins['git_repos']:
        dest = project_path(ROOT, repo['path'])
        remote = repo.get('container_remote', repo['remote'])
        if urlparse(remote).scheme != 'https':
            raise ValueError(f"expected HTTPS remote for {repo['id']}")
        tag_ref = f"refs/tags/{repo['tag']}"
        run('git', 'check-ref-format', tag_ref)
        if not re.fullmatch(r'[a-f0-9]{40}', repo['head']):
            raise ValueError(f"expected a full commit SHA for {repo['id']}")
        # Fetch the pinned tag explicitly, not a branch with a matching name.
        dest.mkdir(parents=True)
        run('git', 'init', '--quiet', cwd=dest)
        run('git', 'remote', 'add', 'origin', remote, cwd=dest)
        run('git', 'fetch', '--depth=1', 'origin', f'{tag_ref}:{tag_ref}', cwd=dest)
        if output('git', 'rev-parse', f'{tag_ref}^{{commit}}', cwd=dest) != repo['head']:
            raise ValueError(f"tag {repo['tag']} does not resolve to the pinned commit")
        run('git', 'checkout', '--quiet', '--detach', repo['head'], cwd=dest)
        submodules = repo.get('submodules') or {}
        if submodules:
            for path, sha in submodules.items():
                project_path(dest, path)
                tree_entry = output('git', 'ls-tree', 'HEAD', '--', path, cwd=dest)
                if tree_entry != f'160000 commit {sha}\t{path}':
                    raise ValueError(f'gitlink is not pinned: {path}')
            # The mavlink submodule itself has a gitlink for pymavlink; never track remote heads.
            run('git', 'submodule', 'update', '--init', '--recursive', '--', *submodules, cwd=dest)
        sources[repo['id']] = dest

    for patch in pins['local_patches']:
        path = project_path(ROOT, patch['path'])
        if sha256_file(path) != patch['sha256']:
            raise ValueError(f'patch sha256 mismatch: {path}')
        run('git', 'apply', '--check', path, cwd=sources[patch['repo']])
        run('git', 'apply', path, cwd=sources[patch['repo']])
    return sources


def build(pins, sources):
    jobs = os.environ.get('AGC_TOOLCHAIN_BUILD_JOBS', '2')
    if not re.fullmatch(r'[1-9][0-9]*', jobs):
        raise ValueError('AGC_TOOLCHAIN_BUILD_JOBS must be a positive integer')
    px4_opts = pins['build_options']['px4']
    px4 = sources['px4']
    run('make', '--no-print-directory', f'j={jobs}', f'PYTHON_EXECUTABLE={sys.executable}',
        f"PX4_CMAKE_BUILD_TYPE={px4_opts['cmake_build_type']}", px4_opts['config'], cwd=px4)
    px4_build = project_path(px4, px4_opts['build_dir'])
    if 'libgz-transport13.so' not in output('readelf', '-d', px4_build / 'bin' / 'px4'):
        raise ValueError('SITL binary was built without the Gazebo Harmonic bridge')

    agent = sources['uxrce_agent']
    agent_opts = pins['build_options']['uxrce_agent']
    agent_build = project_path(agent, agent_opts['build_dir'])
    shim = project_path(ROOT, agent_opts['container_forced_include'])
    flags = f'-I{ROS}/include/fastrtps -I{ROS}/include/fastcdr -I{agent}/include -include {shim}'
    run('cmake', '-S', agent, '-B', agent_build, '-G', 'Ninja',
        *(f'-D{value}' for value in agent_opts['definitions'].split(', ')),
        '-DUAGENT_SUPERBUILD=OFF', f'-DCMAKE_PREFIX_PATH={ROS}', f'-DCMAKE_CXX_FLAGS={flags}',
        '-DCMAKE_BUILD_WITH_INSTALL_RPATH=ON', f'-DCMAKE_INSTALL_RPATH=$ORIGIN;{ROS}/lib')
    run('cmake', '--build', agent_build, '--target', 'MicroXRCEAgent', '--parallel', jobs)
    return px4_build, agent_build


def stage_outputs(sources, px4_build, agent_build, source_report):
    dest = OUTPUT / px4_build.relative_to(ROOT / 'toolchain')
    for directory in ('bin', 'etc'):
        shutil.copytree(px4_build / directory, dest / directory, symlinks=True)
    # These are generated at first boot unless the clean builder produced them itself.
    for name in ('parameters.bson', 'parameters_backup.bson'):
        if (px4_build / name).is_file():
            shutil.copy2(px4_build / name, dest / name)
    for directory in ('models', 'worlds'):
        path = sources['px4'] / 'Tools' / 'simulation' / 'gz' / directory
        shutil.copytree(path, OUTPUT / path.relative_to(ROOT / 'toolchain'), symlinks=True)

    agent = OUTPUT / agent_build.relative_to(ROOT / 'toolchain')
    agent.mkdir(parents=True)
    for name in ('MicroXRCEAgent', 'libmicroxrcedds_agent.so', *sorted(
            path.name for path in agent_build.glob('libmicroxrcedds_agent.so.*'))):
        shutil.copy2(agent_build / name, agent / name, follow_symlinks=False)
    if not (agent / 'libmicroxrcedds_agent.so').is_file():
        raise ValueError('missing agent shared library')
    legacy = OUTPUT / 'bin'
    legacy.mkdir()
    (legacy / 'MicroXRCEAgent').symlink_to(Path('..') / agent.relative_to(OUTPUT) / 'MicroXRCEAgent')

    licenses = OUTPUT / 'licenses'
    licenses.mkdir()
    for name, path in {
        'PX4.txt': sources['px4'] / 'LICENSE',
        'PX4-gazebo-models.txt': sources['px4'] / 'Tools/simulation/gz/LICENSE',
        'Micro-XRCE-DDS-Agent.txt': sources['uxrce_agent'] / 'LICENSE',
    }.items():
        shutil.copy2(path, licenses / name)

    binaries = [dest / 'bin' / 'px4', agent / 'MicroXRCEAgent', *sorted(
        path for path in agent.glob('libmicroxrcedds_agent.so.*') if not path.is_symlink())]
    for binary in binaries:
        links = output('ldd', binary)
        if 'not found' in links:
            raise ValueError(f'unresolved libraries for {binary}:\n{links}')
    for path in OUTPUT.rglob('*'):
        if path.is_symlink() and (not path.resolve().is_relative_to(OUTPUT) or not path.exists()):
            raise ValueError(f'not a self-contained runtime symlink: {path}')
    manifest = {
        'schema': 1,
        'pin_hash': pin_hash(ROOT),
        'source_checks': source_report,
        'artifacts': {str(path.relative_to(OUTPUT)): sha256_file(path) for path in binaries},
        'packages': output('bash', ROOT / 'docker/dpkg-inventory.sh').splitlines(),
        'compiler': output('c++', '--version').splitlines()[0],
    }
    (OUTPUT / 'build-manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    if int(output('du', '-sb', OUTPUT).split()[0]) > 1_500_000_000:
        raise ValueError('toolchain payload exceeds 1.5 GB (uncompressed)')


def recipe_hash(root):
    inputs = ('docker/toolchain.Dockerfile', 'docker/toolchain.Dockerfile.dockerignore',
              'docker/build-toolchain.py', 'docker/dpkg-inventory.sh',
              'scripts/tools/toolchain_pin_check.py')
    records = [pin_hash(root), *(sha256_file(root / path) for path in inputs)]
    return hashlib.sha256('\n'.join(records).encode('ascii')).hexdigest()


def main():
    if sys.argv[1:] == ['recipe-hash']:
        print(recipe_hash(ROOT))
        return
    pins = read_pins(ROOT)
    if sys.argv[1:] == ['install-deps']:
        install_build_dependencies(pins)
        return
    if sys.argv[1:]:
        raise SystemExit('usage: build-toolchain.py [install-deps|recipe-hash]')
    sources = checkout(pins)
    checker = ROOT / 'scripts' / 'tools' / 'toolchain_pin_check.py'
    report = ROOT / 'source-check.json'
    run(sys.executable, checker, '--mode', 'source', '--root', ROOT, '--out', report)
    stage_outputs(sources, *build(pins, sources), json.loads(report.read_text(encoding='utf-8')))


if __name__ == '__main__':
    main()
