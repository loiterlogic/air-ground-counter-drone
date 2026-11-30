"""工具链源码、补丁、镜像 tag、宿主及 runtime 核查测试。

所有夹具在临时目录构造，不触碰活动 PX4 外部树。
"""
import hashlib
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

spec = importlib.util.spec_from_file_location(
    'pin_check', Path(__file__).parents[2] / 'tools' / 'toolchain_pin_check.py')
pin_check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pin_check)


def _run(cmd, cwd=None):
    return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _fixture(tmp_path):
    repo = tmp_path / 'repo'
    (repo / 'src').mkdir(parents=True)
    _run(['git', 'init', '-q'], cwd=repo)
    _run(['git', 'config', 'user.email', 'test@example.invalid'], cwd=repo)
    _run(['git', 'config', 'user.name', 'test'], cwd=repo)
    source = repo / 'src' / 'a.cpp'
    source.write_text('baseline\n')
    _run(['git', 'add', '.'], cwd=repo)
    _run(['git', 'commit', '-qm', 'base'], cwd=repo)

    source.write_text('patched\n')
    diff = _run(['git', 'diff'], cwd=repo).stdout
    (tmp_path / 'patches').mkdir()
    patch = tmp_path / 'patches' / 'p.patch'
    patch.write_text(diff)
    _run(['git', 'checkout', '--', 'src/a.cpp'], cwd=repo)
    _run(['git', 'apply', str(patch)], cwd=repo)
    return repo, source, patch


def _pins(source, patch):
    return {
        'schema': 1,
        'git_repos': [{'id': 'r', 'path': 'repo'}],
        'local_patches': [{
            'id': 'p1',
            'repo': 'r',
            'path': 'patches/p.patch',
            'sha256': _sha(patch),
            'source_files': {'src/a.cpp': _sha(source)},
        }],
    }


def _statuses(tmp_path, pins):
    checks = []
    pin_check.check_local_patches(pins, checks, str(tmp_path))
    return {c['check']: c['status'] for c in checks}


def test_local_patch_valid(tmp_path):
    repo, source, patch = _fixture(tmp_path)
    statuses = _statuses(tmp_path, _pins(source, patch))
    assert statuses['patch:p1:sha256'] == 'PASS'
    assert statuses['patch:p1:source:src/a.cpp'] == 'PASS'
    assert statuses['patch:p1:applies_to_baseline'] == 'PASS'
    assert statuses['patch:p1:worktree_equals_baseline_plus_patch'] == 'PASS'
    assert statuses['patch:p1:extra_dirty'] == 'PASS'


def test_tampered_patch_fails_hash(tmp_path):
    repo, source, patch = _fixture(tmp_path)
    pins = _pins(source, patch)
    patch.write_text(patch.read_text() + '\n# tampered\n')
    statuses = _statuses(tmp_path, pins)
    assert statuses['patch:p1:sha256'] == 'FAIL'


def test_tampered_source_fails_content_and_reverse_apply(tmp_path):
    repo, source, patch = _fixture(tmp_path)
    pins = _pins(source, patch)
    source.write_text('patched plus extra\n')
    statuses = _statuses(tmp_path, pins)
    assert statuses['patch:p1:source:src/a.cpp'] == 'FAIL'
    assert statuses['patch:p1:worktree_equals_baseline_plus_patch'] == 'FAIL'


def test_extra_untracked_file_fails_dirty(tmp_path):
    repo, source, patch = _fixture(tmp_path)
    pins = _pins(source, patch)
    (repo / 'extra.txt').write_text('unregistered\n')
    statuses = _statuses(tmp_path, pins)
    assert statuses['patch:p1:extra_dirty'] == 'FAIL'


def test_unapplied_source_fails(tmp_path):
    repo, source, patch = _fixture(tmp_path)
    pins = _pins(source, patch)
    _run(['git', 'checkout', '--', 'src/a.cpp'], cwd=repo)
    statuses = _statuses(tmp_path, pins)
    assert statuses['patch:p1:source:src/a.cpp'] == 'FAIL'
    assert statuses['patch:p1:worktree_equals_baseline_plus_patch'] == 'FAIL'


def test_missing_patch_fails(tmp_path):
    repo, source, patch = _fixture(tmp_path)
    pins = _pins(source, patch)
    patch.unlink()
    statuses = _statuses(tmp_path, pins)
    assert statuses['patch:p1:sha256'] == 'FAIL'


@pytest.mark.parametrize('name', ['extra -> src/a.cpp', 'quote" and newline\n'])
def test_extra_untracked_path_cannot_alias_patched_path(tmp_path, name):
    repo, source, patch = _fixture(tmp_path)
    extra = repo / name
    extra.parent.mkdir(parents=True, exist_ok=True)
    extra.write_text('unregistered\n')
    assert _statuses(tmp_path, _pins(source, patch))['patch:p1:extra_dirty'] == 'FAIL'


def test_staged_patch_cannot_change_baseline(tmp_path):
    repo, source, patch = _fixture(tmp_path)
    _run(['git', 'add', 'src/a.cpp'], cwd=repo).check_returncode()
    statuses = _statuses(tmp_path, _pins(source, patch))
    assert statuses['patch:p1:applies_to_baseline'] == 'FAIL'
    assert statuses['patch:p1:extra_dirty'] == 'FAIL'


@pytest.fixture
def modes_fixture(tmp_path):
    repo, source, patch = _fixture(tmp_path)
    _run(['git', 'tag', 'v1'], cwd=repo).check_returncode()
    pins = _pins(source, patch)
    pins['git_repos'][0].update(head=_run(['git', 'rev-parse', 'HEAD'], cwd=repo).stdout.strip(),
                                tag='v1')
    agent = tmp_path / 'agent'
    agent.mkdir()
    _run(['git', 'init', '-q'], cwd=agent).check_returncode()
    _run(['git', '-c', 'user.email=test@example.invalid', '-c', 'user.name=test',
          'commit', '--allow-empty', '-qm', 'agent'], cwd=agent).check_returncode()
    _run(['git', '-c', 'user.email=test@example.invalid', '-c', 'user.name=test',
          'tag', '-a', 'v2', '-m', 'test tag'], cwd=agent).check_returncode()
    pins['git_repos'].append({'id': 'agent', 'path': 'agent', 'tag': 'v2',
                             'head': _run(['git', 'rev-parse', 'HEAD'], cwd=agent).stdout.strip()})
    head = tmp_path / 'compat.hpp'
    head.write_text('build input\n')
    pins['source_artifacts'] = [{'path': 'compat.hpp', 'sha256': _sha(head)}]
    pins['artifacts'] = [{'path': 'repo/old-binary', 'sha256': '0' * 64}]
    pins['dds_versions'] = {key: '1.2.3' for key in pin_check.DDS_PKG}
    pins['dds_versions']['sysroot_fmt'] = '1.2.3'
    readme = tmp_path / pin_check.README_REL
    readme.parent.mkdir()
    readme.write_text('outside the pin block\n```yaml\n' +
                      yaml.safe_dump({'agc_toolchain_pins': pins}) + '```\n')
    return repo, agent, readme, pins


def _main(tmp_path, monkeypatch, capsys, *args):
    monkeypatch.setattr(sys, 'argv', ['pin_check', '--root', str(tmp_path), *args])
    rc = pin_check.main()
    return rc, capsys.readouterr()


def test_source_mode_excludes_host_artifacts_and_full_is_default(tmp_path, modes_fixture,
                                                                monkeypatch, capsys):
    monkeypatch.setattr(pin_check, '_dpkg_version', lambda _: '1.2.3')
    source_rc, source = _main(tmp_path, monkeypatch, capsys, '--mode', 'source')
    full_rc, full = _main(tmp_path, monkeypatch, capsys)
    assert source_rc == 0 and json.loads(source.out)['summary']['skip'] == 0
    assert full_rc == 1
    failed = {c['check'] for c in json.loads(full.out)['checks'] if c['status'] == 'FAIL'}
    assert failed == {'artifact:repo/old-binary', 'dds:sysroot_fmt', 'localdeps_debs'}


def test_source_rejects_bad_header_dirty_agent_and_missing_dds(tmp_path, modes_fixture,
                                                              monkeypatch, capsys):
    _, agent, _, _ = modes_fixture
    (agent / 'untracked.cpp').write_text('unexpected\n')
    (tmp_path / 'compat.hpp').write_text('tampered\n')
    monkeypatch.setattr(pin_check, '_dpkg_version', lambda pkg: '1.2.30-next'
                        if pkg == 'ros-jazzy-fastcdr' else None)
    rc, output = _main(tmp_path, monkeypatch, capsys, '--mode', 'source')
    assert rc == 1
    failed = {c['check']: c['reason'] for c in json.loads(output.out)['checks'] if c['status'] == 'FAIL'}
    assert failed['artifact:compat.hpp'] == 'sha256_mismatch'
    assert failed['git:agent:content'] == 'unregistered_changes'
    assert failed['dds:host_fmt'] == 'package_not_installed'
    assert failed['dds:ros_fastcdr'] == 'version_mismatch'


def test_source_checks_initialized_submodule_sha_and_cleanliness(tmp_path, modes_fixture):
    repo, agent, _, pins = modes_fixture
    branch = ['-c', 'user.email=test@example.invalid', '-c', 'user.name=test']
    _run(['git', '-c', 'protocol.file.allow=always', 'submodule', 'add', str(agent), 'module'],
         cwd=repo).check_returncode()
    _run(['git', *branch, 'commit', '-qm', 'submodule'], cwd=repo).check_returncode()
    _run(['git', 'tag', '-f', 'v1'], cwd=repo).check_returncode()
    pins['git_repos'][0]['head'] = _run(['git', 'rev-parse', 'HEAD'], cwd=repo).stdout.strip()
    pins['git_repos'][0]['submodules'] = {'module': pins['git_repos'][1]['head']}

    def submodule_results():
        checks = []
        pin_check.check_git_repos(pins, checks, tmp_path, strict=True)
        return {check['check']: check for check in checks}

    assert submodule_results()['submodule:module']['status'] == 'PASS'
    (repo / 'module' / 'dirty').write_text('unregistered\n')
    assert submodule_results()['submodule:module:content']['reason'] == 'submodule_dirty'
    _run(['git', 'submodule', 'deinit', '-f', '--', 'module'], cwd=repo).check_returncode()
    assert submodule_results()['submodule:module']['reason'] == 'not_initialized'


def test_pin_hash_inputs_and_path_escape(tmp_path, modes_fixture, monkeypatch, capsys):
    _, _, readme, _ = modes_fixture
    rc, output = _main(tmp_path, monkeypatch, capsys, '--pin-hash')
    digest = output.out.strip()
    assert rc == 0 and len(digest) == 64 and int(digest, 16) > 0
    readme.write_text(readme.read_text() + '\nnot a pin\n')
    (tmp_path / 'business.cpp').write_text('outside the toolchain\n')
    assert pin_check.pin_hash(tmp_path) == digest
    (tmp_path / 'compat.hpp').write_text('patched header\n')
    assert pin_check.pin_hash(tmp_path) != digest
    readme.write_text(readme.read_text().replace('compat.hpp', '../escape.hpp'))
    rc, output = _main(tmp_path, monkeypatch, capsys, '--pin-hash')
    assert rc == 1 and not output.out and '非法' in output.err
    outside = tmp_path.parent / f'{tmp_path.name}.outside'
    (tmp_path / 'escape.hpp').symlink_to(outside)
    with pytest.raises(ValueError, match='越过项目根'):
        pin_check.project_path(tmp_path, 'escape.hpp')


def test_runtime_inventory_hash_mismatch_fails_from_another_directory(tmp_path):
    script = Path(pin_check.__file__).resolve()
    (tmp_path / 'docker').mkdir()
    (tmp_path / 'docker' / 'runtime-apt.lock').write_text('nonexistent-agc-fixture=1\n')
    command = [sys.executable, str(script), '--root', str(tmp_path), '--runtime-only',
               '--expect-python-sha256', '0' * 64]
    result = _run(command, cwd=tmp_path.parent)
    assert result.returncode == 1, result.stderr
    report = json.loads(result.stdout)
    assert report['summary']['fail'] == 2
    assert len(report['runtime_fingerprint']['python']) == 64
