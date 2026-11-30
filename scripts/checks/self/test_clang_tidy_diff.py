import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from scripts.checks import check_clang_tidy_diff as gate
from env_capabilities import require_git_history  # noqa: E402


def write(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content)
    return path


@pytest.fixture
def workspace(tmp_path):
    for args in [('init', '-q'), ('config', 'user.name', 'Fixture'),
                 ('config', 'user.email', 'fixture@example.invalid')]:
        subprocess.run(['git', *args], cwd=tmp_path, check=True)
    package = tmp_path / 'src/agc_example'
    include = package / 'include'
    header = write(include / 'agc_example/core.hpp', '#pragma once\ninline int core() { return 0; }\n')
    write(include / 'agc_example/wrapper.hpp', '#pragma once\n#include "agc_example/core.hpp"\n')
    source = write(package / 'src/main.cpp', '#include "agc_example/wrapper.hpp"\nint main() { return core(); }\n')
    # A non-symlink colcon install may contain an old copy of the changed header.
    overlay = tmp_path / 'install/agc_example/include'
    shutil.copytree(include, overlay)
    shutil.copy(ROOT / '.clang-tidy', tmp_path)
    gate.git(tmp_path, 'add', 'src', '.clang-tidy')
    gate.git(tmp_path, 'commit', '-qm', 'base')
    build = tmp_path / 'build'
    for name, path in [('agc_example', source), ('agc_peer', source)]:
        directory = build / name
        write(directory / 'compile_commands.json', json.dumps([
            {'directory': str(directory), 'file': str(path),
             'arguments': ['c++', '-std=c++17', '-isystem', str(overlay), '-c', str(path)]},
        ]))
    return tmp_path, build, source, header


def test_changed_git_worktree_lines_and_compile_database(workspace):
    require_git_history()
    root, build, source, header = workspace
    header.write_text(header.read_text().replace('0', '1'))
    gate.git(root, 'add', str(header))
    source.write_text('// new\n' + source.read_text())
    added = write(source.with_name('untracked.cpp'), '// one\n// two\n')
    changes = gate.changed_lines(root, 'HEAD')
    assert changes == {header: [[2, 2]], source: [[1, 1]], added: [[1, 2]]}
    rows, includes = gate.compile_entries(root, build)
    assert len(rows) == 2
    assert str(header.parents[1]) in rows[0]['arguments']
    assert gate.select_units(root, changes, rows, includes) == ({source}, {added})
    gate.git(root, 'rm', '-f', str(header))
    assert header not in gate.changed_lines(root, 'HEAD')


@pytest.mark.parametrize('kind', ['header', 'source'])
def test_real_clang_tidy_fails_only_on_changed_line(workspace, kind):
    require_git_history()
    tool = os.environ.get('AGC_TEST_CLANG_TIDY', 'clang-tidy')
    if not shutil.which(tool):
        pytest.skip('clang-tidy not installed')
    root, build, source, header = workspace
    target = header if kind == 'header' else source
    target.write_text(target.read_text() + 'inline int bad(double d) { return d; }\n')
    assert gate.run(root, build, 'HEAD', tool, 30) == 1
    gate.git(root, 'add', str(target))
    gate.git(root, 'commit', '-qm', 'pre-existing warning')
    target.write_text(target.read_text() + '// only this changed line\n')
    assert gate.run(root, build, 'HEAD', tool, 30) == 0
