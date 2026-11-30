"""Offline tests for the Git, selection, and execution boundaries of the fast loop."""
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from scripts.checks import check_sanitizers as san  # noqa: E402
from scripts.run import run_affected as fast, run_smoke as smoke  # noqa: E402


def git(root, *args):
    return subprocess.run(['git', '-C', str(root), *args], check=True, capture_output=True).stdout


def test_changed_paths_includes_index_worktree_untracked_and_both_rename_ends(tmp_path):
    git(tmp_path, 'init', '-q')
    (tmp_path / '.gitignore').write_text('ignore.me\n')
    for name in ('old file.cpp', 'staged.cpp', 'deleted.hpp'):
        (tmp_path / name).write_text('base\n')
    git(tmp_path, 'add', '.')
    git(tmp_path, '-c', 'user.name=Test', '-c', 'user.email=test@example.invalid',
        '-c', 'commit.gpgsign=false', 'commit', '-qm', 'base')
    git(tmp_path, 'branch', 'base')
    git(tmp_path, 'mv', 'old file.cpp', 'new file.cpp')
    staged = tmp_path / 'staged.cpp'
    staged.write_text('different\n')
    git(tmp_path, 'add', staged.name)
    staged.write_text('base\n')  # git diff HEAD alone would miss the staged change
    (tmp_path / 'deleted.hpp').unlink()
    (tmp_path / 'untracked\nfile.hpp').touch()
    (tmp_path / 'ignore.me').touch()
    assert fast.changed_paths(tmp_path, 'base') == {
        'old file.cpp', 'new file.cpp', 'staged.cpp', 'deleted.hpp', 'untracked\nfile.hpp',
    }
    with pytest.raises(RuntimeError, match='git rev-parse'):
        fast.changed_paths(tmp_path, 'unknown-base')


def test_failures_are_not_empty_success(monkeypatch):
    def bad_diff(*args):
        raise RuntimeError('bad diff')
    for module, args in ((fast, ['--dry-run']), (smoke, ['--fast']), (san, ['--affected'])):
        monkeypatch.setattr(module, 'changed_paths', bad_diff)
        assert module.main(args) == 2


def test_mapping_and_conservative_smoke_fallback():
    workspace = {'agc_control': 'src/agc_control', 'agc_task': 'src/agc_task'}
    assert fast.affected_seeds({'src/agc_control/include/a.hpp', 'docs/note.md'}, workspace) == {'agc_control'}
    for path in ('src/deleted_pkg/include/a.hpp', 'run_demo.sh', 'cmake/changed.mixin',
                 'scripts/checks/self/test_new.py'):
        assert fast.affected_seeds({path}, workspace) is None
        assert smoke.fast_groups({path}) == smoke.GROUPS
    ui = smoke.fast_groups({'workbench_ui/index.html'})
    assert [group[0] for group in ui] == ['offline']
    assert len(ui[0][2][0]) > 4  # explicit asset test paths, not the offline directory
    native = {g[0] for g in smoke.fast_groups({'src/agc_sim/src/changed.cpp'})}
    assert {'entry', 'deps', 'config', 'offline', 'dds', 'buildtype'} <= native
    assert 'toolchain' not in native


def test_evidence_only_adds_evidence_and_docs_only_does_not_execute(monkeypatch):
    calls = []
    monkeypatch.setattr(smoke, 'run_group', lambda name, *_: (calls.append(name) is None, 0, ''))
    assert smoke.main(['--with-evidence']) == 0
    assert calls == [g[0] for g in smoke.GROUPS] + ['evidence']
    calls.clear()
    monkeypatch.setattr(smoke, 'changed_paths', lambda *_: {'docs/safe.md'})
    assert smoke.main(['--fast']) == 0 and not calls


@pytest.mark.skipif(not shutil.which('colcon'), reason='colcon unavailable')
def test_actual_colcon_graph_selects_downstream_and_sanitizer_intersection():
    workspace = fast.workspace_packages(ROOT)
    assert fast.package_closure(ROOT, '--packages-above', {'agc_task'}) == {'agc_task'}
    paths = {'src/agc_control/include/changed.hpp'}
    seeds = fast.affected_seeds(paths, workspace)
    affected = fast.package_closure(ROOT, '--packages-above', seeds)
    assert set(fast.CORE_CPP_PACKAGES) <= affected
    assert 'agc_msgs' not in affected  # upstream, not downstream
    assert san.sanitizer_packages(ROOT, paths, ['agc_air', 'agc_sim']) == {'agc_air', 'agc_sim'}


def test_mixins_preserve_generator_and_fallback(tmp_path, monkeypatch):
    tools = {'ninja', 'ccache', 'mold', 'ld.lld'}
    monkeypatch.setattr(fast.shutil, 'which', lambda name: name if name in tools else None)
    assert fast.fast_mixins(tmp_path, ['agc_air'])[0] == ['fast-ninja', 'linker-mold']
    cache = tmp_path / 'agc_air/CMakeCache.txt'
    cache.parent.mkdir()
    cache.write_text('CMAKE_GENERATOR:INTERNAL=Unix Makefiles\n')
    tools.remove('mold')
    assert fast.fast_mixins(tmp_path, ['agc_air'])[0] == ['linker-lld']
    tools.clear()
    assert fast.fast_mixins(tmp_path, ['agc_air'])[0] == []


def test_sanitizer_missing_upstream_is_bootstrapped_and_warning_stops_run(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(san, 'missing_upstream', lambda *_: {'agc_msgs'})
    monkeypatch.setattr(san, 'package_closure', lambda *args: args[-1])
    monkeypatch.setattr(san, 'fast_mixins', lambda *_: (['fast-ninja'], []))
    monkeypatch.setattr(san, 'ros_command', lambda cmd, *_: cmd)
    monkeypatch.setattr(san, 'sanitizer_env', lambda *_, **__: {})

    def fake_run(cmd, **_):
        calls.append(cmd)
        warning = '' if len(calls) == 1 else (
            f'{tmp_path}/src/agc_sim/src/a.cpp:3:1: warning: declaration shadows [-Wshadow]'
        )
        return subprocess.CompletedProcess(cmd, 0, '', warning)

    monkeypatch.setattr(san.subprocess, 'run', fake_run)
    report = san.run_mode('asan-ubsan', ['agc_sim'], root=tmp_path)
    assert not report['pass'] and report['warning_gate_failed']
    assert len(calls) == 2
    assert calls[0][calls[0].index('--packages-up-to') + 1] == 'agc_msgs'
    assert calls[1][calls[1].index('--packages-select') + 1] == 'agc_sim'
    assert 'fast-ninja' in calls[0] and 'asan-ubsan' in calls[1]
    assert all(str(tmp_path / 'build_san/asan-ubsan') in cmd for cmd in calls)


def test_cpp_unit_rejects_missing_artifacts_without_creating_output(tmp_path):
    assert fast.run_existing_gtests(tmp_path / 'build', tmp_path / 'install/setup.bash', ['agc_air']) == 2
    assert not list(tmp_path.iterdir())
