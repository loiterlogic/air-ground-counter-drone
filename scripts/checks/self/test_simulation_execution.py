"""Offline contracts for the launch config and scope shared by the two entrypoints."""
import shlex
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'lib'))
from simulation import LAUNCH_COMMAND, ProcessScope, SimulationConfig, unused_run_dir  # noqa: E402


def test_launch_and_audit_use_one_immutable_config(tmp_path):
    root = str(tmp_path / 'workspace with spaces')
    overrides = [('fidelity_preset', 'eval_headless')]
    original = SimulationConfig.resolve(
        root=root, scene='custom', seed=12, backend='full', headless=True,
        gui_render_backend='auto', arguments=overrides,
        extra=('scene:=dense_scene', 'research_arm:=coop', 'research_arm:=noncoop'),
        launch_backend=False)
    overrides.append(('backend', 'lightweight'))
    final = original.with_run_id('logger-12')
    with pytest.raises(TypeError):
        final.parameters['scene'] = 'other'
    argv = final.argv()
    evidence = final.record()
    params = evidence['launch_params']
    assert argv[:4] == list(LAUNCH_COMMAND)
    assert evidence['launch_argv'] == argv
    assert params == dict(arg.split(':=', 1) for arg in argv[4:])
    assert params['run_id_override'] == 'logger-12'
    assert params['research_arm'] == 'noncoop'
    assert evidence['scene'] == 'dense_scene'
    assert evidence['mode'] == 'headless'
    assert evidence['backend'] == 'full' and 'backend' not in params
    assert evidence['seed'] == 12
    assert 'world_map' not in params
    assert shlex.split(params['gz_args']) == [
        '-s', '-r', '-v', '3', '--headless-rendering',
        root + '/install/agc_sim/share/agc_sim/worlds/agc_world.sdf',
    ]
    assert 'run_id_override' not in original.parameters


@pytest.mark.parametrize('backend', ['owned', 'inherited', 'pgid', 'container'])
def test_scope_creation_and_reap_dispatch(backend):
    argv, env = ['launch'], {'WORKER': '7'}
    identity = {'scope_unit': 'agc-test.scope', 'scope_owner': 'token'}
    owner = {'RUN': 'ours'}
    proc = object()
    orphan_cleanup = Mock(return_value={'survivors': [99]})
    primitives = SimpleNamespace(
        inherited_scope=Mock(return_value=identity if backend == 'inherited' else None),
        prepare_scope=Mock(return_value=(['wrapped'], env, identity, 'scope', 'created') if backend == 'owned'
                           else (argv, env, None, backend, 'fallback')),
        reap_scope=Mock(return_value={'confirmed': True}),
        reap_process_group=Mock(return_value={'confirmed': True}),
    )
    scope = ProcessScope.prepare(primitives, argv, env, worker_id=7, run_id='test')
    primitives.inherited_scope.assert_called_once_with(env)
    if backend == 'inherited':
        primitives.prepare_scope.assert_not_called()
        assert scope.command == argv
    else:
        primitives.prepare_scope.assert_called_once_with(argv, env, worker_id=7, run_id='test')
    receipt = scope.record()
    assert receipt['scope_inherited'] is (backend == 'inherited')
    assert receipt['scope_unit'] == (identity['scope_unit'] if backend in ('owned', 'inherited') else None)
    assert scope.owns_scope is (backend == 'owned')
    reap = scope.reap(proc, 48, owner=owner, orphan_cleanup=orphan_cleanup, sigint_s=8, sigkill_s=4)
    if backend == 'owned':
        assert scope.command == ['wrapped']
        primitives.reap_scope.assert_called_once_with(identity, proc=proc, launch_pgid=48, launch_owner=owner)
        primitives.reap_process_group.assert_not_called()
    else:
        expected_unit = identity['scope_unit'] if backend == 'inherited' else None
        primitives.reap_process_group.assert_called_once_with(
            48, proc=proc, expected=owner, scope_unit=expected_unit, on_tick=None, sigint_s=8, sigkill_s=4)
        primitives.reap_scope.assert_not_called()
    assert reap['confirmed'] is (backend != 'pgid')
    assert orphan_cleanup.call_count == int(backend == 'pgid')


def test_run_directory_rejects_traversal_and_existing_broken_link(tmp_path):
    with pytest.raises(ValueError):
        unused_run_dir(tmp_path, '../escape')
    with pytest.raises(ValueError):
        unused_run_dir(tmp_path, 'run.1', demo=True)
    assert unused_run_dir(tmp_path, 'run.1') == str(tmp_path / 'run.1')
    (tmp_path / 'run.1').symlink_to(tmp_path / 'missing')
    with pytest.raises(FileExistsError):
        unused_run_dir(tmp_path, 'run.1')
