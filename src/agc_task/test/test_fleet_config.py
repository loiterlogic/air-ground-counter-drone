"""Offline fleet contract and launch/action composition (no running simulator)."""

import importlib.util
import json
from pathlib import Path

import pytest
import yaml

from agc_sim.fleet_observation import observer_spawns
from agc_task import composition as scene


SRC = Path(__file__).resolve().parents[2]
TASK, SIM = SRC / 'agc_task', SRC / 'agc_sim'
EXAMPLE = TASK / 'config' / 'fleet_observation.yaml'
ADMISSION = dict(backend='lightweight', entities='all', command_source='rl',
                 step_mode='realtime', target_motion='static', target_source='gt_adapter',
                 use_sim_time=True)


def _row(name, role='own_uav', backend='px4_uxrce', **values):
    return dict(agent_id=name, role=role, backend=backend, **values)


def test_legacy_identity_and_resource_compatibility():
    specs = scene.legacy_fleet_spec('full')
    rows = {row.spec.agent_id: row for row in scene.allocate_fleet_resources(specs, 42)}
    own, car, target = (rows[name] for name in ('own_uav', 'car', 'target'))
    assert (own.spec.namespace, own.spec.base_frame) == ('/agc/air', 'drone/base_link')
    assert (car.spec.namespace, car.spec.base_frame) == ('/agc/ground', 'car/base_link')
    assert (own.spec.px4_instance, own.spec.uxrce_port, own.gazebo_model, own.px4_dds_namespace) == (
        0, 8888, 'agc_x500_nadir_0', '')
    assert (target.spec.px4_instance, target.spec.uxrce_port, target.gazebo_model, target.px4_dds_namespace) == (
        1, 8889, 'target_uav', 'px4_1')
    legacy_light = scene.legacy_fleet_spec('lightweight')
    assert legacy_light[0].backend == 'inactive'
    assert all(x.spec.uxrce_port is None for x in scene.allocate_fleet_resources(legacy_light, 42))


def test_px4_allocator_is_order_independent_and_reserves_warmup_slot():
    rows = [_row('own_uav'), _row('target', 'target_uav'), _row('wing_b'), _row('wing_a')]
    def allocate(order):
        plan = scene.allocate_fleet_resources(scene.parse_fleet_spec(order), 17, agent0_port=8898,
                                              agent1_port=8899, discovery_port=8900, warmup_enabled=True)
        return {row.spec.agent_id: row for row in plan}

    plan = allocate(rows)
    assert plan == allocate(rows[::-1])
    assert [x.spec.px4_instance for x in plan.values()] == [0, 1, 4, 2]
    assert {x.spec.uxrce_port for x in plan.values()} == {8898, 8899, 8901, 8902}
    assert len({x.gazebo_model for x in plan.values()}) == 4
    assert len({x.px4_workdir for x in plan.values()}) == 4
    assert len({x.px4_dds_namespace for x in plan.values()}) == 4
    assert plan['wing_a'].px4_dds_namespace == 'agc/air/wing_a'
    assert len({x.px4_seed for x in plan.values()}) == 4
    assert len({p for x in plan.values() for p in x.mavlink_udp.values()}) == 28
    assert plan['wing_b'].mavlink_udp['offboard_local'] == 14584


@pytest.mark.parametrize(('override', 'options', 'message'), [
    ({'px4_instance': 1}, {}, 'unavailable PX4 instance'),
    ({'px4_instance': 3}, {}, 'unavailable PX4 instance'),
    ({'px4_instance': 10}, {}, 'unavailable PX4 instance'),
    ({'uxrce_port': 8888}, {}, 'uXRCE UDP port'),
    ({'uxrce_port': 14581}, {}, 'uXRCE UDP port'),
    ({'uxrce_port': 11811}, {'discovery_port': 11811}, 'uXRCE UDP port'),
    ({}, {'agent0_port': 8889}, 'uXRCE UDP port'),
    ({}, {'agent0_port': 1000}, 'UDP port'),
    ({}, {'reserved_models': ('target_uav',)}, 'Gazebo model name'),
])
def test_px4_allocator_rejects_collisions(override, options, message):
    specs = scene.parse_fleet_spec([_row('own_uav'), _row('target', 'target_uav'), _row('wing', **override)])
    with pytest.raises(RuntimeError, match=message):
        scene.allocate_fleet_resources(specs, 0, **options)


@pytest.mark.parametrize('bad', [
    [_row('own'), _row('own')], [_row('/own')], [_row('own', base_frame='base_link')],
    [_row('own', namespace='/agc/air')], [_row('own', sensors='nadir')],
    [_row('own', px4_instance=True)], [_row('own', role='ugv')], [_row('own', typo=1)],
])
def test_vehicle_spec_rejects_invalid_values(bad):
    with pytest.raises(RuntimeError):
        scene.parse_fleet_spec(bad)


@pytest.mark.parametrize('changes', [dict(backend='full'), dict(entities='air'), dict(command_source='train'),
                                    dict(step_mode='lockstep_sync'), dict(target_motion='linear'),
                                    dict(target_source='other'), dict(use_sim_time=False)])
def test_non_observation_runtime_modes_fail_explicitly(changes):
    with pytest.raises(RuntimeError, match='requires lightweight'):
        scene.admit_fleet_observation(scene.load_fleet_spec(EXAMPLE), **{**ADMISSION, **changes})


def test_multi_car_and_three_air_fail_before_launch():
    specs = scene.load_fleet_spec(EXAMPLE)
    with pytest.raises(RuntimeError, match='one ground execution port'):
        scene.admit_fleet_observation((*specs, *_spec('other_car', 'ugv', 'gazebo')), **ADMISSION)
    with pytest.raises(RuntimeError, match='Zenoh'):
        scene.admit_fleet_observation((*specs, *_spec('wing', 'own_uav', 'kinematic_uav')), **ADMISSION)


def _spec(name, role, backend):
    return scene.parse_fleet_spec([_row(name, role, backend)])


@pytest.mark.parametrize('value', [float('nan'), float('inf'), float('-inf'), True, 'not a number'])
def test_fleet_spawn_parser_rejects_bad_components(value):
    with pytest.raises(RuntimeError, match='fleet_spawns.observer.yaw'):
        scene.parse_fleet_spawns([dict(agent_id='observer', x=0, y=0, z=0, yaw=value)])


def test_pose_pairs_check_diagonal_and_vertical_proximity():
    spec = scene.load_fleet_spec(EXAMPLE)
    poses = {'observer': dict(x=-1, y=2, z=2, yaw=0), 'car': dict(x=-9, y=0, z=0, yaw=0),
             'target': dict(x=9, y=0, z=0, yaw=0)}
    assert len(scene.validate_fleet_spawns(spec, poses, {})) == 3
    poses['observer'].update(x=9, y=0, z=30)
    with pytest.raises(RuntimeError, match='observer/target'):
        scene.validate_fleet_spawns(spec, poses, {})
    poses['observer'].update(x=-9, y=0)
    with pytest.raises(RuntimeError, match='car/observer'):
        scene.validate_fleet_spawns(spec, poses, {})


def test_spawn_layout_list_composes_and_hashes_actual_file(tmp_path):
    path = tmp_path / 'layout.yaml'
    layout = yaml.safe_load((TASK / 'config' / 'spawn_layout.yaml').read_text())
    pose = dict(agent_id='observer', x=-11.5, y=1.0, z=0.55, yaw=0.25)
    layout['spawn_layout']['fleet_spawns'] = [pose]
    path.write_text(yaml.safe_dump(layout))
    spec = scene.load_fleet_spec(EXAMPLE)
    loaded = scene.load_spawn_layout(TASK, path=path, world_map='yard', sim_share=SIM)
    assert scene.spawn_layout_sha256(TASK, path) != scene.spawn_layout_sha256(TASK)
    resolved = scene.fleet_layout(loaded, spec)
    assert resolved['own_uav'] == {key: value for key, value in pose.items() if key != 'agent_id'}
    with pytest.raises(RuntimeError, match='unknown agent'):
        scene.fleet_layout(loaded, scene.legacy_fleet_spec('full'))


@pytest.mark.parametrize('bad', ['{}', '[{"model":"not_primary"}]',
                                '[{"model":"agc_observer_x","x":NaN,"y":0,"z":0,"yaw":0}]'])
def test_world_rejects_malformed_wire_values(bad):
    with pytest.raises(RuntimeError):
        observer_spawns(bad)


def _launch_context(monkeypatch, **arguments):
    launch = pytest.importorskip('launch')
    actions = pytest.importorskip('launch.actions')
    pytest.importorskip('launch_ros.actions')
    pytest.importorskip('agc_air.control_launch')
    spec = importlib.util.spec_from_file_location('fleet_main_launch', TASK / 'launch' / 'main.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda pkg: str(SRC / pkg))
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    context = launch.LaunchContext()
    context.launch_configurations.update(arguments)
    for action in module.generate_launch_description().entities:
        if isinstance(action, actions.DeclareLaunchArgument):
            action.execute(context)
    return module, context, actions


def test_observation_launch_threads_same_spawn_to_reset_world_and_manifest(monkeypatch, tmp_path):
    layout = yaml.safe_load((TASK / 'config' / 'spawn_layout.yaml').read_text())
    custom = dict(agent_id='observer', x=-13.876543219, y=1.125432117, z=0.552427183, yaw=0.667431987)
    layout['spawn_layout']['fleet_spawns'] = [custom]
    path = tmp_path / 'spawn_layout.yaml'
    path.write_text(yaml.safe_dump(layout))
    module, ctx, actions = _launch_context(monkeypatch, fleet_spec=str(EXAMPLE), spawn_layout=str(path),
                                          evidence_config_dir=str(tmp_path), world_map='yard',
                                          agc_root=str(tmp_path))
    captured = {}
    monkeypatch.setattr(module, 'air_control_actions', lambda *a, **kw: captured.update(kw) or [])
    stack = module._compose(ctx)
    skeleton = next(x for x in stack if isinstance(x, actions.IncludeLaunchDescription))
    skeleton_arguments = dict(skeleton.launch_arguments)
    assert skeleton_arguments['agc_root'] == str(tmp_path)
    world_wire = observer_spawns(skeleton_arguments['fleet_observer_spawns'])
    assert len(world_wire) == 1
    model = world_wire[0]['model']
    assert model == 'agc_observer_observer'
    assert {axis: world_wire[0][axis] for axis in ('x', 'y', 'z', 'yaw')} == {
        axis: custom[axis] for axis in ('x', 'y', 'z', 'yaw')}
    manifest = json.loads((tmp_path / 'scene_manifest.json').read_text())
    reset = yaml.safe_load((tmp_path / 'params_applied.yaml').read_text())
    p = reset['scenario_reset']['ros__parameters']
    assert (p['own_uav_present'], p['own_uav_x'], p['own_uav_y']) == (
        True, world_wire[0]['x'], world_wire[0]['y'])
    assert reset['task_manager']['ros__parameters']['air_present'] is False
    assert manifest['fleet']['mode'] == 'observation_only'
    assert manifest['fleet']['ground_execution_port'] == '/agc/ground/cmd_vel'
    assert len(manifest['fleet']['pair_clearance_xy']) == 3
    assert '/agc/air/observer/takeoff_controller' in manifest['nodes']
    assert manifest['effective_params']['seed_protocol']['px4_sim_seeds'] == {}
    assert captured['air_backend'] == 'kinematic_uav' and captured['observation_only'] is True
    assert captured['namespace'] == '/agc/air/observer' and captured['base_frame'] == 'observer/base_link'
    assert captured['parameter_overrides']['takeoff_controller'][0]['origin_xyz_m'] == [
        world_wire[0][axis] for axis in ('x', 'y', 'z')]


def test_observer_action_is_gated_without_px4_or_shared_commands(monkeypatch):
    module, ctx, actions = _launch_context(monkeypatch, fleet_spec=str(EXAMPLE))
    resolved = module._resolve(ctx)
    observed = module._fleet_observer_actions(resolved, dict(x=-12.0, y=1.0, z=0.5, yaw=0.3))
    assert [type(action).__name__ for action in observed] == ['RegisterEventHandler', 'ExecuteProcess']
    assert 'entity:agc_world:agc_observer_observer' in [
        ''.join(part.perform(ctx) for part in token) for token in observed[1].cmd]
    helper = module.air_control_actions(
        str(SIM), [], True, air_backend='kinematic_uav', namespace='/agc/air/observer',
        base_frame='observer/base_link', observation_only=True)
    assert [type(action).__name__ for action in helper] == ['ComposableNodeContainer', 'Node']
    components = helper[0]._ComposableNodeContainer__composable_node_descriptions
    assert [components[0].node_name[0].perform(ctx)] == ['takeoff_controller']
    assert len(components) == 1
    assert components[0].node_namespace[0].perform(ctx) == '/agc/air/observer'


def test_launch_rejects_spawns_near_known_map_obstacle(monkeypatch, tmp_path):
    layout = yaml.safe_load((TASK / 'config' / 'spawn_layout.yaml').read_text())
    geom = scene.load_geometry(SIM, 'yard')
    obstacle = next(p for p in geom['obstacles'] if abs(p['x']) < 15 and abs(p['y']) < 15)
    layout['spawn_layout']['fleet_spawns'] = [dict(
        agent_id='observer', x=obstacle['x'], y=obstacle['y'], z=1.0, yaw=0.0)]
    path = tmp_path / 'spawn_layout.yaml'
    path.write_text(yaml.safe_dump(layout))
    module, ctx, _ = _launch_context(monkeypatch, fleet_spec=str(EXAMPLE), spawn_layout=str(path),
                                     world_map='yard')
    with pytest.raises(RuntimeError, match='insufficient clearance'):
        module._compose(ctx)


def test_fleet_uses_explicit_local_discovery_without_selecting_new_middleware(monkeypatch, tmp_path):
    module, ctx, actions = _launch_context(monkeypatch, fleet_spec=str(EXAMPLE),
                                           evidence_config_dir=str(tmp_path))
    monkeypatch.setenv('ROS_DISCOVERY_SERVER', ';127.0.0.1:11831')
    emitted = module._compose(ctx)
    commands = [[ ''.join(part.perform(ctx) for part in token) for token in node.cmd]
                for node in emitted if type(node) is actions.ExecuteProcess]
    assert ['fast-discovery-server', '-i', '1', '-l', '127.0.0.1', '-p', '11831'] in commands
    assert all('MicroXRCEAgent' not in cmd and 'zenoh' not in cmd for cmd in commands)
    manifest = json.loads((tmp_path / 'scene_manifest.json').read_text())
    assert manifest['fleet']['local_discovery_port'] == 11831


def test_no_fleet_argument_keeps_lightweight_without_observer(monkeypatch, tmp_path):
    module, ctx, actions = _launch_context(monkeypatch, evidence_config_dir=str(tmp_path))
    monkeypatch.setattr(module, 'air_control_actions', lambda *a, **kw: pytest.fail('default air activated'))
    stack = module._compose(ctx)
    skeleton = next(x for x in stack if isinstance(x, actions.IncludeLaunchDescription))
    assert 'fleet_observer_spawns' not in dict(skeleton.launch_arguments)
    manifest = json.loads((tmp_path / 'scene_manifest.json').read_text())
    assert manifest['fleet']['mode'] == 'legacy'
    assert manifest['fleet']['vehicles'][0]['active'] is False
