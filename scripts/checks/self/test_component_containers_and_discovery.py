#!/usr/bin/env python3
"""Integration & structural tests for component containers, fault isolation, and Discovery Server."""

from __future__ import annotations

from contextlib import ExitStack, contextmanager
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'demo'))
sys.path.insert(0, str(ROOT / 'scripts' / 'checks' / 'self'))

import dds_transport  # noqa: E402
import test_viz_registration as viz_reg  # noqa: E402


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        return int(s.getsockname()[1])


@pytest.fixture
def component_env(tmp_path, monkeypatch):
    env = dict(os.environ)
    dds_transport.apply(env, policy='auto', tmpdir=str(tmp_path))
    # Keep the loader and container together but away from domain 0 and other runs.
    # DDS settings are process-global for the loader; restore them at teardown.
    env['ROS_DOMAIN_ID'] = str(10 + secrets.randbelow(90))
    for key in (*dds_transport.MANAGED_ENV_KEYS, 'ROS_DOMAIN_ID'):
        if key in env:
            monkeypatch.setenv(key, env[key])
        else:
            monkeypatch.delenv(key, raising=False)
    return env


def _stop_process(proc):
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5)


@contextmanager
def _component_container(executable, name, log, env):
    from ros2run.api import get_executable_path

    # Own the actual process: terminating `ros2 run` leaves its child alive.
    path = get_executable_path(package_name='rclcpp_components', executable_name=executable)
    assert path, f'rclcpp_components executable not found: {executable}'
    with log.open('w') as fh:
        proc = subprocess.Popen([path, '--ros-args', '-r', f'__node:={name}'],
                                stdout=fh, stderr=subprocess.STDOUT, env=env)
        try:
            yield proc
        finally:
            _stop_process(proc)


def test_main_launch_component_topology_and_safety_isolation():
    """Verify container grouping, intra-process flags, default prewarm retirement, and safety isolation."""
    actions, ctx = viz_reg.emitted_actions('full', 'false')
    walked = list(viz_reg._walk(actions))

    air_containers = [
        a for a in walked
        if type(a).__name__ == 'ComposableNodeContainer'
        and getattr(a, '_Node__node_name', None) is not None
        and 'agc_air_container' in str(getattr(a, '_Node__node_name'))
    ]
    assert len(air_containers) == 1
    air_c = air_containers[0]
    exe = getattr(air_c, '_Node__node_executable')
    exe_s = exe.perform(ctx) if hasattr(exe, 'perform') else str(exe)
    assert exe_s == 'component_container', 'air container must stay single-threaded'

    air_descs = getattr(air_c, '_ComposableNodeContainer__composable_node_descriptions')
    air_names = {str(getattr(d, '_ComposableNode__node_name')[0].perform(ctx)) for d in air_descs}
    assert air_names == {
        'px4_adapter', 'takeoff_controller', 'trajectory_tracker', 'standoff_follower',
    }
    for desc in air_descs:
        extra = getattr(desc, 'extra_arguments', None) or []
        has_intra = False
        for item in extra:
            if isinstance(item, dict):
                for k, v in item.items():
                    ks = ''.join(p.perform(ctx) for p in k) if isinstance(k, (list, tuple)) else str(k)
                    if ks == 'use_intra_process_comms' and v is True:
                        has_intra = True
        assert has_intra, extra

    # Fault isolation: task_manager and run_logger stay standalone processes (not in any container).
    standalone_exes = set()
    for a in walked:
        if type(a).__name__ == 'Node':
            nexe = getattr(a, '_Node__node_executable', None)
            if nexe is not None:
                standalone_exes.add(nexe.perform(ctx) if hasattr(nexe, 'perform') else str(nexe))
    assert {'task_manager', 'run_logger'}.issubset(standalone_exes)

    # ground_bringup keeps ground_drive_relay and ground_safety_filter as standalone Node processes.
    ground_launch = (ROOT / 'src/agc_ground/launch/ground_bringup.launch.py').read_text(encoding='utf-8')
    assert 'ComposableNodeContainer' not in ground_launch
    assert "executable='ground_drive_relay'" in ground_launch
    assert "executable='ground_safety_filter'" in ground_launch

    # air_lifecycle_prewarm is retired by default (not emitted in default full launch).
    def _proc_cmd_str(a) -> str:
        cmd = getattr(a, 'cmd', None) or []
        parts = []
        for token in cmd:
            if isinstance(token, list):
                parts.append(''.join(t.perform(ctx) if hasattr(t, 'perform') else str(t) for t in token))
            else:
                parts.append(token.perform(ctx) if hasattr(token, 'perform') else str(token))
        return ' '.join(parts)

    proc_cmds = [_proc_cmd_str(a) for a in walked if type(a).__name__ == 'ExecuteProcess']
    assert not any('air_lifecycle_prewarm' in c for c in proc_cmds), proc_cmds

    # perception_bringup receives target_container:=agc_perception_container.
    includes = [a for a in walked if type(a).__name__ == 'IncludeLaunchDescription']
    arg_maps = []
    for inc in includes:
        arg_maps.append({
            (''.join(x.perform(ctx) for x in k) if isinstance(k, list) else str(k)):
            (''.join(x.perform(ctx) for x in v) if isinstance(v, list) else str(v))
            for k, v in (inc.launch_arguments or [])
        })
    assert any(m.get('target_container') == 'agc_perception_container' for m in arg_maps), arg_maps


@pytest.mark.parametrize(('overrides', 'expected'), [
    ({}, 'shared'),
    ({'split_control_bridge': 'true'}, 'split'),
    ({'isolate_gz_bridge': 'true'}, 'standalone'),
])
def test_bridge_and_odom_fault_domains(overrides, expected, tmp_path):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
    from launch.events import Shutdown
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    from launch_ros.utilities import evaluate_parameters
    import json
    import yaml

    actions, main_context = viz_reg.emitted_actions(
        'full', 'false', {**overrides, 'evidence_config_dir': str(tmp_path)})
    manifest = json.loads((tmp_path / 'scene_manifest.json').read_text())
    assert manifest['runtime']['bridge_topology'] == {
        'shared': 'shared_perception', 'split': 'split_control', 'standalone': 'standalone',
    }[expected]
    if expected == 'split':
        assert manifest['fidelity']['acceptance_tier'] == 'non_acceptance'

    def wire(container_arg, function_name):
        for action in viz_reg._walk(actions):
            if not isinstance(action, IncludeLaunchDescription):
                continue
            kwargs = dict(action.launch_arguments)
            if container_arg in kwargs:
                break
        else:
            pytest.fail(f'main launch does not wire {container_arg}')
        context = LaunchContext()
        description = action.launch_description_source.get_launch_description(context)
        context.launch_configurations.update({
            arg.name: viz_reg._flatten(arg.default_value) for arg in description.entities
            if isinstance(arg, DeclareLaunchArgument)
        })
        for key, value in kwargs.items():
            context.launch_configurations[key] = perform_substitutions(
                main_context, normalize_to_list_of_substitutions(value))
        opaque = next(a for a in description.entities if isinstance(a, OpaqueFunction)
                      and a._OpaqueFunction__function.__name__ == function_name)
        return context, opaque.execute(context)

    world_ctx, bridges = wire('perception_container_name', '_wire_topic_bridges')
    perc_ctx, loaders = wire('target_container', '_wire_perception_container')
    odom = {'gt_bypass', 'ground_odom_adapter'}
    perception = {'gt_adapter', 'map_adapter', 'nadir_projection'}

    def names(descriptions):
        return {perform_substitutions(perc_ctx, d.node_name) for d in descriptions}

    def components(container):
        return container._ComposableNodeContainer__composable_node_descriptions

    if expected == 'standalone':
        assert [type(a).__name__ for a in bridges] == ['Node']
        assert names(components(loaders[0])) == odom | perception
        return

    def bridge_config(container):
        (bridge,) = components(container)
        assert evaluate_parameters(world_ctx, bridge.extra_arguments) == (
            {'use_intra_process_comms': True},)
        return Path(evaluate_parameters(world_ctx, bridge.parameters)[0]['config_file'])

    full = yaml.safe_load((ROOT / 'src/agc_sim/config/bridge.yaml').read_text())
    containers = [a for a in bridges if type(a).__name__ == 'ComposableNodeContainer']
    by_target = {a._LoadComposableNodes__target_container:
                 names(a._LoadComposableNodes__composable_node_descriptions) for a in loaders}
    if expected == 'shared':
        assert len(containers) == 1
        assert yaml.safe_load(bridge_config(containers[0]).read_text()) == full
        assert by_target == {'agc_perception_container': odom | perception}
        return

    control, sensors = containers
    control_cfg, sensor_cfg = map(bridge_config, (control, sensors))
    low = yaml.safe_load(control_cfg.read_text())
    high = yaml.safe_load(sensor_cfg.read_text())
    assert {row['ros_topic_name'] for row in low} == {
        '/clock', '/agc/sim/ground_odom_raw', '/model/agc_car/cmd_vel', '/agc/ground/contact',
    }
    assert {row['ros_topic_name'] for row in high} >= {
        '/agc/car_lidar/points', '/agc/ground/scan', '/agc/air/nadir/depth',
    }
    assert len(full) == len(low) + len(high)
    assert sorted(full, key=lambda row: row['ros_topic_name']) == sorted(
        low + high, key=lambda row: row['ros_topic_name'])
    assert by_target == {'agc_perception_container': perception,
                         'agc_control_bridge_container': odom}
    handler = bridges[0]._RegisterEventHandler__event_handler
    for action in handler.handle(Shutdown(reason='test-cleanup'), world_ctx) or []:
        action.execute(world_ctx)
    assert not control_cfg.exists() and not sensor_cfg.exists()


@pytest.mark.parametrize(('backend', 'extra'), [
    ('lightweight', {}), ('full', {'isolate_gz_bridge': 'true'}),
])
def test_split_requires_full_and_excludes_standalone_bridge(backend, extra):
    with pytest.raises(RuntimeError, match='split_control_bridge requires full backend'):
        viz_reg.emitted_actions(backend, 'false', {'split_control_bridge': 'true', **extra})


def test_main_launch_wires_discovery_server_and_px4_custom_participant(monkeypatch, tmp_path):
    """When ROS_DISCOVERY_SERVER points locally, launch starts fastdds discovery and wires PX4 refs."""
    port = _free_udp_port()
    ds_env = dds_transport.env_for(
        policy='discovery-server', tmpdir=str(tmp_path), discovery_port=port, server_id=0)
    monkeypatch.setenv('ROS_DISCOVERY_SERVER', ds_env['ROS_DISCOVERY_SERVER'])
    monkeypatch.setenv('FASTRTPS_DEFAULT_PROFILES_FILE', ds_env['FASTRTPS_DEFAULT_PROFILES_FILE'])

    actions, ctx = viz_reg.emitted_actions('full', 'false')
    walked = list(viz_reg._walk(actions))
    procs = [a for a in walked if type(a).__name__ == 'ExecuteProcess']

    def _cmd_str(a) -> str:
        cmd = getattr(a, 'cmd', None) or []
        parts = []
        for token in cmd:
            if isinstance(token, list):
                parts.append(''.join(t.perform(ctx) if hasattr(t, 'perform') else str(t) for t in token))
            else:
                parts.append(token.perform(ctx) if hasattr(token, 'perform') else str(token))
        return ' '.join(parts)

    cmds = [_cmd_str(p) for p in procs]
    assert any(f'fastdds discovery -i 0 -l 127.0.0.1 -p {port}' in c for c in cmds), cmds

    agent_cmds = [c for c in cmds if 'MicroXRCEAgent' in c]
    assert len(agent_cmds) == 2
    assert all(f"-r {ds_env['FASTRTPS_DEFAULT_PROFILES_FILE']}" in c for c in agent_cmds), agent_cmds

    lock_procs = [p for p in procs if 'lock_px4_failsafe_params.sh' in _cmd_str(p)]
    assert len(lock_procs) == 1
    add_env = getattr(lock_procs[0], 'additional_env', None) or []
    env_dict = {}
    items = add_env.items() if isinstance(add_env, dict) else add_env
    for k, v in items:
        ks = ''.join(x.perform(ctx) if hasattr(x, 'perform') else str(x) for x in k) if isinstance(k, (list, tuple)) else str(k)
        vs = ''.join(x.perform(ctx) if hasattr(x, 'perform') else str(x) for x in v) if isinstance(v, (list, tuple)) else str(v)
        env_dict[ks] = vs
    assert env_dict.get('AGC_UXRCE_DDS_PTCFG') == '2', env_dict


def test_live_perception_container_loads_components_with_intra_process(tmp_path, component_env):
    """Live runtime proof: perception components load into one component_container_mt with intra-process."""
    import rclpy
    from composition_interfaces.srv import LoadNode
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rclpy.executors import SingleThreadedExecutor

    map_yaml = tmp_path / 'map.yaml'
    map_yaml.write_text('resolution: 0.5\nsize_x: 10.0\nsize_y: 10.0\norigin_x: -5.0\norigin_y: -5.0\n')
    cname = f'test_perc_container_{os.getpid()}'
    log = tmp_path / 'perc_container.log'
    with _component_container('component_container_mt', cname, log, component_env) as proc:
        ctx = rclpy.Context()
        rclpy.init(context=ctx)
        client_node = rclpy.create_node(f'test_perc_loader_{os.getpid()}', context=ctx)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(client_node)
        try:
            cli = client_node.create_client(LoadNode, f'/{cname}/_container/load_node')
            assert cli.wait_for_service(timeout_sec=8.0), log.read_text()

            intra_param = Parameter(
                name='use_intra_process_comms',
                value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True),
            )
            specs = [
                ('agc_perception', 'agc_perception::NadirProjection', f'nadir_{os.getpid()}', []),
                ('agc_perception', 'agc_perception::MapAdapter', f'map_{os.getpid()}', [
                    Parameter(
                        name='map_file',
                        value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(map_yaml)),
                    ),
                ]),
                ('agc_perception', 'agc_perception::GtAdapter', f'gt_{os.getpid()}', []),
                ('agc_perception', 'agc_perception::GroundOdomAdapter', f'godom_{os.getpid()}', []),
            ]
            for pkg, plugin, nname, params in specs:
                req = LoadNode.Request()
                req.package_name = pkg
                req.plugin_name = plugin
                req.node_name = nname
                req.parameters = params
                req.extra_arguments = [intra_param]
                fut = cli.call_async(req)
                executor.spin_until_future_complete(fut, timeout_sec=8.0)
                assert fut.done() and fut.result().success, (plugin, fut.result(), log.read_text())

            assert proc.poll() is None, log.read_text()
        finally:
            executor.shutdown()
            client_node.destroy_node()
            rclpy.shutdown(context=ctx)


def test_live_air_container_lifecycle_transitions_single_threaded(tmp_path, component_env):
    """Live runtime proof: all 4 agc_air lifecycle nodes run in one single-threaded component_container."""
    import rclpy
    from composition_interfaces.srv import LoadNode
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rclpy.executors import SingleThreadedExecutor

    cname = f'test_air_container_{os.getpid()}'
    log = tmp_path / 'air_container.log'
    with _component_container('component_container', cname, log, component_env) as proc:
        ctx = rclpy.Context()
        rclpy.init(context=ctx)
        client_node = rclpy.create_node(f'test_air_loader_{os.getpid()}', context=ctx)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(client_node)
        try:
            cli = client_node.create_client(LoadNode, f'/{cname}/_container/load_node')
            assert cli.wait_for_service(timeout_sec=8.0), log.read_text()

            intra_param = Parameter(
                name='use_intra_process_comms',
                value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True),
            )
            no_bond = Parameter(
                name='bond_heartbeat_period',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=0.0),
            )
            air_specs = [
                ('agc_air::Px4Adapter', f'px4_adapter_{os.getpid()}'),
                ('agc_air::TakeoffController', f'takeoff_controller_{os.getpid()}'),
                ('agc_air::TrajectoryTracker', f'trajectory_tracker_{os.getpid()}'),
                ('agc_air::StandoffFollower', f'standoff_follower_{os.getpid()}'),
            ]
            for plugin, nname in air_specs:
                req = LoadNode.Request()
                req.package_name = 'agc_air'
                req.plugin_name = plugin
                req.node_name = nname
                req.parameters = [no_bond]
                req.extra_arguments = [intra_param]
                fut = cli.call_async(req)
                executor.spin_until_future_complete(fut, timeout_sec=8.0)
                assert fut.done() and fut.result().success, (plugin, fut.result(), log.read_text())

            # Drive all 4 lifecycle nodes through configure -> activate -> deactivate -> cleanup.
            for _, nname in air_specs:
                cs = client_node.create_client(ChangeState, f'/{nname}/change_state')
                assert cs.wait_for_service(timeout_sec=5.0), (nname, log.read_text())
                for tid in (
                    Transition.TRANSITION_CONFIGURE,
                    Transition.TRANSITION_ACTIVATE,
                    Transition.TRANSITION_DEACTIVATE,
                    Transition.TRANSITION_CLEANUP,
                ):
                    req = ChangeState.Request()
                    req.transition.id = tid
                    fut = cs.call_async(req)
                    executor.spin_until_future_complete(fut, timeout_sec=5.0)
                    assert fut.done() and fut.result().success, (nname, tid, log.read_text())

            assert proc.poll() is None, log.read_text()
        finally:
            executor.shutdown()
            client_node.destroy_node()
            rclpy.shutdown(context=ctx)


def test_live_discovery_server_cross_process_shm_delivery(tmp_path):
    """Live runtime proof: FastDDS Discovery Server + 16MB SHM + 127.0.0.1 UDPv4 delivers cross-process."""
    port = _free_udp_port()
    env = dict(os.environ)
    dds_transport.apply(
        env, policy='discovery-server', tmpdir=str(tmp_path), discovery_port=port, server_id=0)

    topic = f'/test_ds_shm_{os.getpid()}'
    sub_code = (
        'import rclpy, time\n'
        'from std_msgs.msg import String\n'
        'rclpy.init()\n'
        'n = rclpy.create_node("ds_test_sub")\n'
        'got = []\n'
        f'n.create_subscription(String, "{topic}", lambda m: got.append(m.data), 10)\n'
        't0 = time.monotonic()\n'
        'while len(got) < 3 and time.monotonic() - t0 < 6.0:\n'
        '    rclpy.spin_once(n, timeout_sec=0.05)\n'
        'print(f"GOT={len(got)}", flush=True)\n'
        'n.destroy_node(); rclpy.shutdown()\n'
    )
    pub_code = (
        'import rclpy, time\n'
        'from std_msgs.msg import String\n'
        'rclpy.init()\n'
        'n = rclpy.create_node("ds_test_pub")\n'
        f'p = n.create_publisher(String, "{topic}", 10)\n'
        't0 = time.monotonic()\n'
        'while p.get_subscription_count() == 0 and time.monotonic() - t0 < 4.0:\n'
        '    rclpy.spin_once(n, timeout_sec=0.05)\n'
        'for i in range(5):\n'
        '    p.publish(String(data=f"m{i}"))\n'
        '    time.sleep(0.05)\n'
        'n.destroy_node(); rclpy.shutdown()\n'
    )
    with ExitStack() as processes:
        # `fastdds discovery` delegates to this binary and does not reap it on SIGTERM.
        ds_proc = subprocess.Popen(
            ['fast-discovery-server', '-i', '0', '-l', '127.0.0.1', '-p', str(port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env,
        )
        processes.callback(_stop_process, ds_proc)
        time.sleep(0.4)
        sub_p = processes.enter_context(subprocess.Popen(
            [sys.executable, '-c', sub_code],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env,
        ))
        processes.callback(_stop_process, sub_p)
        pub_p = processes.enter_context(subprocess.Popen(
            [sys.executable, '-c', pub_code],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env,
        ))
        processes.callback(_stop_process, pub_p)
        pub_out, pub_err = pub_p.communicate(timeout=10)
        assert pub_p.returncode == 0, (pub_out, pub_err)
        sub_out, sub_err = sub_p.communicate(timeout=10)
        assert sub_p.returncode == 0 and 'GOT=3' in sub_out, (sub_out, sub_err)
        assert ds_proc.poll() is None
