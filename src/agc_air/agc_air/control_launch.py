"""Shared launch topology for the own-air control chain."""

from math import isfinite
from pathlib import Path

from launch.actions import ExecuteProcess
from launch.substitutions import FindExecutable
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

from agc_sim.launch_gates import start_after_gate


def air_control_actions(sim_share, common, use_sim_time, *, autostart=True,
                        timeout='150', parameter_overrides=None, odom_window_s=3.0,
                        air_backend='px4_uxrce', namespace='', base_frame='drone/base_link',
                        observation_only=False):
    if air_backend not in ('px4_uxrce', 'kinematic_uav'):
        raise ValueError(f'Unknown air backend: {air_backend}')
    if observation_only and air_backend != 'kinematic_uav':
        raise ValueError('Observation-only air backend must be kinematic_uav')
    if not observation_only and namespace:
        raise ValueError('Namespaced air is supported only in observation mode')
    if observation_only and (not namespace.strip('/') or base_frame == 'drone/base_link'):
        raise ValueError('Observation mode requires its own namespace and base frame')
    window = float(odom_window_s)
    if not isfinite(window) or not 0 < window <= float(timeout):
        raise ValueError('air odometry window must be positive and no longer than the lifecycle timeout')
    plugins = {
        'px4_adapter': 'agc_air::Px4Adapter',
        'takeoff_controller': 'agc_air::TakeoffController',
        'trajectory_tracker': 'agc_air::TrajectoryTracker',
        'standoff_follower': 'agc_air::StandoffFollower',
    }
    if air_backend == 'kinematic_uav':
        del plugins['px4_adapter']
    if observation_only:
        plugins = {'takeoff_controller': plugins['takeoff_controller']}
    overrides = {name: list(values) for name, values in (parameter_overrides or {}).items()}
    selected = {'air_backend': air_backend, 'observation_only': observation_only,
                'base_frame': base_frame}
    if observation_only:
        selected.update(odom_topic='odom', status_topic='status')
    overrides.setdefault('takeoff_controller', []).append(selected)
    container = ComposableNodeContainer(
        name='agc_air_container', namespace=namespace, package='rclcpp_components',
        executable='component_container', output='screen',
        composable_node_descriptions=[
            ComposableNode(package='agc_air', plugin=plugin, name=name, namespace=namespace,
                           parameters=common + overrides.get(name, []),
                           extra_arguments=[{'use_intra_process_comms': True}])
            for name, plugin in plugins.items()
        ])
    manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                   name='lifecycle_manager_air', namespace=namespace, output='screen', parameters=[{
                       'autostart': autostart, 'bond_timeout': 5.0,
                       'use_sim_time': use_sim_time, 'node_names': list(plugins),
                   }])
    if air_backend == 'kinematic_uav':
        return [container, manager]
    # The lifecycle-managed adapter cannot publish /agc/air/odom before activation.
    gate = ExecuteProcess(cmd=[FindExecutable(name='python3'),
                               str(Path(sim_share) / 'scripts' / 'startup_gate.py'),
                               '--name', 'air_lifecycle_gate', '--timeout-s', timeout,
                               '--await', f'topic:/fmu/out/vehicle_odometry:{window}'], output='screen')
    return [container, *start_after_gate(gate, [manager], '空中生命周期')]
