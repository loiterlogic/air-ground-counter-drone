"""Shared launch topology for the own-air control chain."""

import asyncio
from math import isfinite
from pathlib import Path

from composition_interfaces.srv import LoadNode
from launch import Action, logging
from launch.actions import ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnExecutionComplete
from launch.events import Shutdown
from launch.substitutions import FindExecutable
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.descriptions import ComposableNode
from launch_ros.ros_adapters import get_ros_node
from launch_ros.utilities import add_node_name, get_node_name_count

from agc_sim.launch_gates import start_after_gate


_AIR_LOAD_TIMEOUT_S = 15.0  # wall-clock, per discovery or response wait


class LoadAirComponents(Action):
    """Load sequentially without waiting indefinitely for an uncertain request."""

    def __init__(self, container, descriptions):
        super().__init__()
        self.container = container
        self.descriptions = descriptions
        self.succeeded = False
        self._task = None

    def execute(self, context):
        # Expand launch substitutions before the visiting scope can change.
        requests = [get_composable_node_load_request(d, context) for d in self.descriptions]
        self._task = context.asyncio_loop.create_task(self._load(context, requests))

    def get_asyncio_future(self):
        return self._task

    async def _wait(self, context, ready):
        loop = context.asyncio_loop
        deadline = loop.time() + _AIR_LOAD_TIMEOUT_S
        while not context.is_shutdown:
            if ready():
                return True
            remaining = deadline - loop.time()
            if remaining <= 0:
                break
            await asyncio.sleep(min(0.05, remaining))
        return False

    async def _load(self, context, requests):
        if context.is_shutdown:
            return
        logger = logging.get_logger('agc_air.component_loader')
        service = f'{self.container.node_name}/_container/load_node'
        component = '<client setup>'
        client = None
        try:
            ros_node = get_ros_node(context)
            client = ros_node.create_client(LoadNode, service)
            for request in requests:
                component = request.node_name
                if not await self._wait(context, client.service_is_ready):
                    raise TimeoutError(f'service discovery timed out after {_AIR_LOAD_TIMEOUT_S:g}s')
                future = client.call_async(request)
                if not await self._wait(context, future.done):
                    future.cancel()  # Local wait only; the container may have loaded the node.
                    raise TimeoutError(f'response timed out after {_AIR_LOAD_TIMEOUT_S:g}s '
                                       '(execution unknown; not retried)')
                reply = future.result()
                if not reply.success:
                    raise RuntimeError(reply.error_message or 'container rejected the load request')
                name = f'{request.node_namespace.rstrip("/")}/{component}'
                if reply.full_node_name != name:
                    raise RuntimeError(f'expected node {name!r}, got {reply.full_node_name!r}')
                add_node_name(context, name)
                if get_node_name_count(context, name) > 1:
                    logger.warning(f'multiple nodes named {name!r} in this launch')
                logger.info(f"Loaded node '{name}' in container '{self.container.node_name}'")
            self.succeeded = True
        except Exception as exc:
            if not context.is_shutdown:
                reason = f'air component load failed: {service}: {component}: {exc}'
                logger.error(reason)
                context.emit_event_sync(Shutdown(reason=reason))
        finally:
            if client is not None and not context.is_shutdown:
                ros_node.destroy_client(client)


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
    descriptions = [
        ComposableNode(package='agc_air', plugin=plugin, name=name, namespace=namespace,
                       parameters=common + overrides.get(name, []),
                       extra_arguments=[{'use_intra_process_comms': True}])
        for name, plugin in plugins.items()
    ]
    container = ComposableNodeContainer(
        name='agc_air_container', namespace=namespace, package='rclcpp_components',
        executable='component_container', output='screen',
        # For PX4, do not schedule Jazzy's unbounded auto-loader as well.
        composable_node_descriptions=descriptions if air_backend == 'kinematic_uav' else None)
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
    # Run the original odom gate concurrently; its timeout/window still starts at launch.
    # Only release the lifecycle manager once both independent gates have passed.
    loader = LoadAirComponents(container, descriptions)
    odom_ready = manager_started = False

    def manager_if_ready(context):
        nonlocal manager_started
        if not manager_started and odom_ready and loader.succeeded and not context.is_shutdown:
            manager_started = True
            return [manager]
        return []

    def mark_odom_ready(context):
        nonlocal odom_ready
        odom_ready = True
        return manager_if_ready(context)

    return [
        RegisterEventHandler(OnExecutionComplete(
            target_action=loader, on_completion=lambda _event, context: manager_if_ready(context))),
        container, loader,
        *start_after_gate(gate, [OpaqueFunction(function=mark_odom_ready)], '空中生命周期'),
    ]
