#!/usr/bin/env python3

"""rl_inference —— RL 推理节点启动（供上层 launch include）。

参数配置文件 `config/rl.yaml`（../../../docs/adr/0020-package-boundaries-and-runtime-topology.md#params）。由 `agc_ground` 的 ground_bringup 在
`command_source: rl` 时 include。
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context, *args, **kwargs):
    share = get_package_share_directory('agc_rl')
    params_file = os.path.join(share, 'config', 'rl.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    tracker_algorithm = LaunchConfiguration('tracker_algorithm').perform(context).strip()
    tracker_extra = LaunchConfiguration('tracker_params_file').perform(context).strip()
    mode = LaunchConfiguration('mode').perform(context)
    if mode == 'high_level':
        return [Node(
            package='agc_rl', executable='agc_rl_high_level',
            name='agc_rl_high_level',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            output='screen',
        )]
    node_params = [params_file]
    if tracker_extra:
        node_params.append(tracker_extra)
    overrides = {
        'use_sim_time': use_sim_time,
        'recovery.safety_enforce': LaunchConfiguration('safety_enforce'),
    }
    if tracker_algorithm:
        overrides['tracker_algorithm'] = tracker_algorithm
    node_params.append(overrides)
    return [Node(
        package='agc_rl', executable='ground_policy_rl',
        name='ground_policy_rl',
        parameters=node_params,
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('safety_enforce', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('mode', default_value='low_level',
                              description='low_level（RL 主控写 cmd_vel_raw）| high_level（只出目标点）'),
        DeclareLaunchArgument('tracker_algorithm', default_value='samson',
                              description='地面轨迹跟踪算法标识（ADR-0056）'),
        DeclareLaunchArgument('tracker_params_file', default_value='',
                              description='轨迹跟踪器额外参数文件路径（可选）'),
        OpaqueFunction(function=_nodes),
    ])
