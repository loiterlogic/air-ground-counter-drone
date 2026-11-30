#!/usr/bin/env python3

"""skeleton —— 最小端到端闭环顶层 launch。

一条命令起全链：include agc_sim 的世界+桥，再起 odom 适配、地面执行链、
门控/复位与 run logger。参数配置文件 src/agc_task/config/skeleton.yaml。
验收跑有头（GUI）；无头可传 gz_args:='-s -r -v 3 <world>'。

`command_source` 透传至 agc_ground 的 ground_bringup（命令源互斥选择）：
 * rl（默认）—— `agc_rl` 推理节点为主控（ADR-0004）；
 * baseline —— `agc_ground` 的离线对照基线。

 顶层入口已统一为 `main.launch.py`（`backend` 参数；见 ADR-0020），
本文件保留为**骨架基座**供其 include（轻量栈）。
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from agc_control import DEFAULT_ODOM_CLOCK_SKEW_TOLERANCE_S
from agc_task.scene_spawn import load_ground_car_z
from agc_sim.render_fidelity import RENDER_ARGUMENT_NAMES, fidelity_launch_arguments


def generate_launch_description():
    sim_share = get_package_share_directory('agc_sim')
    task_share = get_package_share_directory('agc_task')
    perception_share = get_package_share_directory('agc_perception')
    params_file = LaunchConfiguration('params_file')
    world_file = os.path.join(sim_share, 'worlds', 'agc_world.sdf')
    default_params = os.path.join(task_share, 'config', 'skeleton.yaml')

    def _resolve_car_height(context):
        height = load_ground_car_z(
            sim_share, LaunchConfiguration('world_map').perform(context),
            override=LaunchConfiguration('car_z').perform(context).strip())
        return [SetLaunchConfiguration('car_z', str(height))]

    world_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'world_bringup.launch.py')),
        launch_arguments={
            'gz_args': LaunchConfiguration('gz_args'),
            **{name: LaunchConfiguration(name) for name in RENDER_ARGUMENT_NAMES},
            'car_enable_lidar': LaunchConfiguration('car_enable_lidar'),
            'gui_render_backend': LaunchConfiguration('gui_render_backend'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'world_obstacles': LaunchConfiguration('world_obstacles'),
            # 按地图选择配置文件。
            'world_map': LaunchConfiguration('world_map'),
            'step_mode': LaunchConfiguration('step_mode'),
            'sim_rtf': LaunchConfiguration('sim_rtf'),
            'start_paused': LaunchConfiguration('start_paused'),
            'step_default_dt_s': LaunchConfiguration('step_default_dt_s'),
            # 主入口传入出生布局。车高在本层验证后同时用于生成和复位。
            'car_x': LaunchConfiguration('car_x'),
            'car_y': LaunchConfiguration('car_y'),
            'car_z': LaunchConfiguration('car_z'),
            'car_yaw': LaunchConfiguration('car_yaw'),
            'target_x': LaunchConfiguration('target_x'),
            'target_y': LaunchConfiguration('target_y'),
            'target_z': LaunchConfiguration('target_z'),
            'target_yaw': LaunchConfiguration('target_yaw'),
            'fleet_observer_spawns': LaunchConfiguration('fleet_observer_spawns'),
        }.items(),
    )

    # 感知适配层（真值旁路 + 地面 odom 归一 + 目标源）；ground_odom_adapter 自 起
    # 由 agc_perception 提供（位姿来源改为真值旁路）， 不再直接起该节点。
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, 'launch', 'perception_bringup.launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'clock_skew_tolerance_s': LaunchConfiguration('clock_skew_tolerance_s'),
            # （P1）：观测来源（lightweight 缺省 gt_adapter；可被上层覆盖）
            'target_source': LaunchConfiguration('target_source'),
            # 障碍真值文件按场景轴由上层选择并单一注入
            # ：`sensors_file` / `seed` 随 `perception` 轴退役，不再透传。
            'obstacles_file': LaunchConfiguration('obstacles_file'),
            # （ADR-0007）：地图几何文件由上层经配置文件派生注入
            'map_file': LaunchConfiguration('map_file'),
            'target_container': 'agc_perception_container',
        }.items(),
    )

    # 地面链路（安全层 collision_monitor + 中继 + 命令源）；替代 的 safety stub
    ground_share = get_package_share_directory('agc_ground')
    ground_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ground_share, 'launch', 'ground_bringup.launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'command_source': LaunchConfiguration('command_source'),
            'clock_skew_tolerance_s': LaunchConfiguration('clock_skew_tolerance_s'),
            'step_mode': LaunchConfiguration('step_mode'),
            'trace_path': LaunchConfiguration('safety_trace_path'),
            'planner_algorithm': LaunchConfiguration('planner_algorithm'),
            'planner_node_pkg': LaunchConfiguration('planner_node_pkg'),
            'planner_node_exe': LaunchConfiguration('planner_node_exe'),
            'planner_params_file': LaunchConfiguration('planner_params_file'),
            'tracker_algorithm': LaunchConfiguration('tracker_algorithm'),
            'tracker_node_pkg': LaunchConfiguration('tracker_node_pkg'),
            'tracker_node_exe': LaunchConfiguration('tracker_node_exe'),
            'tracker_params_file': LaunchConfiguration('tracker_params_file'),
        }.items(),
    )
    # **必须在 `ld` 创建之前收集**：这两个声明原先直接 `ld.add_action(...)`，
    # 而 `ld = LaunchDescription` 在下面才执行 —— 属"用了还没赋值的变量"，
    # 一启动就 `cannot access local variable 'ld'`。改成先收集、后统一 add。
    early_args = [
        DeclareLaunchArgument('core_replay_trace_path', default_value=''),
        DeclareLaunchArgument('safety_trace_path', default_value=''),
        DeclareLaunchArgument(
            'startup_reset_max_attempts', default_value='60',
            description='场景复位就绪门最多尝试次数（与 startup_reset_timeout_s 取先到者）'),
        DeclareLaunchArgument(
            'startup_reset_timeout_s', default_value='120.0',
            description='场景复位就绪门的时间上界（秒）'),
    ]

    common = [params_file, {'use_sim_time': LaunchConfiguration('use_sim_time')}]
    # ground_controller 字段随 command_source 切换（rl → agc_rl；baseline → agc_ground）
    controller_name = PythonExpression([
        "'agc_rl' if '", LaunchConfiguration('command_source'), "' == 'rl' else 'agc_ground'"])

    nodes = [
        Node(package='agc_task', executable='scenario_reset',
             name='scenario_reset',
             # 复位就绪门的上界（**按需显式传入，缺省沿用 config 的默认值**）。
             # 密障碍地图（dense_map，数百个）实体上线需 90 s+，默认 60 次 × 1 s
             # 必然失败；两个上界都要放大（它们取先到者）。
             parameters=common + [{
                 'car_z': ParameterValue(LaunchConfiguration('car_z'), value_type=float),
                 'startup_reset_max_attempts': ParameterValue(
                     LaunchConfiguration('startup_reset_max_attempts'), value_type=int),
                 'startup_reset_timeout_s': ParameterValue(
                     LaunchConfiguration('startup_reset_timeout_s'), value_type=float),
             }],
             output='screen'),
        Node(package='agc_task', executable='task_manager',
             name='task_manager',
             parameters=common + [{
                 'ground_controller_name': controller_name,
                 'core_replay_trace_path': ParameterValue(
                     LaunchConfiguration('core_replay_trace_path'), value_type=str),
             }],
             output='screen'),
        Node(package='agc_task', executable='run_logger',
             name='run_logger',
             parameters=common + [
                 # scene_manifest（声明轴 + 承载者 + 实际生效参数）与合并后参数文件
                 # 经 run_logger 拷入 run 的 config/（缺省空 = 不拷贝，不影响既有调用方）
                 {'scene_manifest_file': LaunchConfiguration('scene_manifest_file'),
                  # （实验产物规范）：世界模型文件 → run_logger 记 sha256（工具链身份）
                  'world_file': LaunchConfiguration('world_file'),
                  'params_file': LaunchConfiguration('params_file'),
                   'run_id_override': ParameterValue(
                       LaunchConfiguration('run_id_override'), value_type=str),
                  'git_root': ParameterValue(LaunchConfiguration('agc_root'), value_type=str),
                  'experiments_root': ParameterValue(PathJoinSubstitution([
                      LaunchConfiguration('agc_root'), 'experiments']), value_type=str),
                  # ：安全层开关（字符串承载→节点内解析）——false 时 action 新鲜度门不适用
                  'shield_layer_enabled': True}],
             output='screen'),
    ]

    ld = LaunchDescription()
    for _a in early_args:
        ld.add_action(_a)
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='true'))
    ld.add_action(DeclareLaunchArgument('clock_skew_tolerance_s',
                                       default_value=DEFAULT_ODOM_CLOCK_SKEW_TOLERANCE_S))
    ld.add_action(DeclareLaunchArgument('agc_root', default_value=EnvironmentVariable(
        'AGC_ROOT', default_value=os.getcwd()), description='运行产物及 Git 身份工作区根'))
    ld.add_action(DeclareLaunchArgument(
        'params_file', default_value=default_params,
        description='任务层参数文件（默认 config/skeleton.yaml；安全场景用 config/safety_scenario.yaml）'))
    ld.add_action(DeclareLaunchArgument(
        'gz_args', default_value=['-r -v 3 ', world_file],
        description='gz sim 参数（加 -s 可无头）'))
    ld.add_action(DeclareLaunchArgument(
        'car_enable_lidar', default_value='true', choices=['true', 'false']))
    for arg in fidelity_launch_arguments():
        ld.add_action(arg)
    ld.add_action(DeclareLaunchArgument('gui_render_backend', default_value='auto', choices=['auto', 'software']))
    ld.add_action(DeclareLaunchArgument('run_id_override', default_value=''))
    ld.add_action(DeclareLaunchArgument(
        'command_source', default_value='rl',
        description='地面命令源（互斥）：rl | baseline'))
    for _arg, _default, _desc in (
            ('planner_algorithm', 'hybrid_astar_se2', '地面规划宿主算法标识（ADR-0048）'),
            ('planner_node_pkg', '', '独立规划节点包名（非空时替换宿主节点）'),
            ('planner_node_exe', '', '独立规划节点可执行名（与 planner_node_pkg 成对）'),
            ('planner_params_file', '', '规划器额外参数文件路径（可选）'),
            ('tracker_algorithm', 'samson', '地面跟踪宿主算法标识（ADR-0056）'),
            ('tracker_node_pkg', '', '独立跟踪节点包名（非空时替换宿主节点）'),
            ('tracker_node_exe', '', '独立跟踪节点可执行名（与 tracker_node_pkg 成对）'),
            ('tracker_params_file', '', '跟踪器额外参数文件路径（可选）')):
        ld.add_action(DeclareLaunchArgument(_arg, default_value=_default, description=_desc))
    ld.add_action(DeclareLaunchArgument(
        'target_source', default_value='gt_adapter',
        description='观测来源（gt_adapter；air_fusion 已退役）'))
    # 清退：`seed` 与 `sensors_file` 随 `perception` 场景轴退役，
    # 本入口不再声明、也不再向 perception_bringup 透传（见 docs/conventions/路线分支治理.md）。
    # 清退：`shield` 开关已删除——安全层恒定启用
    # （见 docs/conventions/路线分支治理.md 5.3）。
    ld.add_action(DeclareLaunchArgument(
        'world_obstacles', default_value='auto',
        description='地图障碍一致性检查：auto | static | none'))
    # 地图（配置文件选择）；缺省 minimal = 既有行为。
    ld.add_action(DeclareLaunchArgument(
        'world_map', default_value='',
        description='地图几何，留空时使用地图登记默认项'))
    ld.add_action(DeclareLaunchArgument(
        'step_mode', default_value='realtime', choices=['realtime', 'lockstep_sync'],
        description='仿真步进模式：realtime（连续实时）| lockstep_sync（同步锁步）'))
    ld.add_action(DeclareLaunchArgument(
        'sim_rtf', default_value='auto',
        description='仿真 RTF 上限：auto | 有限非负数值'))
    ld.add_action(DeclareLaunchArgument(
        'start_paused', default_value='auto', choices=['auto', 'true', 'false'],
        description='是否以暂停态启动 Gazebo'))
    ld.add_action(DeclareLaunchArgument(
        'step_default_dt_s', default_value='0.1',
        description='lockstep_sync 缺省单拍仿真步长（秒）'))
    ld.add_action(DeclareLaunchArgument('fleet_observer_spawns', default_value='[]'))
    # 出生布局透传口，auto 从仿真包配置与地表派生。
    for _arg, _desc in (
            ('car_x', '车 spawn x（world ENU，m；auto=用 agc_sim car.yaml 缺省）'),
            ('car_y', '车 spawn y（world ENU，m；auto=用 agc_sim car.yaml 缺省）'),
            ('car_z', '车生成和复位 z（m；auto=按地图支承面和车轮派生）'),
            ('car_yaw', '车 spawn yaw（rad；auto=用 agc_sim car.yaml 缺省）'),
            ('target_x', '目标 spawn x（world ENU，m；auto=用 agc_sim target.yaml 缺省）'),
            ('target_y', '目标 spawn y（world ENU，m；auto=用 agc_sim target.yaml 缺省）'),
            ('target_z', '目标 spawn z（m；auto=用 agc_sim target.yaml 缺省）'),
            ('target_yaw', '目标 spawn yaw（rad；auto=用 agc_sim target.yaml 缺省）')):
        ld.add_action(DeclareLaunchArgument(_arg, default_value='auto', description=_desc))
    # `sensors_file` 已于 随 `perception` 轴退役（无消费者），不再声明。
    ld.add_action(DeclareLaunchArgument(
        'obstacles_file',
        default_value=os.path.join(perception_share, 'config', 'obstacles.yaml'),
        description='障碍真值文件（由上层按障碍轴传入）'))
    ld.add_action(DeclareLaunchArgument(
        'map_file',
        default_value=os.path.join(perception_share, 'config', 'map.yaml'),
        description='地图几何文件（缺省 = 包内回退副本；由上层按几何来源派生传入）'))
    ld.add_action(DeclareLaunchArgument(
        'scene_manifest_file', default_value='',
        description='scene_manifest.json 路径（由上层生成；空 = 不落）'))
    ld.add_action(DeclareLaunchArgument(
        'world_file', default_value=world_file,
        description='世界模型文件路径（run_logger 记 sha256；缺省 = agc_world.sdf）'))
    ld.add_action(OpaqueFunction(function=_resolve_car_height))
    ld.add_action(world_bringup)
    ld.add_action(perception)
    ld.add_action(ground_bringup)
    for n in nodes:
        ld.add_action(n)
    return ld
