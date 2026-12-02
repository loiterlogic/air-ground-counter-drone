#!/usr/bin/env python3

"""ground_bringup —— 地面链路一键启动。

起：静态 TF（`car/base_link → car/lidar_link`）+ **自研安全层** `ground_safety_filter`
+ 地面执行中继（唯一执行口）+ **命令源**（`command_source` 单一选择）。

链路：命令源 → `/agc/ground/cmd_vel_raw` → `ground_safety_filter` → `/agc/ground/cmd_vel`
 → `ground_drive_relay` → GZ（`/model/agc_car/cmd_vel`）。

命令源（`command_source`，互斥；同一时刻仅一路下发）：
 * `rl` —— `agc_rl` 的 RL 推理节点（主控，ADR-0004）。RL **不消费** costmap
 （仅订 odom/scan/goal/state，见 `agc_rl.inference_node` / `agc_rl.interface`），
 故**不**起独立 costmap 进程（按命令源裁剪，见 ADR-0004）；
 仅安全层 + 唯一执行口中继。
 * `baseline` —— `agc_ground` 的离线对照基线（Nav2 planner 插件 + `agc_control` LQR 插件）；
 基线自持内建 costmap（同一 `config/costmap.yaml` 参数源），故不再单起 costmap 节点。
 * `rl_external` —— 隔离仿真采样的单一外部原始命令源；不启动推理或基线，安全层强制执行。

安全层（`shield`）：**2026-11-04 起恒定启用**，launch 开关已删除。
安全层：**自研 `ground_safety_filter`**（[ADR-0045](../../../docs/adr/0045-ground-safety-layer-self-owned.md#top)），
恒定启用、无 launch 开关，"无 shield 对照臂"属消融研究，演示与验收**永远不该关安全层**；
它**不引入** Nav2 安全层运行时，唯一障碍输入是 `/agc/map`。

参数配置文件：`config/ground.yaml`（安全层 / 中继）、`config/costmap.yaml`（分层 costmap，基线自持）、
`config/baseline.yaml`（基线）、`agc_rl/config/rl.yaml`（RL）（../../../docs/adr/0020-package-boundaries-and-runtime-topology.md#params）。

路径输入与命令源的关系（2026-11-01，ADR-0013）：
 * `/agc/ground/path`（`nav_msgs/Path`，`frame_id=agc_world`）是地面侧规划器发布的**路径数据**，
 不是命令，因此**不进** `command_source` 的互斥域。
 **参数边界**：路径相关参数全部是**节点本地 config**（`agc_rl/config/rl.yaml` 的 `path.*`、
 `agc_ground/config/ground.yaml` 的 `hybrid_astar_se2_planner.*`），由既有 launch 透传；
 **未新增契约全局入口**（`#params` 无新条目），也**未新增 launch 级开关**——
 goal-only 对照只用节点本地 `path.enabled`。
 * 路径的消费侧质量门（从未收到 / 空 / 单点 / 帧不一致 / 过期）与"失效即零速、禁止静默退回
    goal-only"由消费方实现（ADR-0013(e)）；G2 负责接线并给出行为证据。
 * **启动边界**（与改造前**相反**）：自研安全层用定时器**每拍无条件发布**，无任何输入时发零速
 （[ADR-0045](../../../docs/adr/0045-ground-safety-layer-self-owned.md#top)）；旧 Nav2 安全层
 「命令源缺失时一个速度都不发」的缺口已被消除 —— `/agc/ground/cmd_vel` 断流自此即为缺陷。
 * 本注释**不改变任何有效逻辑或参数值**：`command_source` 分支、managed 编排均原样。
"""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from agc_control import DEFAULT_ODOM_CLOCK_SKEW_TOLERANCE_S
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def _nodes(context, *args, **kwargs):
    command_source = LaunchConfiguration('command_source').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    safety_enforce = LaunchConfiguration('safety_enforce')
    ground_share = get_package_share_directory('agc_ground')
    rl_share = get_package_share_directory('agc_rl')
    params_file = os.path.join(ground_share, 'config', 'ground.yaml')
    costmap_file = os.path.join(ground_share, 'config', 'costmap.yaml')
    baseline_file = os.path.join(ground_share, 'config', 'baseline.yaml')

    sim = Path(get_package_share_directory('agc_sim'))
    car = yaml.safe_load((sim / 'config/car.yaml').read_text())['agc_sim']['car']
    model = car['model']
    sdf = ET.parse(sim / 'models/agc_car/agc_car.sdf.xacro')
    extrinsics = yaml.safe_load((sim / 'config/sensor_extrinsics.yaml').read_text())
    lidar = extrinsics['car_lidar']
    mount = lidar['pose']
    scan = sdf.find(".//link[@name='car/lidar_link']//sensor[@name='lidar3d']/lidar/scan")
    max_points = int(scan.findtext('horizontal/samples')) * int(scan.findtext('vertical/samples'))
    roof_height = float(car['spawn']['z']) + mount[2]
    lidar_params = {'lidar_topic': lidar['points_topic'],
                     'lidar_frame': lidar['cloud_frame'],
                     'lidar_body_frame': lidar['body_frame'],
                     'lidar_max_points': max_points,
                    'lidar_h_top_m': roof_height,
                    'lidar_h_min_m': float(car['perception']['min_obstacle_height_m'])}
    common = [params_file, {'use_sim_time': use_sim_time}]

    actions = [Node(
        package='agc_ground', executable='ground_costmap',
        name='ground_costmap', parameters=common, output='screen',
    )]

    # 安全层：**自研** `ground_safety_filter`（ADR-0045）。恒定启用、无 launch 开关。
    # 它**不**是 Nav2 组件、**不**链接 nav2_*，放行只读 `/agc/map`；原始点云只用于否决。
    # 旧 `nav2_collision_monitor` 已随本改造退役：不保留"两套实现由开关选择"的路线分支
    # （[路线分支治理](../../../docs/conventions/路线分支治理.md#rule)）；
    # 防复活闸门见 scripts/checks/self/test_retirement_ledger.py。
    # `safety_enforce`：执行开关（[ADR-0045](../../../docs/adr/0045-ground-safety-layer-self-owned.md#top)
    # (k)）。true = 正常链路中断；false = **只判定不执行**（诊断照发、命令透传），供算法评估。
    # 它不是"关掉安全层"：判定永远跑，关的只是执行。默认 true。
    managed = []
    actions.append(Node(
        package='agc_ground', executable='ground_safety_filter',
        name='ground_safety_filter',
        parameters=common + [lidar_params, {'enforce': safety_enforce,
                              'clock_skew_tolerance_s': ParameterValue(
                                  LaunchConfiguration('clock_skew_tolerance_s'), value_type=float),
                              'step_mode': ParameterValue(LaunchConfiguration('step_mode'), value_type=str),
                              'trace_path': ParameterValue(LaunchConfiguration('trace_path'), value_type=str),
                              'footprint_half_length': model['body_length'] / 2,
                              'footprint_half_width': model['body_width'] / 2}],
        output='screen',
    ))
    # 唯一执行口中继
    actions.append(Node(
        package='agc_ground', executable='ground_drive_relay',
        name='ground_drive_relay', parameters=common, output='screen',
    ))

    if command_source == 'rl_external':
        if safety_enforce.perform(context) != 'true':
            raise ValueError('rl_external requires the enforced safety layer')
        # The external environment owns cmd_vel_raw; never start a second publisher.
    elif command_source == 'baseline':
        actions.append(Node(package='agc_ground', executable='scan_self_filter',
                            name='scan_self_filter', parameters=common, output='screen'))
        # 离线对照基线；自持内建 costmap（参数取 costmap.yaml 的 `costmap:` 段）
        actions.append(Node(
            package='agc_ground', executable='ground_baseline',
            name='ground_baseline',
            parameters=[baseline_file, costmap_file, {
                'use_sim_time': use_sim_time, 'recovery.safety_enforce': safety_enforce,
            }],
            output='screen',
        ))
        managed.append('ground_baseline')
    else:
        # 地面全局路径规划与轨迹跟踪（ADR-0048 / ADR-0056）：
        # 支持宿主插件按参数切换，以及独立节点互斥替换，确保各自话题严格单发布者。
        planner_algorithm = LaunchConfiguration('planner_algorithm').perform(context).strip()
        planner_pkg = LaunchConfiguration('planner_node_pkg').perform(context).strip()
        planner_exe = LaunchConfiguration('planner_node_exe').perform(context).strip()
        planner_extra = LaunchConfiguration('planner_params_file').perform(context).strip()
        tracker_algorithm = LaunchConfiguration('tracker_algorithm').perform(context).strip()
        tracker_pkg = LaunchConfiguration('tracker_node_pkg').perform(context).strip()
        tracker_exe = LaunchConfiguration('tracker_node_exe').perform(context).strip()
        tracker_extra = LaunchConfiguration('tracker_params_file').perform(context).strip()

        if bool(planner_pkg) != bool(planner_exe):
            raise RuntimeError('planner_node_pkg 与 planner_node_exe 必须同时指定或同时留空')
        if bool(tracker_pkg) != bool(tracker_exe):
            raise RuntimeError('tracker_node_pkg 与 tracker_node_exe 必须同时指定或同时留空')

        if planner_pkg:
            p_params = ([planner_extra] if planner_extra else []) + [{'use_sim_time': use_sim_time}]
            actions.append(Node(
                package=planner_pkg, executable=planner_exe,
                name=planner_exe, parameters=p_params, output='screen',
            ))
        else:
            p_params = list(common)
            if planner_extra:
                p_params.append(planner_extra)
            if planner_algorithm:
                p_params.append({'planner_algorithm': planner_algorithm})
            # The built-in host owns this parameter; external planners keep their own contract.
            if LaunchConfiguration('step_mode').perform(context) == 'lockstep_sync':
                p_params.append({'budget_mode': 'expansions'})
            actions.append(Node(
                package='agc_ground', executable='hybrid_astar_se2_planner',
                name='hybrid_astar_se2_planner', parameters=p_params, output='screen',
            ))

        if tracker_pkg:
            if tracker_pkg == 'agc_ground' and tracker_exe == 'local_controller_node':
                t_params = list(common)
                if tracker_extra:
                    t_params.append(tracker_extra)
                t_params.append(lidar_params)
                safety_params = yaml.safe_load(Path(params_file).read_text())[
                    'ground_safety_filter']['ros__parameters']
                t_params.append({key: safety_params[key] for key in (
                    'd_emergency', 'd_collision', 'd_stop_margin', 'dynamic_stop_distance',
                    'a_brake', 't_react',
                )})
                t_params.append({
                    'footprint_half_length': model['body_length'] / 2,
                    'footprint_half_width': model['body_width'] / 2,
                    'recovery.safety_enforce': safety_enforce,
                    'step_mode': ParameterValue(
                        LaunchConfiguration('step_mode'), value_type=str),
                    'tracker_algorithm': tracker_algorithm or 'local_dwa_se2',
                })
            else:
                t_params = ([tracker_extra] if tracker_extra else []) + [
                    {'use_sim_time': use_sim_time},
                ]
            actions.append(Node(
                package=tracker_pkg, executable=tracker_exe,
                name=tracker_exe, parameters=t_params, output='screen',
            ))
        else:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(rl_share, 'launch', 'rl_inference.launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'safety_enforce': safety_enforce,
                    'tracker_algorithm': tracker_algorithm or 'samson',
                    'tracker_params_file': tracker_extra,
                }.items(),
            ))

    # lifecycle 编排：复用 Nav2 lifecycle_manager 统一 configure→activate（ADR-0038）
    if managed:
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_ground',
            parameters=[{'use_sim_time': use_sim_time,
                         'autostart': True,
                         'node_names': managed}],
            output='screen',
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('clock_skew_tolerance_s',
                              default_value=DEFAULT_ODOM_CLOCK_SKEW_TOLERANCE_S),
        DeclareLaunchArgument('step_mode', default_value='realtime',
                              choices=['realtime', 'lockstep_sync']),
        DeclareLaunchArgument('trace_path', default_value='',
                              description='可选的安全层逐拍 JSONL 跟踪文件'),
        DeclareLaunchArgument(
            'command_source', default_value='rl', choices=['rl', 'baseline', 'rl_external'],
            description='命令源（互斥）：rl | baseline | rl_external（外部采样，强制安全层）'),
        # 清退：`shield` 开关已删除——安全层恒定启用。
        # 现存的是**执行开关**（ADR-0045 (k)），不是"启用/停用安全层"：判定恒开、执行可关。
        DeclareLaunchArgument(
            'safety_enforce', default_value='true', choices=['true', 'false'],
            description='安全层执行开关：true=正常链路中断；'
                        'false=只判定不执行（诊断照发、/agc/ground/cmd_vel 透传原值），'
                        '供算法评估，不可部署'),
        DeclareLaunchArgument(
            'planner_algorithm', default_value='hybrid_astar_se2',
            description='地面规划宿主算法标识（ADR-0048）'),
        DeclareLaunchArgument(
            'planner_node_pkg', default_value='',
            description='独立规划节点包名（非空时互斥替换宿主节点）'),
        DeclareLaunchArgument(
            'planner_node_exe', default_value='',
            description='独立规划节点可执行名（与 planner_node_pkg 成对）'),
        DeclareLaunchArgument(
            'planner_params_file', default_value='',
            description='规划器额外参数文件路径（可选）'),
        DeclareLaunchArgument(
            'tracker_algorithm', default_value='samson',
            description='地面跟踪宿主算法标识（ADR-0056）'),
        DeclareLaunchArgument(
            'tracker_node_pkg', default_value='',
            description='独立跟踪节点包名（非空时互斥替换宿主节点）'),
        DeclareLaunchArgument(
            'tracker_node_exe', default_value='',
            description='独立跟踪节点可执行名（与 tracker_node_pkg 成对）'),
        DeclareLaunchArgument(
            'tracker_params_file', default_value='',
            description='跟踪器额外参数文件路径（可选）'),
        OpaqueFunction(function=_nodes),
    ])
