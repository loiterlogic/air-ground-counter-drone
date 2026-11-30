#!/usr/bin/env python3

"""air_bringup —— 空中链路一键启动。

一条 `ros2 launch` 起：agc_world（唯一 gz server，经 agc_sim/world_bringup）+ uXRCE-DDS Agent
+ PX4 SITL（`PX4_GZ_STANDALONE=1`、`PX4_GZ_WORLD=agc_world`、
`PX4_SIM_MODEL` 由 launch 参数 `px4_sim_model` 单一设置，默认 `gz_agc_x500_nadir`（带正下视相机），
由 PX4 自身 gz_bridge 向 `/world/agc_world/create` spawn 机型）+ 空中链路节点。

参数配置文件：`config/air.yaml`（契约 [参数入口]）。链路连接层（agent 地址 / 端口 / PX4 目录）
集中在此文件与 launch 参数 —— 实机替换只动这一处（薄抽象）。
"""

import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, FindExecutable, LaunchConfiguration
from agc_air.control_launch import air_control_actions
from agc_sim import world_map as agc_world_map
from agc_sim.launch_gates import start_after_gate
from agc_sim.render_fidelity import (
    NADIR_SIM_MODEL, fidelity_launch_arguments, fidelity_launch_values, fidelity_profile,
    fidelity_world_arguments,
)
from agc_sim.px4_runtime import (
    agent_environment, instance_process, own_model_environment, prepare_run_root, resource_path,
    toolchain_paths, toolchain_root,
)


def _generate(context, *args, **kwargs):
    share = get_package_share_directory('agc_air')
    sim_share = get_package_share_directory('agc_sim')
    perception_share = get_package_share_directory('agc_perception')
    seed = LaunchConfiguration('seed')
    air_backend = LaunchConfiguration('air_backend').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    kinematic = air_backend == 'kinematic_uav'

    params_file = os.path.join(share, 'config', 'air.yaml')
    # （ADR-0007）：静态障碍几何来自**配置文件**，注入空中安全列表
    # （`trajectory_tracker.safety.obstacle_*`）；air.yaml 不再硬编码几何。
    # 由地图登记解析所选几何（ADR-0007）。
    map_name, geom_path = agc_world_map.geometry_path(
        sim_share, LaunchConfiguration('world_map').perform(context))
    with open(geom_path) as stream:
        geometry = yaml.safe_load(stream)
    # 安全半径亦按障碍派生（消除旧的定长列表）；五数组等长由 SafetyShield 启动期校验。
    # ADR-0010「垂直门控」：`obstacle_z_top` = 各实体顶面高度（复合体取 part 最大值），
    # 供安全层在"本机已高于该障碍顶面 + c_clear"时**不施加**其水平圆盘。
    fa = geometry.get('flight_altitude') or {}
    safety_geometry = {
        'safety.obstacle_names': [o['id'] for o in geometry['obstacles']],
        'safety.obstacle_x': [float(o['x']) for o in geometry['obstacles']],
        'safety.obstacle_y': [float(o['y']) for o in geometry['obstacles']],
        'safety.obstacle_safety_radius': [
            agc_world_map.obstacle_safety_radius(o) for o in geometry['obstacles']],
        'safety.obstacle_z_top': [
            agc_world_map.obstacle_z_top(o) for o in geometry['obstacles']],
    } if geometry['obstacles'] else {}
    if fa.get('own_clearance_min_m') is not None:
        safety_geometry['safety.vertical_clearance_m'] = float(fa['own_clearance_min_m'])
    print('[air_bringup] world_map=%s geometry=%s obstacles=%d'
          % (map_name, geom_path, len(geometry['obstacles'])))

    sim_model_now = LaunchConfiguration('px4_sim_model').perform(context)
    fidelity = fidelity_profile(
        LaunchConfiguration('gz_args').perform(context),
        has_nadir=not kinematic and sim_model_now == NADIR_SIM_MODEL, has_car_lidar=True,
        **fidelity_launch_values(context))

    # ---- 世界 + 桥 + 车/目标 spawn（复用 agc_sim，唯一世界 / 唯一时钟）----
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'world_bringup.launch.py')),
        launch_arguments={
            'gz_args': LaunchConfiguration('gz_args'),
            'nadir_model_active': 'true' if fidelity['nadir_active'] else 'false',
            **fidelity_world_arguments(fidelity),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            # 按地图选择配置文件（世界生成与安全列表同源）
            'world_map': LaunchConfiguration('world_map'),
        }.items(),
    )

    # ---- 感知适配层（真值旁路 + 目标源）；目标源由本 launch 单一设置 ----
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, 'launch', 'perception_bringup.launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'target_source': LaunchConfiguration('target_source'),
            'seed': seed,
            'target_container': 'agc_perception_container',
        }.items(),
    )

    spawn = LaunchConfiguration('px4_gz_model_pose').perform(context)
    origin_xyz = [float(value) for value in spawn.split(',')[:3]]
    if len(origin_xyz) != 3 or not all(math.isfinite(value) for value in origin_xyz):
        raise ValueError('px4_gz_model_pose requires a finite ENU position')
    common = [params_file, {'use_sim_time': use_sim_time, 'origin_xyz_m': origin_xyz}]
    overrides = {
        'trajectory_tracker': [safety_geometry, {
            'controller_plugin': LaunchConfiguration('air_controller_plugin'),
        }],
        'standoff_follower': [{
            'follower_algorithm': LaunchConfiguration('air_follower_algorithm'),
        }],
    }
    if kinematic:
        pose_fields = spawn.split(',')
        overrides['takeoff_controller'] = [{
            'origin_yaw_rad': float(pose_fields[5]) if len(pose_fields) > 5 else 0.0,
        }]
    control = air_control_actions(
        sim_share, common, use_sim_time, autostart=LaunchConfiguration('autostart'),
        parameter_overrides=overrides, air_backend=air_backend)
    print(f'[air_bringup] air_backend={air_backend}')
    if kinematic:
        # Synthetic ENU odometry/TF only; no simulated camera, airframe collision or PX4 dynamics.
        return [world, perception, *control]

    agc_root = toolchain_root(LaunchConfiguration('agc_root').perform(context))
    px4_dir, build, px4_bin, agent_bin = toolchain_paths(agc_root)
    run_root = LaunchConfiguration('px4_run_root').perform(context).strip()
    px4_root = prepare_run_root(run_root, build, (0,))
    resources = resource_path(px4_dir)
    # ---- uXRCE-DDS Agent（PX4 与 ROS2 之间的桥）----
    agent = ExecuteProcess(
        cmd=[agent_bin, 'udp4', '-p', LaunchConfiguration('agent_port')],
        additional_env=agent_environment(agent_bin),
        output='screen',
    )

    # ---- ADR-0038：PX4 启动由世界实体就绪驱动，不再是 12 s 盲等 ----
    # 旧实现 `TimerAction(period=12.0)` 与统一入口（main.launch.py）的 25/35 s 是**两套语义**：
    # 同一 PX4、同一世界、不同入口、不同启动时间。现在两边共用同一个就绪判据
    # （车/目标**已在世界中**，由 `scene/info` 实查；同一判据两个入口共用）。
    # 就绪门脚本随 `agc_sim` 安装：两个入口共用同一实现，且 agc_air **不得**依赖 agc_task
    # （会形成 agc_task → agc_air → agc_task 的环，见 ADR-0020 的 #top (b) 包边界）。
    gate_bin = os.path.join(sim_share, 'scripts', 'startup_gate.py')
    px4_gate = ExecuteProcess(
        cmd=[FindExecutable(name='python3'), gate_bin,
             '--name', 'air_bringup_px4_gate',
             '--timeout-s', LaunchConfiguration('px4_ready_timeout_s'),
             # 与统一入口同一判据：实体真的在 gz 世界里（直查 scene/info）。
             '--await', 'entity:agc_world:agc_car',
             '--await', 'entity:agc_world:target_uav',
             '--await', 'gzservice:/world/agc_world/create'],
        output='screen')

    # PX4 attaches to the shared Gazebo world and writes its state in the run directory.
    px4_cmd, px4_cwd = instance_process(px4_bin, px4_root)
    px4 = ExecuteProcess(cmd=px4_cmd, cwd=px4_cwd, output='screen', additional_env={
        'PX4_GZ_STANDALONE': '1', 'PX4_GZ_WORLD': 'agc_world',
        'PX4_SIM_MODEL': sim_model_now,
        'PX4_GZ_MODEL_POSE': LaunchConfiguration('px4_gz_model_pose'),
        'PX4_UXRCE_DDS_PORT': LaunchConfiguration('agent_port'),
        'AGC_PX4_SIM_SEED': seed,
        **own_model_environment(sim_model_now, resources, sim_share),
    })

    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resources), world, perception, agent,
        *start_after_gate(px4_gate, [px4], '己方 PX4'), *control,
    ]


def generate_launch_description():
    sim_share = get_package_share_directory('agc_sim')
    world_file = os.path.join(sim_share, 'worlds', 'agc_world.sdf')

    # 所有 launch 参数在**顶层**声明，保证 `ros2 launch ... --show-args` 可内省；
    # `_generate`（OpaqueFunction）只负责按参数组装 actions。
    declared = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('air_backend', default_value='px4_uxrce',
                              choices=['px4_uxrce', 'kinematic_uav'],
                              description='PX4 SITL (default) or synthetic ENU odometry without PX4/camera'),
        DeclareLaunchArgument('gz_args', default_value=['-r -v 3 ', world_file],
                              description='gz sim 参数（加 -s 可无头）'),
        DeclareLaunchArgument('px4_gz_model_pose', default_value='0,0,0.2,0,0,0',
                              description='己方无人机 spawn 位姿（world 系 ENU，逗号分隔）'),
        DeclareLaunchArgument('px4_sim_model', default_value='gz_agc_x500_nadir',
                              description='己方 PX4 gz 机型：默认 gz_agc_x500_nadir（带正下视深度相机）；'
                                          '可选 gz_agc_x500 / gz_x500 / gz_x500_mono_cam。'),
        *fidelity_launch_arguments(),
        DeclareLaunchArgument('agent_port', default_value='8888'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='是否自动 configure/activate 空中节点'),
        DeclareLaunchArgument('target_source', default_value='gt_adapter',
                              description='契约 /agc/target/source（目标源）：'
                                          'gt_adapter | none（air_fusion 已退役；none 用于无目标源的流程验证）'),
        DeclareLaunchArgument('seed', default_value='0',
                              description='实验随机种子（注入 PX4 GPS 仿真；原 air_perception 已于 2026-11-06 退役）'),
        DeclareLaunchArgument('world_map', default_value='',
                              description='地图几何，留空时使用地图登记默认项'),
        # ADR-0038：PX4 就绪门（等实体存在 + gz create 服务）的墙钟上界；
        # 就绪即启动，不空等——本参数只表达"愿意等多久"。
        DeclareLaunchArgument('px4_ready_timeout_s', default_value='240.0',
                              description='PX4 就绪门墙钟上界（s；就绪即启动，不是等待时长）'),
        DeclareLaunchArgument('air_follower_algorithm', default_value='radial_standoff',
                              description='空中目标跟随参考算法标识（ADR-0031）'),
        DeclareLaunchArgument('air_controller_plugin', default_value='agc_control/LqrController',
                              description='空中位置环控制器插件名（agc_control，ADR-0004）'),
    ]

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'agc_root', default_value=EnvironmentVariable('AGC_ROOT', default_value=''),
        description='包含 toolchain/ 的工作区根，默认用 AGC_ROOT 或当前目录'))
    ld.add_action(DeclareLaunchArgument('px4_run_root', default_value='',
                                       description='PX4 可写运行根，留空创建临时目录'))
    for a in declared:
        ld.add_action(a)
    ld.add_action(OpaqueFunction(function=_generate))
    return ld
