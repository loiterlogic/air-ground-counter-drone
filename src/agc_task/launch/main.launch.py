#!/usr/bin/env python3

"""main —— 顶层统一入口（ADR-0020；backend 参数化单一入口）。

一条 `ros2 launch` 按 `backend` 组装场景：
 * backend:=lightweight（默认）—— 轻量栈：include `skeleton.launch.py`（世界 + 桥 + 感知 +
 地面链路 + 任务层 scenario_reset/task_manager/run_logger）+ `link_loss_gate` + `link_loss_monitor`；
 **无** PX4 / 空中链路。
 * backend:=full —— 双 PX4 整链：`world_bringup` + `perception_bringup` + `ground_bringup`
    (command_source=rl) + 2×uXRCE-DDS Agent（8888/8889）+ 己方 PX4(实例0) + 目标机 PX4(实例1, attach)
 + 空中链路 4 节点 + `lifecycle_manager_air` + 任务层 5 节点 + `target_driver`。
 full 亦支持 `entities:=target` 和 `entities:=air`，用于目标运动与感知验证。

场景配置解析（base/registry/carriers 加载、carrier 校验、参数合并、轴断言、manifest 生成）
**配置文件**在共享模块 `agc_task.composition`；本入口不含重复解析逻辑。约束类信息
（参数入口 / 唯一执行口 / 命名空间 / 硬约束）**只引用不复述**——约束条文见 `docs/adr/0020-package-boundaries-and-runtime-topology.md`。

用法：
  ros2 launch agc_task main.launch.py backend:=lightweight world_map:=empty_field
  ros2 launch agc_task main.launch.py backend:=full entities:=target target_motion:=linear
"""

import json
import os
import secrets
import shutil
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from agc_air.control_launch import air_control_actions
from agc_control import DEFAULT_ODOM_CLOCK_SKEW_TOLERANCE_S
from agc_sim.launch_gates import start_after_gate
from agc_sim.render_fidelity import INHERIT_FIDELITY, NADIR_SIM_MODEL
from agc_sim.step_mode import STEP_MODES, resolve_sim_rtf, resolve_start_paused
from agc_sim.px4_runtime import (
    agent_environment, instance_process, own_model_environment, px4_source_dir,
    toolchain_root, workspace_root,
)

from agc_task.px4_launch import prepare_px4_environment, px4_startup_gates
from agc_task.scene_geometry import geometry_z_tops
from agc_task.composition import (
    BACKENDS,
    COMPAT_FIDELITY_PRESET,
    EVALUATION_PRESETS,
    FIDELITY_PRESETS,
    WARMUP_INSTANCE,
    admit_fleet_observation,
    allocate_fleet_resources,
    apply_flight_altitude_params,
    apply_spawn_layout,
    apply_target_motion_override,
    assertions,
    build_manifest,
    compose_params,
    derive_px4_sim_seed,
    fidelity_launch_arguments,
    fidelity_launch_values,
    resolve_fidelity_preset,
    fidelity_world_arguments,
    fleet_layout,
    fleet_manifest_block,
    fleet_spawn_poses,
    legacy_fleet_spec,
    load_fleet_spec,
    load_scene,
    load_spawn_layout,
    merge_air_params,
    own_uav_pose_string,
    parse_own_pose,
    resolve_air_algorithms,
    resolve_ground_algorithms,
    spawn_args,
    spawn_layout_sha256,
    validate_fleet_spawns,
    write_air_params,
    write_manifest,
    write_temp_params,
)


def _compose(context, *args, **kwargs):
    """顶层组装：解析输入 → 按 backend 分派（两个 backend 的**参数拼装**都在 `composition`）。"""
    ctx = _resolve(context)
    if ctx['backend'] == 'lightweight':
        root_arg = LaunchConfiguration('agc_root').perform(context)
        actions = _compose_lightweight(ctx, workspace_root(root_arg))
    else:
        actions = _compose_full(ctx, toolchain_root(LaunchConfiguration('agc_root').perform(context)))
    actions.append(Node(package='agc_task', executable='system_error_monitor', output='screen',
                        parameters=[{'use_sim_time': ctx['use_sim_time'], 'ground': ctx['ground'],
                                     'own_air': ctx['own'], 'target_px4': ctx['backend'] == 'full',
                                     'target_perception': ctx['target_source'] == 'gt_adapter'}]))
    actions.extend(_viz_actions(ctx))
    return actions


def _resolve(context):
    task_share = get_package_share_directory('agc_task')
    perc_share = get_package_share_directory('agc_perception')
    sim_share = get_package_share_directory('agc_sim')
    # backend:=full 才用，但在这里**统一解析**：两个 backend 的 ctx 形状一致，
    # 避免下游 `ctx['air_share']` 在 lightweight 下 KeyError（shape 不一致是最难查的坑）。
    air_share = get_package_share_directory('agc_air')
    ground_share = get_package_share_directory('agc_ground')
    use_sim_time = LaunchConfiguration('use_sim_time')

    def selected(name):
        value = LaunchConfiguration(name).perform(context)
        return None if value == INHERIT_FIDELITY else value

    entities = LaunchConfiguration('entities').perform(context)
    gz_args = selected('gz_args')
    fidelity = resolve_fidelity_preset(
        selected('fidelity_preset'), backend=selected('backend'), gz_args=gz_args,
        viz=selected('viz'), step_mode=selected('step_mode'),
        car_enable_lidar=selected('car_enable_lidar'), px4_sim_model=selected('px4_sim_model'),
        entities=entities, **fidelity_launch_values(context, inherit=True))
    backend = fidelity['backend']
    if gz_args is None:
        prefix = '-s -r -v 3 --headless-rendering' if fidelity['headless'] else '-r -v 3'
        gz_args = prefix  # world_bringup appends the effective world
    gui_render_backend = LaunchConfiguration('gui_render_backend').perform(context)
    command_source = LaunchConfiguration('command_source').perform(context)
    planner = LaunchConfiguration('planner').perform(context)
    tracker = LaunchConfiguration('trajectory_tracker').perform(context)
    air_follower = LaunchConfiguration('air_follower').perform(context)
    air_controller = LaunchConfiguration('air_controller').perform(context)
    # 安全层执行开关（ADR-0045 (k)）：'true'/'false' 字符串 → bool。
    # 缺省/空 = true（现行行为逐值不变）。
    _se = (LaunchConfiguration('safety_enforce').perform(context) or '').strip().lower()
    safety_enforce = _se != 'false'
    if command_source == 'rl_external' and not (backend == 'full' and entities == 'all' and safety_enforce):
        raise ValueError('rl_external requires full, entities=all and safety_enforce=true')
    if (planner or tracker) and command_source != 'rl':
        raise RuntimeError('工作台规划和跟踪算法只适用于主导航实现')
    # 两个 backend 的目标源均为 gt_adapter。
    _ts = LaunchConfiguration('target_source').perform(context)
    target_source = _ts if _ts else BACKENDS[backend]['target_source']
    # ADR-0022 P1 两臂（研究）：空 = 不覆盖。非法值在解析期拒绝，避免跑到半程才失真。
    research_arm = (LaunchConfiguration('research_arm').perform(context) or '').strip()
    if research_arm not in ('', 'coop', 'noncoop'):
        raise RuntimeError(
            "research_arm 只接受 '' | coop | noncoop，实际：%r" % research_arm)
    # 训练视图开关——显式设置时按 seed 随机化出生位（spawn 流）；缺省 None 不改既有行为。
    # ：`spawn_randomize` 已删除（服务已结档的 训练视图，见路线分支治理 5.3）。
    spawn_randomize = None
    # P2 v3（ADR-0022）：`goal_follow_target` 覆盖——true = 任务目标跟随**感知目标**
    # （A 与 B 同源 `/agc/targets`）；空/缺省 = 沿用场景值（不改既有场景语义）。
    _gf = LaunchConfiguration('goal_follow_target').perform(context)
    goal_follow_target = None if _gf in (None, '', 'None') else (str(_gf).lower() in ('1', 'true', 'yes'))
    scene = LaunchConfiguration('scene').perform(context)
    seed = int(LaunchConfiguration('seed').perform(context))
    # 显式地图优先，留空由 load_scene 取运行配置里的默认值。
    world_map = LaunchConfiguration('world_map').perform(context).strip()

    # ---- 视觉定位路径已于 退役（用户裁定）----
    # 原 `perception_path` ∈ {truth, vision} / `vision_detector` / `detector_backend` 三个
    # launch 参数及其互斥校验已删除：项目不做目标识别，目标位置**始终由真值给出**
    # （ADR-0009 (a2)）。`/agc/targets` 的发布者此后**恒为 `gt_adapter`**（air_fusion 亦已退役）。
    info = load_scene(task_share, sim_share, scene, seed, world_map=world_map)
    ground = entities == 'all'
    own = backend == 'full' and entities != 'target'
    target_gate = LaunchConfiguration('target_gate', default='off').perform(context)
    if target_gate == 'on' and not (own and target_source == 'gt_adapter'):
        raise ValueError('target_gate:=on requires backend:=full, own-air odometry and gt_adapter')
    # PX4's target-only allocation still expects a valid own-model fallback, but it never spawns it.
    px4_sim_model = fidelity['px4_sim_model'] or NADIR_SIM_MODEL
    car_lidar = fidelity['car_enable_lidar']
    fleet_path = LaunchConfiguration('fleet_spec').perform(context).strip()
    layout_path = LaunchConfiguration('spawn_layout').perform(context).strip()
    step_mode = fidelity['step_mode']
    sim_rtf = resolve_sim_rtf(LaunchConfiguration('sim_rtf').perform(context), step_mode)
    start_paused = resolve_start_paused(LaunchConfiguration('start_paused').perform(context), step_mode)
    isolate_bridge = LaunchConfiguration('isolate_gz_bridge').perform(context) == 'true'
    split_control_bridge = LaunchConfiguration('split_control_bridge').perform(context) == 'true'
    if isolate_bridge and backend != 'full':
        raise RuntimeError('isolate_gz_bridge currently requires full backend')
    if split_control_bridge and (backend != 'full' or isolate_bridge):
        raise RuntimeError('split_control_bridge requires full backend without isolate_gz_bridge')
    experimental = (command_source == 'rl_external' or not safety_enforce or bool(research_arm)
                    or split_control_bridge)
    candidate_variant = (command_source != 'rl' or start_paused or sim_rtf != 1.0
                         or bool(planner or tracker or air_follower or air_controller))
    if experimental or gui_render_backend != 'auto' or (
            fidelity['fidelity_preset'] in EVALUATION_PRESETS and candidate_variant):
        fidelity['acceptance_tier'] = 'non_acceptance'
    use_clock = use_sim_time.perform(context).strip().lower() in ('true', '1')
    specs = (load_fleet_spec(fleet_path) if fleet_path else legacy_fleet_spec(
        backend, entities, own_nadir=px4_sim_model == NADIR_SIM_MODEL, car_lidar=car_lidar))
    ground_algos = resolve_ground_algorithms(
        command_source, planner=planner, trajectory_tracker=tracker,
        task_share=task_share, entities=entities)
    air_algos = resolve_air_algorithms(
        air_follower=air_follower, air_controller=air_controller,
        task_share=task_share, own_present=own)
    if research_arm:
        if not (ground and own and target_source == 'gt_adapter'):
            raise RuntimeError('P1 研究臂要求 full、entities:=all 及 gt_adapter')
        if air_algos['air_follower_algorithm'] != 'radial_standoff':
            raise RuntimeError('P1 研究臂要求 radial_standoff 跟随器')
    info['runtime'] = {
        'entities': entities,
        'command_source': command_source,
        'fidelity_profile': fidelity,
        **({'bridge_topology': ('split_control' if split_control_bridge else
                               'standalone' if isolate_bridge else 'shared_perception')}
           if backend == 'full' else {}),
        'spawned': (['target_uav'] + (['own_uav'] if own else [])
                    + (['agc_car'] if ground else [])),
        'planner': ground_algos['planner'],
        'planner_algorithm': ground_algos['planner_algorithm'],
        'planner_mode': ground_algos['planner_mode'],
        'trajectory_tracker': ground_algos['trajectory_tracker'],
        'tracker_algorithm': ground_algos['tracker_algorithm'],
        'tracker_mode': ground_algos['tracker_mode'],
        'air_follower': air_algos['air_follower'],
        'air_follower_algorithm': air_algos['air_follower_algorithm'],
        'air_controller': air_algos['air_controller'],
        'air_controller_plugin': air_algos['air_controller_plugin'],
    }

    # `target_motion:=` CLI 覆盖（`--escape`）：必须在 **load_scene 之后、两个 backend 分支之前**
    # 一次性对齐「生效参数 / 声明轴 / 承载者」三处，否则启动期断言
    # `target_motion_effective_equals_declared` 会拿旧声明轴（s04=static）比新生效值
    # （epicycle）→ 拒绝运行，且 manifest 的 declared_axes / carriers
    # 会如实写成 static 而实际跑 epicycle，证据链失真。空串 = 不覆盖，既有场景语义逐值不变。
    target_motion = (LaunchConfiguration('target_motion').perform(context) or '').strip()
    apply_target_motion_override(info, info['carriers'], target_motion, backend)
    observer = (admit_fleet_observation(
        specs, backend=backend, entities=entities, command_source=command_source, step_mode=step_mode,
        target_motion=info['axes']['target_motion'], target_source=target_source, use_sim_time=use_clock)
        if fleet_path else None)
    if observer and LaunchConfiguration('px4_own_pose').perform(context).strip():
        raise RuntimeError('fleet observation uses spawn_layout, not px4_own_pose')
    if observer:
        if LaunchConfiguration('start_paused').perform(context) == 'true':
            raise RuntimeError('fleet observation requires an advancing realtime simulation clock')
        if not car_lidar:
            raise RuntimeError('lightweight does not override the existing car LiDAR settings')
        # The car remains the existing one, including its real sensor selection and execution port.
        specs = (observer, *[spec for spec in legacy_fleet_spec(backend, car_lidar=car_lidar)
                             if spec.role != 'own_uav'])
    local_ds = _local_discovery_server()
    warmup = own and LaunchConfiguration('px4_warmup').perform(context) == 'true'
    allocations = {row.spec.agent_id: row for row in allocate_fleet_resources(
        specs, seed, agent0_port=LaunchConfiguration('agent0_port').perform(context),
        agent1_port=LaunchConfiguration('agent1_port').perform(context), own_sim_model=px4_sim_model,
        discovery_port=local_ds[1] if local_ds else None,
        reserved_models=[ob['id'] for ob in info['geometry'].get('obstacles', ())], warmup_enabled=warmup)}
    if observer:
        info['runtime']['spawned'].append(allocations[observer.agent_id].gazebo_model)

    # ---------------- 出生布局**配置文件** ----------------
    # 车 / 目标 / 己方机的出生位只从 `config/spawn_layout.yaml` 取一次，再派生四处：
    # ① 世界 spawn（world_bringup 的 car_x/car_y/target_x/target_y —— 覆盖 car.yaml/target.yaml 缺省）；
    # ② 复位位置（scenario_reset 的同一组参数——由下方 apply_spawn_layout 显式覆盖）；
    # ③ 同一出生位派生 PX4_GZ_MODEL_POSE 与空中节点的 ENU 原点；
    # ④ 出生净空校验坐标（scenario_reset.own_uav_x/y 由 ③ 派生，见 compose_params）。
    # 显式 launch 参数（px4_own_pose）仍可覆盖 ③（保留旧的覆盖能力），但**不再默默取默认值 0,0,0.2**。
    # ADR-0037：出生位是**地图属性**——按 `info['world_map']`（已解析生效值，非空串）取
    # `spawn_layout.per_map.<map>` 覆盖；未登记的地图使用顶层缺省布局。
    layout = load_spawn_layout(task_share, path=layout_path or None,
                               world_map=info['world_map'], sim_share=sim_share)
    layout_sha256 = spawn_layout_sha256(task_share, path=layout_path or None)
    if observer:
        layout = fleet_layout(layout, specs)
    elif layout.get('fleet_spawns'):
        raise RuntimeError('fleet_spawns requires an explicit admitted fleet_spec')
    own_pose_override = (LaunchConfiguration('px4_own_pose').perform(context) or '').strip()
    own_pose = own_uav_pose_string(layout, override=own_pose_override, exact=bool(observer))
    # 实际生效的己方机位姿（**解析一次**，供净空校验 / manifest / 断言三处共用）。
    # 非法或非有限值 → 拒绝运行（不再 WARN 后按 layout 兜底：兜底会让"声明"与"实际"悄悄分叉）。
    effective_own = parse_own_pose(own_pose, layout)
    print('[w6] spawn_layout=%s sha256=%s car=(%g,%g) target=(%g,%g) own=(%s) [%s]'
          % (layout['source'], layout_sha256[:16], layout['car']['x'], layout['car']['y'],
             layout['target']['x'], layout['target']['y'], own_pose,
             effective_own['source']))


    return {
        'task_share': task_share, 'sim_share': sim_share, 'perc_share': perc_share,
        'air_share': air_share, 'ground_share': ground_share,
        'use_sim_time': use_sim_time, 'gz_args': gz_args,
        'gui_render_backend': gui_render_backend,
        'backend': backend, 'command_source': command_source,
        'fidelity': fidelity, 'sim_rtf': sim_rtf, 'start_paused': start_paused,
        'target_source': target_source, 'target_gate': target_gate, 'research_arm': research_arm,
        'spawn_randomize': spawn_randomize,
        'entities': entities, 'ground': ground, 'own': own,
        'ground_algo_args': ground_algos['launch_args'],
        'air_algo_overrides': air_algos['air_param_overrides'],
        'evidence_config_dir': LaunchConfiguration('evidence_config_dir').perform(context),
        'goal_follow_target': goal_follow_target, 'scene': scene, 'seed': seed,
        # 安全层**执行开关**（ADR-0045 (k)）：透传给 ground_bringup 与 run_logger。
        # 单一来源（本 launch 参数），不在两处各写一个布尔。
        'safety_enforce': safety_enforce,
        'world_map': world_map, 'px4_sim_model': px4_sim_model,
        'allocations': allocations, 'fleet_path': fleet_path, 'observer': observer,
        'warmup': warmup, 'local_ds': local_ds, 'isolate_bridge': isolate_bridge,
        'split_control_bridge': split_control_bridge,
        'info': info, 'layout': layout, 'layout_sha256': layout_sha256,
        'own_pose': own_pose, 'effective_own': effective_own, 'context': context,
        # 复位就绪门的上界（**地图属性**；由调用方显式给，缺省沿用 config 默认）
        'startup_reset_max_attempts': _opt_int(
            LaunchConfiguration('startup_reset_max_attempts').perform(context)),
        'startup_reset_timeout_s': _opt_float(
            LaunchConfiguration('startup_reset_timeout_s').perform(context)),
    }


def _local_discovery_server():
    """若环境指向本机回环 ROS_DISCOVERY_SERVER，返回 (host, port, server_id)。"""
    raw = os.environ.get('ROS_DISCOVERY_SERVER', '').strip()
    if not raw:
        return None
    for idx, entry in enumerate(p.strip() for p in raw.split(';')):
        if not entry or ':' not in entry:
            continue
        host, port_s = entry.rsplit(':', 1)
        if host not in ('127.0.0.1', 'localhost'):
            return None
        try:
            port = int(port_s)
        except ValueError:
            return None
        if 1024 <= port <= 65535:
            return ('127.0.0.1', port, idx)
        return None
    return None


def _discovery_server_actions(ds):
    """启动原生 Discovery Server，避免 CLI 包装器退出后遗留子进程。"""
    if ds is None:
        return []
    host, port, sid = ds
    return [
        ExecuteProcess(
            cmd=['fast-discovery-server', '-i', str(sid), '-l', host, '-p', str(port)],
            output='screen',
        ),
    ]


def _fleet_spawn_evidence(ctx, merged, effective_spawn, px4_root=None):
    info = ctx['info']
    allocations = tuple(ctx['allocations'].values())
    specs = tuple(row.spec for row in allocations)
    effective_spawn['own_uav'] = ctx['effective_own']
    poses = fleet_spawn_poses(specs, ctx['layout'], effective_spawn)
    observer = ctx['observer']
    pairs = []
    if observer:
        reset = merged['scenario_reset']
        if reset.get('spawn_randomize'):
            raise RuntimeError('fleet observation does not support randomized resets')
        pairs = validate_fleet_spawns(specs, poses, reset, info['geometry'], ctx['sim_share'])
        origin = poses[observer.agent_id]
        # Reuse the existing fixed-vehicle clearance reservation; no new
        # set_pose calls, air reset commands, or task air-present flag.
        reset.update(own_uav_present=True, own_uav_x=origin['x'], own_uav_y=origin['y'])
    local_ds = ctx['local_ds']
    info['fleet'] = fleet_manifest_block(
        allocations, poses, observation=bool(observer), spec_path=ctx['fleet_path'] or None,
        pair_clearance=pairs, discovery_port=local_ds[1] if local_ds else None, px4_root=px4_root)
    return poses


def _fleet_observer_actions(ctx, pose):
    observer = ctx['observer']
    model = ctx['allocations'][observer.agent_id].gazebo_model
    gate = ExecuteProcess(
        cmd=['python3', os.path.join(ctx['sim_share'], 'scripts', 'startup_gate.py'),
             '--name', 'fleet_observer_gate', '--timeout-s',
             LaunchConfiguration('fleet_observer_timeout_s'),
             '--await', f'entity:agc_world:{model}'], output='screen')
    actions = air_control_actions(
        ctx['sim_share'], [], ctx['use_sim_time'], air_backend='kinematic_uav',
        namespace=observer.namespace, base_frame=observer.base_frame, observation_only=True,
        parameter_overrides={'takeoff_controller': [{
            'origin_xyz_m': [pose[axis] for axis in ('x', 'y', 'z')], 'origin_yaw_rad': pose['yaw'],
        }]})
    return start_after_gate(gate, actions, 'fleet observer entity')


def _compose_lightweight(ctx, agc_root):
    """backend:=lightweight 的 actions —— 参数拼装全部经 `composition`，本函数只组装 actions。"""
    info, backend = ctx['info'], ctx['backend']
    task_share, sim_share = ctx['task_share'], ctx['sim_share']
    scene, seed = ctx['scene'], ctx['seed']
    merged = compose_params(info['base'], info['sc'], backend, seed,
                            geometry=info['geometry'],
                            spawn_randomize=ctx['spawn_randomize'],
                            goal_follow_target=ctx['goal_follow_target'],
                            startup_reset_max_attempts=ctx['startup_reset_max_attempts'],
                            startup_reset_timeout_s=ctx['startup_reset_timeout_s'])
    # ADR-0007：高度随地图派生注入（任务侧）。必须在 compose_params 之后、
    # assertions 之前——与 apply_air_geometry 的时序纪律同款。
    apply_flight_altitude_params(merged, info)
    # 出生位注入（场景覆盖优先；否则用布局配置文件），返回值即世界 spawn 的唯一来源。
    effective_spawn = apply_spawn_layout(merged, ctx['layout'], info['sc'])
    world_spawn_args = spawn_args(effective_spawn)
    poses = _fleet_spawn_evidence(ctx, merged, effective_spawn)
    observer_actions = []
    if ctx['observer']:
        name = ctx['observer'].agent_id
        world_spawn_args['fleet_observer_spawns'] = json.dumps([{
            'model': ctx['allocations'][name].gazebo_model, **poses[name],
        }], allow_nan=False)
        observer_actions = _fleet_observer_actions(ctx, poses[name])
    tmp = write_temp_params(merged, backend, scene, seed, fidelity=ctx['fidelity'])
    asserts = assertions(scene, merged, info, sim_share=sim_share, layout=ctx['layout'],
                         effective_spawn=effective_spawn, effective_own=ctx['effective_own'])
    manifest_path = write_manifest(
        build_manifest(backend, info, merged, asserts, sim_share=sim_share,
                       layout=ctx['layout'], layout_sha256=ctx['layout_sha256'],
                       own_pose=ctx['own_pose'], effective_spawn=effective_spawn,
                       effective_own=ctx['effective_own']),
        backend, scene, seed)
    _copy_runtime_config(ctx, tmp, manifest_path)
    return [
        *_discovery_server_actions(ctx['local_ds']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(task_share, 'launch', 'skeleton.launch.py')),
            launch_arguments=dict({
                'params_file': tmp,
                'gz_args': ctx['gz_args'],
                **fidelity_world_arguments(ctx['fidelity']),
                'car_enable_lidar': str(ctx['fidelity']['car_enable_lidar']).lower(),
                'gui_render_backend': ctx['gui_render_backend'],
                'run_id_override': LaunchConfiguration('run_id_override'),
                'use_sim_time': ctx['use_sim_time'],
                'world_obstacles': info['world_obstacles'],
                'world_map': info['world_map'],
                'step_mode': ctx['fidelity']['step_mode'],
                'sim_rtf': str(ctx['sim_rtf']),
                'start_paused': str(ctx['start_paused']).lower(),
                'step_default_dt_s': LaunchConfiguration('step_default_dt_s'),
                # 复位就绪门的上界（缺省值来自本节声明，与 config 默认一致）
                'startup_reset_max_attempts': LaunchConfiguration(
                    'startup_reset_max_attempts'),
                'startup_reset_timeout_s': LaunchConfiguration(
                    'startup_reset_timeout_s'),
                # `sensors_file` 已于 随 `perception` 轴退役，不再透传。
                # 障碍先验 / 地图几何由**配置文件派生**（不再读 agc_perception 包内副本）
                'obstacles_file': info['obstacles_file'],
                'map_file': info['derived_map_file'],
                # （实验产物规范）：世界模型文件（run_logger 记 sha256）单一注入
                'world_file': info['world_file'],
                'scene_manifest_file': manifest_path,
                'agc_root': str(agc_root),
                # ：安全层开关透传（缺省 true；false = 无 shield 对照臂，纯仿真）
                # （P1）：观测来源——**用已解析的 `target_source`**（含 backend 能力表回退），
                # **不**直接透传 `LaunchConfiguration('target_source')`：后者在未显式给出时为
                # **空串**，会**覆盖** perception_bringup 的默认值 → gt_adapter 不发布
                # 「不发布 /agc/targets」→ 任务无目标 → TIMEOUT（轻量栈回归）。
                'target_source': ctx['target_source'],
                'command_source': ctx['command_source'],
                'core_replay_trace_path': LaunchConfiguration('core_replay_trace_path'),
                'safety_trace_path': LaunchConfiguration('safety_trace_path'),
                 'clock_skew_tolerance_s': LaunchConfiguration('clock_skew_tolerance_s'),
                **ctx['ground_algo_args'],
            }, **world_spawn_args).items(),
        ),
        *observer_actions,
        # 链路中断作用包络（地面侧，无需 PX4）：行为级距离门，只发布包络
        Node(package='agc_task', executable='link_loss_gate',
             name='link_loss_gate',
             parameters=[tmp, {'use_sim_time': ctx['use_sim_time']}], output='screen'),
        Node(package='agc_task', executable='link_loss_monitor', name='link_loss_monitor',
             parameters=[tmp, {'use_sim_time': ctx['use_sim_time']}], output='screen'),
    ]


def _full_params(ctx, px4_root):
    """backend:=full 的参数与证据准备（**不组装 actions**）；返回 dict 供 action 组装使用。"""
    info, backend = ctx['info'], ctx['backend']
    sim_share, scene, seed = ctx['sim_share'], ctx['scene'], ctx['seed']
    own_uav_x, own_uav_y = ctx['effective_own']['x'], ctx['effective_own']['y']
    merged = compose_params(info['base'], info['sc'], backend, seed, (own_uav_x, own_uav_y),
                            geometry=info['geometry'],
                            spawn_randomize=ctx['spawn_randomize'],
                            goal_follow_target=ctx['goal_follow_target'],
                            startup_reset_max_attempts=ctx['startup_reset_max_attempts'],
                            startup_reset_timeout_s=ctx['startup_reset_timeout_s'])
    # ADR-0007：高度随地图派生注入（任务侧：巡航高度 / 链路中断包络 / 起飞完成判据）。
    # 时序纪律：compose_params 之后、apply_spawn_layout / assertions 之前。
    apply_flight_altitude_params(merged, info)
    if not ctx['ground']:
        merged['target_driver']['validation_entities'] = ctx['entities']
        validation_id = LaunchConfiguration('run_id_override').perform(ctx['context'])
        validation_id = validation_id or secrets.token_hex(12)
        merged['target_driver']['validation_run_id'] = validation_id
        info['runtime']['validation_run_id'] = validation_id
    # 出生位注入（场景覆盖优先；否则用布局配置文件），返回值即世界 spawn 的唯一来源。
    effective_spawn = apply_spawn_layout(merged, ctx['layout'], info['sc'])
    world_spawn_args = spawn_args(effective_spawn)
    _fleet_spawn_evidence(ctx, merged, effective_spawn, px4_root)
    if ctx['command_source'] != 'rl':
        merged['task_manager']['ground_controller_name'] = {
            'baseline': 'agc_ground', 'rl_external': 'rl_external',
        }[ctx['command_source']]
    running_params = merged if ctx['ground'] else {'target_driver': merged['target_driver']}
    tmp = write_temp_params(running_params, backend, scene, seed, fidelity=ctx['fidelity'])

    # 空中链路节点参数 = air.yaml 基参 + 场景覆盖 + 几何/高度派生（唯一合并入口在 composition）。
    air_merged = merge_air_params(ctx['air_share'], info['sc'].get('params'),
                                  info['geometry'], sim_share=sim_share)
    for node_name, overrides in (ctx.get('air_algo_overrides') or {}).items():
        air_merged.setdefault(node_name, {}).update(overrides)
    arm = ctx['research_arm']
    if arm:
        tracker_params = air_merged['trajectory_tracker']
        if not tracker_params.get('safety', {}).get('enabled', True):
            raise RuntimeError('P1 研究臂要求启用空中自避障')
        tracker_params.update(observe_yaw_mode='track', hold_before_tracking=True)
        air_merged['standoff_follower']['ground_approach_cue_enabled'] = arm == 'coop'
        info['research_arm'] = arm
        info['runtime']['ground_safety_enforce'] = ctx['safety_enforce']
        info['runtime']['air_safety_enforce'] = True
    if ctx['entities'] == 'air':
        air_merged['takeoff_controller']['release_at_hover'] = True
    air_tmp = write_air_params(air_merged, backend, scene, seed)

    # + 断言（含空中安全列表 == 配置文件）在 air 合并后做；不符即拒绝运行。
    # 同时断言「复位位置 == 世界 spawn」（两侧同源于 effective_spawn）。
    asserts = assertions(scene, merged, info, air_merged, sim_share=sim_share,
                         layout=ctx['layout'], effective_spawn=effective_spawn,
                         effective_own=ctx['effective_own'])
    manifest_path = write_manifest(
        build_manifest(backend, info, merged, asserts, sim_share=sim_share,
                       layout=ctx['layout'], layout_sha256=ctx['layout_sha256'],
                       own_pose=ctx['own_pose'], effective_spawn=effective_spawn,
                       effective_own=ctx['effective_own'], air_merged=air_merged,
                       cli_observe_yaw_mode='',
                       # 视觉定位路径已于 退役：manifest 不再带路径/平面/后端字段
                       perception_path='truth',
                       vision_plane=None,
                       detector_backend=None),
        backend, scene, seed)
    _copy_runtime_config(ctx, tmp, manifest_path, air_tmp if ctx['own'] else None)
    return {'merged': merged, 'tmp': tmp, 'air_merged': air_merged,
            'air_tmp': air_tmp, 'manifest_path': manifest_path,
            'world_spawn_args': world_spawn_args, 'effective_spawn': effective_spawn}


def _copy_runtime_config(ctx, params, manifest, air_params=None):
    if not ctx['evidence_config_dir']:
        return
    directory = Path(ctx['evidence_config_dir'])
    directory.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(manifest, directory / 'scene_manifest.json')
    shutil.copyfile(params, directory / 'params_applied.yaml')
    if air_params:
        shutil.copyfile(air_params, directory / 'air_params_applied.yaml')


def _compose_full(ctx, agc_root):
    """backend:=full 的 actions —— 参数拼装经 composition，PX4 env 经 `prepare_px4_environment`，本函数只组装。"""
    info = ctx['info']
    sim_share, perc_share, ground_share = ctx['sim_share'], ctx['perc_share'], ctx['ground_share']
    seed = ctx['seed']
    use_sim_time = ctx['use_sim_time']

    e = prepare_px4_environment(ctx, agc_root)
    p = _full_params(ctx, e['px4_root'])
    tmp, air_tmp = p['tmp'], p['air_tmp']
    manifest_path = p['manifest_path']
    world_spawn_args = p['world_spawn_args']
    target_cruise = float(info['flight_altitude']['target_cruise_m'])
    highest_obstacle = max(geometry_z_tops(info['geometry'], sim_share), default=0.0)
    target_floor = target_cruise - 0.8
    if not highest_obstacle + 0.25 < target_floor:
        raise RuntimeError('target occlusion fallback overlaps the obstacle height envelope')

    px4_root, resources = e['px4_root'], e['resources']
    own_model_env = own_model_environment(ctx['px4_sim_model'], resources, sim_share)
    agent_bin = e['agent_bin']
    agent_env = agent_environment(agent_bin)
    own = ctx['allocations'].get('own_uav')
    target = ctx['allocations']['target']
    target_cmd, target_cwd = instance_process(e['px4_bin'], px4_root, target.spec.px4_instance)

    common = [tmp, {'use_sim_time': use_sim_time,
                    'scene_manifest_file': manifest_path, 'params_file': tmp}]
    origin_xyz = [ctx['effective_own'][axis] for axis in ('x', 'y', 'z')]
    air_common = [air_tmp, {'use_sim_time': use_sim_time, 'origin_xyz_m': origin_xyz}]

    # 己方 PX4（实例 0）：standalone，自 spawn 本仓机型（默认带正下视相机）。
    # ADR-0038：启动由就绪门驱动（实体已在世界中 + DDS 发现图已稳定），不再是 25 s 盲等。
    own_px4 = None
    if own is not None:
        own_cmd, own_cwd = instance_process(e['px4_bin'], px4_root, own.spec.px4_instance or None)
        own_px4 = ExecuteProcess(
            cmd=own_cmd, cwd=own_cwd,
            additional_env=dict({
                'GZ_SIM_RESOURCE_PATH': resources,
                'PX4_GZ_STANDALONE': '1', 'PX4_GZ_WORLD': 'agc_world',
                # 己方机型由 launch 参数单一设置（默认 gz_agc_x500_nadir = 带相机）。
                # 目标机（实例 1，attach）仍固定 gz_x500——它不参与视觉链路。
                # 本仓机型（默认 nadir / 旧 gz_agc_x500）由 own_model_env 注入
                # PX4_SYS_AUTOSTART=4001 + 本仓 models 资源路径；显式选 gz_x500 时该 dict 为空。
                'PX4_SIM_MODEL': ctx['px4_sim_model'], 'PX4_GZ_MODEL_POSE': ctx['own_pose'],
                # 己方实例绑 agent0 端口（显式，与目标机的 agent1 端口对称，配置文件）
                'PX4_UXRCE_DDS_PORT': str(own.spec.uxrce_port),
                'PX4_UXRCE_DDS_NS': own.px4_dds_namespace,
                'AGC_PX4_SIM_SEED': str(own.px4_seed),
            }, **own_model_env), output='screen')

    # 目标机 PX4（实例 1）：attach 已生 `target_uav`。
    # ADR-0038：启动条件由**真实就绪事件**给出（见下方 `px4_startup_gates`），不再是 35 s 盲等。
    # 仍保留 `target_px4_delay_s` 作为**可选下限**（默认 0 = 不额外等待），仅供
    # 极端负载下人工加保险；正确性不依赖它。
    target_px4 = ExecuteProcess(
        cmd=target_cmd, cwd=target_cwd,
        additional_env={
            'GZ_SIM_RESOURCE_PATH': resources,
            'PX4_GZ_STANDALONE': '1', 'PX4_GZ_WORLD': 'agc_world',
            'PX4_SIM_MODEL': 'gz_x500', 'PX4_GZ_MODEL_NAME': target.gazebo_model,
            # （uXRCE 实体创建失败排障）：按实例注入 **独立 agent 端口**——rcS 支持
            # `PX4_UXRCE_DDS_PORT` 覆盖（`uxrce_dds_client start -p $uxrce_dds_port`）。此前两实例
            # 都用默认 8888（8889 空置）→ 单 agent 承双客户端，约 1 s 的客户端实体创建超时更易触发
            # `create entities failed: participant: 255`（own 实例无 odom / 不收 arm）。
            'PX4_UXRCE_DDS_PORT': str(target.spec.uxrce_port),
            'PX4_UXRCE_DDS_NS': target.px4_dds_namespace,
            'AGC_PX4_SIM_SEED': str(target.px4_seed),
        }, output='screen')

    # ADR-0027：sacrificial SIH warmup——只创建 participant，不参与任务。
    # `timeout` 保证它在 own PX4 启动前后被收回；warmup 自身失败不影响 own PX4。
    warmup_action = None
    if e['warmup_enable'] and ctx['own']:
        warmup_cmd, warmup_cwd = instance_process(e['px4_bin'], px4_root, WARMUP_INSTANCE)
        warmup_action = TimerAction(period=e['warmup_delay_s'], actions=[ExecuteProcess(
            cmd=['timeout', ('%.1f' % e['warmup_timeout_s'])] + warmup_cmd,
            cwd=warmup_cwd,
            additional_env={
                'GZ_SIM_RESOURCE_PATH': resources,
                'PX4_SIMULATOR': 'sihsim', 'PX4_SIM_MODEL': 'none',
                'PX4_UXRCE_DDS_PORT': str(own.spec.uxrce_port),
                'PX4_UXRCE_DDS_NS': f'px4_{WARMUP_INSTANCE}',
                'AGC_PX4_SIM_SEED': str(derive_px4_sim_seed(seed, WARMUP_INSTANCE)),
            }, output='screen')])

    local_ds = ctx['local_ds']
    perception_container = '' if ctx['isolate_bridge'] else 'agc_perception_container'
    control_container = 'agc_control_bridge_container' if ctx['split_control_bridge'] else ''
    lock_env = {'AGC_PX4_ETC_DIR': str(px4_root / 'etc'),
                'AGC_PX4_LOCK_YAML': str(Path(ctx['task_share']) / 'config' / 'px4_failsafe_lock.yaml')}
    if local_ds is not None:
        # Discovery Server 模式下令 PX4 走 Custom participant("px4_participant")，
        # 由 MicroXRCEAgent 加载 XML profile 接入 Discovery Server 与 16 MB SHM。
        lock_env['AGC_UXRCE_DDS_PTCFG'] = '2'
    agent_refs = []
    if local_ds is not None:
        profile_xml = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '').strip()
        if profile_xml and os.path.isfile(profile_xml):
            agent_refs = ['-r', profile_xml]

    lock = ExecuteProcess(
        cmd=['bash', str(agc_root / 'scripts' / 'tools' / 'lock_px4_failsafe_params.sh')],
        additional_env=lock_env, output='screen')
    actions = [
        *_discovery_server_actions(ctx['local_ds']),
        # PX4 模型库须先入资源路径：world_bringup 生成 `target_uav` 时 merge `model://x500`
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resources),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim_share, 'launch', 'world_bringup.launch.py')),
            launch_arguments=dict({
                'gz_args': ctx['gz_args'], 'use_sim_time': use_sim_time,
                'nadir_model_active': 'true' if ctx['fidelity']['nadir_active'] else 'false',
                **fidelity_world_arguments(ctx['fidelity']),
                'target_controlled': 'true',
                'perception_container_name': perception_container,
                 'control_container': control_container,
                'spawn_car': 'true' if ctx['ground'] else 'false',
                'car_enable_lidar': str(ctx['fidelity']['car_enable_lidar']).lower(),
                # / ADR-0021：GUI 渲染后端由单一 launch 参数下发（auto | software）。
                'gui_render_backend': ctx['gui_render_backend'],
                # 按障碍轴选择世界（none 生成不含任何障碍的世界）
                'world_obstacles': info['world_obstacles'],
                'world_map': info['world_map'],
                'step_mode': ctx['fidelity']['step_mode'],
                'sim_rtf': str(ctx['sim_rtf']),
                'start_paused': str(ctx['start_paused']).lower(),
                'step_default_dt_s': LaunchConfiguration('step_default_dt_s'),
                'step_require_map': LaunchConfiguration('step_require_map') if ctx['ground'] else 'false',
                'step_map_max_lag_s': LaunchConfiguration('step_map_max_lag_s'),
            }, **world_spawn_args,
                **{'spawn_verify_timeout_s': LaunchConfiguration(
                    'spawn_verify_timeout_s')}).items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(perc_share, 'launch', 'perception_bringup.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'clock_skew_tolerance_s': LaunchConfiguration('clock_skew_tolerance_s'),
                 'entities': ctx['entities'],
                # ：`target_source` 恒为 gt_adapter（air_fusion 退役）；仍保留透传口，
                # 因为 gt_adapter 用该参数决定自己是否发布 `/agc/targets`。
                # ：`sensors_file` / `perception` 轴已退役，不再透传。
                'target_source': ctx['target_source'],
                # 障碍先验 / 地图几何由**配置文件派生**（不再读 agc_perception 包内副本）
                'obstacles_file': info['obstacles_file'],
                'target_gate': ctx['target_gate'],
                'map_file': info['derived_map_file'],
                'target_occlusion_floor_m': str(target_floor),
                'target_container': perception_container,
                 'control_container': control_container,
                'obstacle_sources': LaunchConfiguration('obstacle_sources'),
                # 视觉定位路径已于 退役（`perception_path` / `target_plane_z_m` /
                # `obstacles_source` 的 vision 特判一并删除）。`/agc/targets` 的发布者恒为 gt_adapter。
            }.items()),
        *([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ground_share, 'launch', 'ground_bringup.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time,
                                'command_source': ctx['command_source'],
                                'step_mode': ctx['fidelity']['step_mode'],
                               'clock_skew_tolerance_s': LaunchConfiguration('clock_skew_tolerance_s'),
                                 'trace_path': LaunchConfiguration('safety_trace_path'),
                               # 安全层执行开关（ADR-0045 (k)）：true=正常链路中断；false=只判定不执行。
                              'safety_enforce': 'true' if ctx['safety_enforce'] else 'false',
                              **ctx['ground_algo_args'],
                              }.items())] if ctx['ground'] else []),
        # Standalone uXRCE agent per allocated PX4 vehicle; SIH warmup reuses own's agent.
        *(ExecuteProcess(cmd=[agent_bin, 'udp4', '-p', str(row.spec.uxrce_port), *agent_refs],
                         additional_env=agent_env, output='screen')
          for row in ctx['allocations'].values() if row.spec.uxrce_port is not None),
    ]

    # ---- ADR-0038：PX4 启动由**真实就绪事件**驱动，不再是 25 s / 35 s 盲等 ----
    #
    # 旧的固定延时解决的是两个**真实**约束，但它们都不是"时间"：
    # ① own PX4 必须等 gz 世界就绪（否则 PX4 的 gz_bridge 找不到世界 / 无法 spawn 模型）；
    # ② 两个 uXRCE 参与者的创建**不得并发**（并发会让 agent 侧 participant 创建落入长尾，
    #    PX4 侧 1 s 硬预算超时 → `create entities failed: participant: 255`）。
    # 现在两者都由可观测信号表达：① 车/目标**已在世界中**（gz `scene/info` 实查）；
    # ② 目标机 PX4 等**己方 PX4 原始链路**新鲜（`/fmu/out/vehicle_odometry`，不经 lifecycle）。
    actions.extend(_target_actions(ctx, common, target_px4))
    sitl_actions = px4_startup_gates(ctx, e, own_px4, target_px4)
    if warmup_action is not None:
        sitl_actions.append(warmup_action)
    actions.extend(start_after_gate(lock, sitl_actions, 'PX4 参数注入'))
    if ctx['own']:
        actions.extend(_air_actions(ctx, air_common))
    if ctx['ground']:
        actions.extend(_task_actions(ctx, common, agc_root))
    return actions


def _air_actions(ctx, air_common):
    context = ctx['context']
    timeout = str(int(float(LaunchConfiguration('air_lifecycle_timeout_s').perform(context))))
    actions = air_control_actions(
        ctx['sim_share'], air_common, ctx['use_sim_time'], timeout=timeout,
        odom_window_s=LaunchConfiguration('air_odom_window_s', default='3.0').perform(context))
    if LaunchConfiguration('air_lifecycle_prewarm').perform(context).lower() == 'true':
        prewarm = Path(get_package_prefix('agc_air')) / 'lib' / 'agc_air' / 'air_lifecycle_prewarm'
        actions.insert(0, ExecuteProcess(
            cmd=['timeout', '-k', '5', '45', str(prewarm), 'px4_adapter', 'takeoff_controller',
                 'trajectory_tracker', 'standoff_follower'], output='screen'))
    return actions


def _task_actions(ctx, common, agc_root):
    actions = []
    info = ctx['info']
    for exe in ('scenario_reset', 'task_manager', 'run_logger', 'link_loss_gate', 'link_loss_monitor'):
        # run_logger 另注入世界模型文件路径（记 sha256 作工具链 / 世界身份）
        extra = ([{'world_file': info['world_file']}] if exe == 'run_logger' else [])
        if exe == 'task_manager':
            extra.append({'core_replay_trace_path': ParameterValue(
                LaunchConfiguration('core_replay_trace_path'), value_type=str)})
        if exe == 'run_logger':
            # 该标签只是**声明**；run_logger 以安全层状态里观测到的 `enforced` 为准
            # （两者不一致时产物按观测值写）。见 ADR-0045 (k)。
            extra = extra + [{'shield_layer_enabled': ctx['safety_enforce']}]
            # （裁定 α+，）：**写盘根显式派生自 agc_root**。
            # 原来这两个键在 `base.yaml` 里写死绝对路径，而 `run_logger.cpp` 的
            # C++ 节点默认声明也是同一字面量 → 克隆到别处跑时评测产物**写回原仓库**
            # （summary 落原工作区，克隆侧
            # terminal_explanation 报"未取得本轮 summary"）。
            # launch 参数在 yaml 之后生效 → 这里的值**覆盖** yaml 与 C++ 默认值。
            # `git_root` 也必须传：漏了它，summary 里的 git 身份仍读主仓。
            _agc_root = str(agc_root)
            extra = extra + [{
                'experiments_root': os.path.join(_agc_root, 'experiments'),
                'git_root': _agc_root,
            }]
            # 视觉定位路径已于 退役：以下四个键**保留并恒写固定值**。
            # 为什么保留而不删：`summary.json` 是对外产物 schema，历史 run 都带这些键；
            # 删键会让新旧 run 不可直接对比（ADR-0009「证据必须可区分」的反面要求——
            # **schema 不得漂移**）。值恒为 `truth` / `none` / 空串，不再由 launch 参数驱动。
            extra = extra + [{
                'perception_path': 'truth',
                'detector_backend': 'none',
                'vision_model_id': 'none',
                'vision_model_name': '',
                'vision_model_version': '',
                'vision_model_sha256': '',
            }]
            # ADR-0022：参考链的来源**如实登记**——决定 primary DV 能否被读作感知改善。
            extra = extra + [{'target_source': ctx['target_source']}]
            # ADR-0020： 并行时 run_logger 的默认 run_id 只到秒 + 随机后缀，
            # 同秒启动的两个 worker 会撞同一 run 目录（ 20261025...-091552-6372）。
            # episode_runner 在 worker 模式下注入含 worker id 的唯一 override。
            _rid = LaunchConfiguration('run_id_override').perform(ctx['context'])
            if _rid:
                extra = extra + [{'run_id_override': _rid}]
        params = common + extra
        actions.append(Node(package='agc_task', executable=exe, name=exe,
                            parameters=params, output='screen'))
    return actions


def _target_actions(ctx, common, target_px4):
    actions = []
    # 目标机驱动：**就绪依赖**（事件驱动）替代绝对时间盲计时——目标机 PX4 进程 start 即起
    # target_driver；其自身已就绪门控（无 odom 先 no-op），故无需再叠加延时。
    actions.append(RegisterEventHandler(
        OnProcessStart(target_action=target_px4, on_start=[
            Node(package='agc_task', executable='target_driver', name='target_driver',
                 parameters=common, output='screen')])))

    # ---- ：目标机"是否真的起飞"的启动期守卫 ----
    # 病灶（s04 抬高度 run `20261103-093912` ）：`target_driver` 的 odom 订阅 QoS 漏
    # `TRANSIENT_LOCAL` → 与 PX4 writer 不兼容 → 静默收不到 odom → 永不 ARM → 目标停地面
    # → 卡 AIR_SEARCH 三分钟，**全程无任何错误日志**。
    # （更正：当时把它归因为"垂直差 14 m > 量程 12 m ⇒ 感知恒盲"，该**诊断特征
    # 已失效**——量程改为 30.0 后 √(26.17²+14²)=29.68 m 仍在量程内（余量 0.32 m），
    # 目标停地面时感知照样有航迹，只是钉在地面不动。**因此本守卫不能省**：它是唯一
    # 能在启动期把"目标没起飞"大声报出来的机制。）
    # 故用真值 gt_z 做**独立**守卫：未起飞就大声报 + 非零退出。
    # 阈值为**地图派生巡航高度的一半**（不在此写死第二份高度配置文件）；仅 full 后端有意义
    # （lightweight 不起空中链路，`own_uav_present=false`，目标也不由 PX4 驱动）。
    _fa_guard = (ctx['info'].get('flight_altitude') or {})
    _tgt_cruise = float(_fa_guard.get('target_cruise_m') or 2.0)
    actions.append(Node(
        package='agc_task', executable='target_takeoff_guard', name='target_takeoff_guard',
        parameters=[{
            'target_gt_topic': '/agc/gt/target_uav',
            'result_topic': '/agc/task/target_takeoff',
            'min_takeoff_alt_m': round(_tgt_cruise * 0.5, 3),
            # 标定：目标机从 launch 到"真正 Armed 并开始爬升"落在 **110 s 量级**
            # ——EKF 收敛 + uXRCE 会话 + driver 首帧 odom + 反复 ARM 重试，
            # `Armed by external command` 在 tw≈110 s。原 60 s 会在这个正常时序**之前**判死
            # （超时点比 ARM 成功早约 6 s），把"还没到"误报成"不会起飞"。
            # 放宽到 150 s：仍拦得住真正卡死（odom 永不到），又不与正常启动竞争。
            # ADR-0038 起 PX4 启动改由就绪门驱动（不再有 +25/+35 s 错峰），本值仍是**任务级**
            # 上界（等的是 ARM 与爬升，不是进程启动）；若整链就绪门预算整体调整，本值须同步复核。
            'startup_timeout_s': 150.0,
            'rate_hz': 10.0,
            'use_sim_time': ctx['use_sim_time'],
        }],
        output='screen'))

    # 叠加层只由顶层 _viz_actions 注册；静态 TF 与渲染模式无关。

    return actions

def _viz_actions(ctx):
    """演示叠加层：**GUI 纯场景 + RViz 语义层**（用户裁定）。

 `viz:=true` 时起 `viz_markers`（把 targets/obstacles转成
 `visualization_msgs/MarkerArray`）+ `rviz2`（用 `config/agc_demo.rviz` 固定布局）。
 缺省 false → 既有时序与行为**完全不变**。

 为什么不在 Gazebo GUI 里叠加：本机 `ros_gz_bridge` 不映射 `visualization_msgs`，
 叠加只能静态内联或自写桥（不可复现），而 RViz 原生支持 OccupancyGrid / Path /
 LaserScan / MarkerArray。
    """
    if not ctx['fidelity']['viz']:
        return []
    context = ctx['context']
    from ament_index_python.packages import get_package_share_directory
    rviz_cfg = os.path.join(get_package_share_directory('agc_task'), 'config', 'agc_demo.rviz')
    # 机体 mesh 的资源根：与 Gazebo 场景**同一份** PX4 模型目录（不复制资产）。
    # 派生自 agc_root 的 toolchain 路径；目录不在时 viz_markers 自行回退几何体。
    root = workspace_root(LaunchConfiguration('agc_root').perform(context))
    _px4_dir = px4_source_dir(root)
    return [
        Node(package='agc_task', executable='viz_markers', name='viz_markers',
             parameters=[{'use_sim_time': True,
                          'world_map': LaunchConfiguration('world_map'),
                          'px4_models_dir': os.path.join(_px4_dir, 'Tools', 'simulation',
                                                         'gz', 'models')}], output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}], output='screen'),
    ]


def _opt_int(text):
    """空串 → None（**不覆盖** config 默认值）；否则 int。非法值拒绝运行。"""
    t = (text or '').strip()
    if not t:
        return None
    try:
        return int(t)
    except ValueError:
        raise RuntimeError('startup_reset_max_attempts 必须是整数，实际：%r' % text)


def _opt_float(text):
    """空串 → None（**不覆盖** config 默认值）；否则 float。非法值拒绝运行。"""
    t = (text or '').strip()
    if not t:
        return None
    try:
        return float(t)
    except ValueError:
        raise RuntimeError('startup_reset_timeout_s 必须是数字，实际：%r' % text)


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'backend', default_value=INHERIT_FIDELITY,
        choices=[INHERIT_FIDELITY, *BACKENDS],
        description='后端：lightweight（轻量栈，无 PX4）| full（双 PX4 整链）'))
    ld.add_action(DeclareLaunchArgument(
        'fidelity_preset', default_value=INHERIT_FIDELITY,
        description='保真预设：' + ' | '.join(FIDELITY_PRESETS)
        + f'；兼容：{COMPAT_FIDELITY_PRESET}；inherit=既有拓扑缺省'))
    ld.add_action(DeclareLaunchArgument(
        'scene', default_value='custom',
        description='运行配置或功能验证预设（见 config/scenarios.yaml）'))
    ld.add_action(DeclareLaunchArgument(
        'entities', default_value='all', choices=['target', 'air', 'all'],
        description='生成实体：目标、双方无人机、三实体'))
    ld.add_action(DeclareLaunchArgument(
        'fleet_spec', default_value='',
        description='Optional fleet YAML; only lightweight read-only observation is admitted'))
    ld.add_action(DeclareLaunchArgument(
        'spawn_layout', default_value='',
        description='Optional spawn layout YAML (including fleet_spawns); empty uses package default'))
    ld.add_action(DeclareLaunchArgument(
        'fleet_observer_timeout_s', default_value='330.0',
        description='Wall-clock bound for the explicitly selected observer to appear in Gazebo'))
    ld.add_action(DeclareLaunchArgument(
        'isolate_gz_bridge', default_value='false', choices=['true', 'false'],
        description='Full fault-test topology: run ros_gz_bridge outside the perception container'))
    ld.add_action(DeclareLaunchArgument(
        'split_control_bridge', default_value='false', choices=['true', 'false'],
        description='Full non-acceptance topology: separate clock, odom and command intent from perception'))
    ld.add_action(DeclareLaunchArgument(
        'planner', default_value='',
        description='地面路径规划算法（留空取 ground_algorithms.yaml 默认值）'))
    ld.add_action(DeclareLaunchArgument(
        'trajectory_tracker', default_value='',
        description='地面轨迹跟踪算法（留空取 ground_algorithms.yaml 默认值）'))
    ld.add_action(DeclareLaunchArgument(
        'air_follower', default_value='',
        description='空中目标跟随算法（留空取 air_algorithms.yaml 默认值，仅 full 生效）'))
    ld.add_action(DeclareLaunchArgument(
        'air_controller', default_value='',
        description='空中位置环控制器算法（留空取 air_algorithms.yaml 默认值，仅 full 生效）'))
    # 安全层**执行开关**（ADR-0045 (k)）：不是"启用/停用安全层"——判定恒开、执行可关。
    # 关闭时诊断照发、唯一执行口透传原值，仅供算法评估，产物标 not_deployable。
    ld.add_action(DeclareLaunchArgument(
        'safety_enforce', default_value='true', choices=['true', 'false'],
        description='安全层执行开关：true=正常链路中断（限速/停车）；'
                    'false=只判定不执行（评估臂，不可部署）'))
    ld.add_action(DeclareLaunchArgument('evidence_config_dir', default_value=''))
    ld.add_action(DeclareLaunchArgument(
        'core_replay_trace_path', default_value='', description='任务核心离线回放 trace；空为关闭'))
    ld.add_action(DeclareLaunchArgument(
        'safety_trace_path', default_value='', description='地面安全层离线回放 trace；空为关闭'))
    ld.add_action(DeclareLaunchArgument('seed', default_value='0',
                                        description='episode 种子（run_logger 记录 + spawn 生成）'))
    ld.add_action(DeclareLaunchArgument(
        'world_map', default_value='',
        description='地图覆盖，留空时由运行配置决定，可用地图见地图说明书'))
    ld.add_action(DeclareLaunchArgument(
        'run_id_override', default_value='',
        description='ADR-0020：run_logger run_id 覆盖（多 worker 唯一性；空=默认生成）'))
    ld.add_action(DeclareLaunchArgument(
        'command_source', default_value='rl', choices=['rl', 'baseline', 'rl_external'],
        description='命令源（互斥）：rl | baseline | rl_external（full 外部采样，强制安全层）'))
    # 训练视图——按 seed 随机化出生位；缺省空（不改既有 行为）。
    # 清退：`spawn_randomize`（训练视图）已删除。
    # 清退：`shield` 主链开关已删除——**安全层恒定启用**。
    # 无 shield 消融臂属 研究（ADR-0022 已结档），须在临时脚本里自带参数，
    # 不得在主链开"关安全层"的口子（演示/验收永远不该关）。
    ld.add_action(DeclareLaunchArgument(
        'target_source', default_value='',
        description='观测来源覆盖（空=用 backend 能力表值，恒为 gt_adapter；air_fusion 已退役）'))
    ld.add_action(DeclareLaunchArgument(
        'obstacle_sources', default_value='',
        description='map_adapter 障碍地图源覆盖（空=沿用 perception.yaml；'
                    '可选逗号分隔 nadir_projection,car_lidar | car_lidar | nadir_projection）'))
    ld.add_action(DeclareLaunchArgument(
        'target_gate', default_value='off', choices=['off', 'on'],
        description='目标采样策略：off=真值直通，on=解析几何门控（full 且有己方机）'))
    ld.add_action(DeclareLaunchArgument(
        'research_arm', default_value='',
        description='P1 研究臂：coop=共享地面里程计；noncoop=独立跟随；空=常规运行'))
    # ---- 用户裁定清退的路线分支（见 docs/conventions/路线分支治理.md 5.3）----
    # `observe_yaw_mode` / `air_tracking_ref` / `standoff_safe_max` 三个 launch 参数已删除：
    # * 前两者服务已结档的 对照实验（ADR-0022: P1 inconclusive / P2 falsified）；
    # * `standoff_safe_max` 是零调用方的死参数。
    # 偏航模式与站距带此后**只由 `air.yaml` 配置文件**决定（不再有 run 级覆盖口）。
    # 研究复跑若需要旧行为，改 `air.yaml` 或研究脚本自带的参数文件，**不得**在主链开回覆盖口。
    # `goal_follow_target` **不属于**上述清退集合：它是任务语义参数（目标移动时任务目标是否
    # 跟随，ADR-0001 / ADR-0013），见路线分支治理 5.1 台账「不删」。s02/s03 等活跃场景依赖
    # 场景值；本覆盖口空 = 沿用场景值（不改既有场景语义）。 修复：此前清退时
    # 误删本声明而 `_compose` 仍引用，导致 ros2 launch 解析期抛
    # `launch configuration 'goal_follow_target' does not exist`，整链无法启动。
    ld.add_action(DeclareLaunchArgument(
        'goal_follow_target', default_value='',
        description='任务目标是否跟随感知目标（任务语义参数，非路线分支）：'
                    '空=沿用场景值；true=跟随 /agc/targets；false=固定任务目标'))
    ld.add_action(DeclareLaunchArgument(
        'target_motion', default_value='',
        description='目标运动覆盖：空=场景默认；static|linear|maneuver|epicycle|irregular'))
    # 世界 spawn 的门限（**上界，不是延时**：实体一出现就继续）。
    #
    # **为什么必须能调**：`dense_map` 有数百个障碍（ADR-0037 时 620、ADR-0037 起 486），
    # `create` 服务会连续超时约 50 s 后才恢复应答 ——  620 个障碍下 `agc_car` 在 +68 s 才确认
    # （`yard` 只需 +23 s）。
    # `world_bringup` 自身的默认值是 60 s，而此前 `main.launch.py` **不转发**它，
    # 于是"换到更大的图"没有任何入口能把门限放宽，只能随机启动失败。
    # 默认值沿用 world_bringup 的 60 s（不改既有行为）；大图由调用方显式调大。
    ld.add_action(DeclareLaunchArgument(
        'spawn_verify_timeout_s', default_value='60.0',
        description='每个实体创建后等待其出现在 scene/info 的上界（墙钟秒）；'
                    '就绪即继续、不空等。密障碍地图（如 dense_map）需调大'))
    # 场景复位就绪门（**上界，不是延时**）。
    #
    # **为什么必须能调**：`scenario_reset` 的失败条件是
    # `attempts >= startup_reset_max_attempts_ || elapsed >= startup_reset_timeout_s_`，
    # 默认 60 次 × 1 s = 60 s **先触发**，`startup_reset_timeout_s`（120 s）从未被用满。
    # 于是"按超时调"实际调不动 —— 这是两个上界口径不一致导致的隐藏上限。
    # `dense_map`（数百个障碍）实体上线需 90 s+（该取自 620 个障碍的版本），
    # 60 s 必然失败。
    # 两个都暴露出来，调用方按需同时放大。
    ld.add_action(DeclareLaunchArgument(
        'startup_reset_max_attempts', default_value='60',
        description='场景复位就绪门最多尝试次数（每次 startup_reset_period_ms）；'
                    '与 startup_reset_timeout_s 取**先到者**'))
    ld.add_action(DeclareLaunchArgument(
        'startup_reset_timeout_s', default_value='120.0',
        description='场景复位就绪门的时间上界（秒）；与次数上界取先到者'))
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='true'))
    ld.add_action(DeclareLaunchArgument('clock_skew_tolerance_s',
                                       default_value=DEFAULT_ODOM_CLOCK_SKEW_TOLERANCE_S))
    ld.add_action(DeclareLaunchArgument(
        'gz_args', default_value=INHERIT_FIDELITY,
        description='gz sim 参数（加 -s 可无头）'))
    ld.add_action(DeclareLaunchArgument(
        'step_mode', default_value=INHERIT_FIDELITY, choices=[INHERIT_FIDELITY, *STEP_MODES],
        description='仿真步进模式：realtime（实时联调/GUI 验收，默认）| lockstep_sync（同步锁步加速）'))
    ld.add_action(DeclareLaunchArgument(
        'sim_rtf', default_value='auto',
        description='仿真 RTF 上限：auto（realtime=1.0，lockstep_sync=0.0 不限速）| 有限非负数值'))
    ld.add_action(DeclareLaunchArgument(
        'start_paused', default_value='auto', choices=['auto', 'true', 'false'],
        description='是否以暂停态启动 Gazebo（auto=false；显式 true 需配合 lockstep_sync）'))
    ld.add_action(DeclareLaunchArgument(
        'step_default_dt_s', default_value='0.1',
        description='lockstep_sync 模式下 /agc/sim/step 缺省单拍仿真步长（秒，默认 0.1=25 物理拍）'))
    ld.add_action(DeclareLaunchArgument(
        'step_require_map', default_value='true', choices=['true', 'false'],
        description='是否要求 full 地面锁步管线具备新鲜有效的导航地图'))
    ld.add_action(DeclareLaunchArgument(
        'step_map_max_lag_s', default_value='0.55',
        description='锁步导航地图最大仿真时间滞后（秒）'))
    ld.add_action(DeclareLaunchArgument(
        'viz', default_value=INHERIT_FIDELITY, choices=[INHERIT_FIDELITY, 'true', 'false'],
        description='演示叠加层：true = 启动 viz_markers 和 rviz2；直接 launch 缺省 false。'
                    '静态传感器 TF 由 world_bringup 独立发布。'))
    ld.add_action(DeclareLaunchArgument(
        'gui_render_backend', default_value='auto',
        choices=['auto', 'software'], description='渲染后端：auto（系统默认）| software'))
    ld.add_action(DeclareLaunchArgument(
        'px4_own_pose', default_value='',
        description='己方机 spawn 位（world ENU，逗号分隔；**空 = 取自出生布局文件** '
                    'config/spawn_layout.yaml 的 own_uav 段）。该字符串同时用作 '
                    'PX4_GZ_MODEL_POSE 与空中节点 origin_xyz_m（局部系原点），故"起飞参考"与'
                    '"净空校验坐标"不可能不一致。仅 backend:=full 生效。'))
    ld.add_action(DeclareLaunchArgument(
        'agent0_port', default_value='8888', description='uXRCE-DDS Agent 端口（仅 backend:=full）'))
    ld.add_action(DeclareLaunchArgument(
        'agent1_port', default_value='8889', description='uXRCE-DDS Agent 端口（仅 backend:=full）'))
    ld.add_action(DeclareLaunchArgument(
        'air_lifecycle_prewarm', default_value='false', choices=['true', 'false'],
        description='ADR-0038：可选空中 lifecycle 服务连接预热（默认 false；4 空中节点已合并至 '
                    'agc_air_container 单 Participant，正确性由 air_lifecycle_gate 承载）'))
    ld.add_action(DeclareLaunchArgument(
        'px4_warmup', default_value='false',
        description='ADR-0027：可选 sacrificial SIH warmup（true/false；默认 false——25/35 错峰已足够）'))
    ld.add_action(DeclareLaunchArgument(
        'px4_warmup_delay_s', default_value='5.0',
        description='ADR-0027：warmup PX4 启动延时（s；默认在 own PX4 之前完成首次 participant 创建）'))
    ld.add_action(DeclareLaunchArgument(
        'px4_warmup_timeout_s', default_value='6.5',
        description='ADR-0027：warmup PX4 运行上限（s；timeout 收回，不参与任务）'))
    ld.add_action(DeclareLaunchArgument(
        'own_px4_delay_s', default_value='0.0',
        description='己方 PX4 的**可选额外下限**（s；默认 0 = 不等）。启动时机由'
                    '「车/目标已在世界中」的就绪门决定（ADR-0038）；本参数仅供极端负载下加保险'))
    ld.add_action(DeclareLaunchArgument(
        'target_px4_delay_s', default_value='0.0',
        description='目标机 PX4 的**可选额外下限**（s；默认 0 = 不等）。启动时机由己方 '
                    '/agc/air/odom 新鲜决定（ADR-0038：两个 uXRCE 参与者永不并发创建）'))
    ld.add_action(DeclareLaunchArgument(
        'px4_graph_stable_hold_s', default_value='5.0',
        description='启动 PX4 前要求 ROS 图连续稳定多久（s）。这是旧的 own_px4_delay_s=25 '
                    '真正在保护的约束：发现图未平息时启动 PX4 会撞上 uXRCE participant '
                    '创建长尾（ADR-0027 / ADR-0038）'))
    ld.add_action(DeclareLaunchArgument(
        'px4_graph_stable_min_nodes', default_value='10',
        description='ROS 图稳定判据要求的最少节点数（低于此数视为图尚未建起来）'))
    ld.add_action(DeclareLaunchArgument(
        'px4_ready_timeout_s', default_value='240.0',
        description='己方 PX4 就绪门（等实体存在 + gz create 服务 + ROS 图稳定）的墙钟上界（s）'))
    ld.add_action(DeclareLaunchArgument(
        'air_link_timeout_s', default_value='120.0',
        description='目标机 PX4 就绪门（等己方 /agc/air/odom 新鲜）的墙钟上界（s）'))
    ld.add_action(DeclareLaunchArgument(
        'air_odom_window_s', default_value='3.0',
        description='空中 lifecycle 等待原始 odom 的新鲜度窗口；缩短仅供实测对照'))
    ld.add_action(DeclareLaunchArgument(
        'air_lifecycle_timeout_s', default_value='150.0',
        description='空中 lifecycle 就绪门（等 /agc/air/odom 新鲜 + lifecycle 服务可发现）'
                    '的墙钟上界（s）；就绪即 activate，不空等'))
    ld.add_action(DeclareLaunchArgument(
        'px4_run_root', default_value='',
        description='ADR-0020：PX4 每实例可写运行根（空=创建本次启动的临时目录）'))
    ld.add_action(DeclareLaunchArgument(
        'agc_root', default_value=EnvironmentVariable('AGC_ROOT', default_value=''),
        description='包含 toolchain/ 的工作区根，默认用 AGC_ROOT 或当前目录'))
    # 视觉定位路径已于 退役：`perception_path` / `vision_detector` /
    # `vision_model_*` / `detector_backend` 六个 launch 参数一并删除（项目不做目标识别，
    # 目标位置始终由真值给出，ADR-0009 (a2)）。summary.json 的对应键保留恒写固定值。
    ld.add_action(DeclareLaunchArgument(
        'px4_sim_model', default_value=INHERIT_FIDELITY,
        description='己方 PX4 gz 机型：默认 gz_agc_x500_nadir（带正下视深度相机）；'
                    '可选 gz_agc_x500 / gz_x500 / gz_x500_mono_cam。'))
    for action in fidelity_launch_arguments(inherit=True):
        ld.add_action(action)
    ld.add_action(DeclareLaunchArgument(
        'car_enable_lidar', default_value=INHERIT_FIDELITY, choices=[INHERIT_FIDELITY, 'true', 'false'],
        description='P0-1 消融开关：仅启停车载 3D GPU LiDAR 插件，保持地面车物理与规划/安全栈完整'))
    ld.add_action(OpaqueFunction(function=_compose))
    return ld
