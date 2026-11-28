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
**配置文件**在共享模块 `launch/composition.py`；本入口不含重复解析逻辑。约束类信息
（参数入口 / 唯一执行口 / 命名空间 / 硬约束）**只引用不复述**——约束条文见 `docs/adr/0020-package-boundaries-and-runtime-topology.md`。

用法：
  ros2 launch agc_task main.launch.py backend:=lightweight world_map:=empty_field
  ros2 launch agc_task main.launch.py backend:=full entities:=target target_motion:=linear
"""

import os
import secrets
import shutil
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import FindExecutable, LaunchConfiguration
from launch_ros.actions import Node

# 共享配置解析模块与本入口同目录（随包安装到 share/agc_task/launch）。
_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)
from scene_geometry import geometry_z_tops  # noqa: E402
from composition import (  # noqa: E402
    BACKENDS,
    apply_flight_altitude_params,
    apply_spawn_layout,
    apply_target_motion_override,
    assertions,
    build_manifest,
    compose_params,
    derive_px4_sim_seed,
    load_scene,
    load_spawn_layout,
    merge_air_params,
    own_uav_pose_string,
    parse_own_pose,
    px4_cmd,
    px4_paths,
    require_toolchain,
    resolve_air_algorithms,
    resolve_ground_algorithms,
    seed_px4_run_root,
    spawn_args,
    spawn_layout_sha256,
    write_air_params,
    write_manifest,
    write_temp_params,
)


def _compose(context, *args, **kwargs):
    """顶层组装：解析输入 → 按 backend 分派（两个 backend 的**参数拼装**都在 `composition`）。"""
    ctx = _resolve(context)
    if ctx['backend'] == 'lightweight':
        return _compose_lightweight(ctx)
    return _compose_full(ctx, Path(LaunchConfiguration('agc_root').perform(context)))


def _resolve(context):
    task_share = get_package_share_directory('agc_task')
    perc_share = get_package_share_directory('agc_perception')
    sim_share = get_package_share_directory('agc_sim')
    # backend:=full 才用，但在这里**统一解析**：两个 backend 的 ctx 形状一致，
    # 避免下游 `ctx['air_share']` 在 lightweight 下 KeyError（shape 不一致是最难查的坑）。
    air_share = get_package_share_directory('agc_air')
    ground_share = get_package_share_directory('agc_ground')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gz_args = LaunchConfiguration('gz_args')
    gui_render_backend = LaunchConfiguration('gui_render_backend')

    backend = LaunchConfiguration('backend').perform(context)
    # 命令源单一选择由本入口透传至 ground_bringup——
    # rl（RL 主控，默认）| baseline（Navfn + 自研 LQR 离线对照基线）| train（外部训练/评估适配层作命令源）。
    command_source = LaunchConfiguration('command_source').perform(context)
    entities = LaunchConfiguration('entities').perform(context)
    if entities != 'all' and backend != 'full':
        raise RuntimeError('实体子集验证需要 full 后端')
    planner = LaunchConfiguration('planner').perform(context)
    tracker = LaunchConfiguration('trajectory_tracker').perform(context)
    air_follower = LaunchConfiguration('air_follower').perform(context)
    air_controller = LaunchConfiguration('air_controller').perform(context)
    # 安全层执行开关（ADR-0045 (k)）：'true'/'false' 字符串 → bool。
    # 缺省/空 = true（现行行为逐值不变）。
    _se = (LaunchConfiguration('safety_enforce').perform(context) or '').strip().lower()
    safety_enforce = _se != 'false'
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
    if backend not in BACKENDS:
        raise RuntimeError(
            '未知 backend: %s（可用：%s）→ 拒绝运行' % (backend, list(BACKENDS)))
    scene = LaunchConfiguration('scene').perform(context)
    seed = int(LaunchConfiguration('seed').perform(context))
    # 显式地图优先，留空由 load_scene 取运行配置里的默认值。
    world_map = LaunchConfiguration('world_map').perform(context).strip()

    # ---- 视觉定位路径已于 退役（用户裁定）----
    # 原 `perception_path` ∈ {truth, vision} / `vision_detector` / `detector_backend` 三个
    # launch 参数及其互斥校验已删除：项目不做目标识别，目标位置**始终由真值给出**
    # （ADR-0009 (a2)）。`/agc/targets` 的发布者此后**恒为 `gt_adapter`**（air_fusion 亦已退役）。
    # 己方 PX4 gz 机型：默认 gz_agc_x500_nadir（带相机，平台基本能力）。
    px4_sim_model = (LaunchConfiguration('px4_sim_model').perform(context) or '').strip()
    if not px4_sim_model:
        raise RuntimeError(
            'px4_sim_model 不得为空（默认 gz_agc_x500_nadir）→ 拒绝运行')

    info = load_scene(task_share, sim_share, scene, seed, world_map=world_map)
    ground = entities == 'all'
    own = backend == 'full' and entities != 'target'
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

    # ---------------- 出生布局**配置文件** ----------------
    # 车 / 目标 / 己方机的出生位只从 `config/spawn_layout.yaml` 取一次，再派生四处：
    # ① 世界 spawn（world_bringup 的 car_x/car_y/target_x/target_y —— 覆盖 car.yaml/target.yaml 缺省）；
    # ② 复位位置（scenario_reset 的同一组参数——由下方 apply_spawn_layout 显式覆盖）；
    # ③ 己方机起飞参考（`own_uav_pose_string(layout)`，同一字符串既作 PX4_GZ_MODEL_POSE 又作 origin_pose）；
    # ④ 出生净空校验坐标（scenario_reset.own_uav_x/y 由 ③ 派生，见 compose_params）。
    # 显式 launch 参数（px4_own_pose）仍可覆盖 ③（保留旧的覆盖能力），但**不再默默取默认值 0,0,0.2**。
    # ADR-0037：出生位是**地图属性**——按 `info['world_map']`（已解析生效值，非空串）取
    # `spawn_layout.per_map.<map>` 覆盖；未登记的地图使用顶层缺省布局。
    layout = load_spawn_layout(task_share, world_map=info['world_map'], sim_share=sim_share)
    layout_sha256 = spawn_layout_sha256(task_share)
    own_pose_override = (LaunchConfiguration('px4_own_pose').perform(context) or '').strip()
    own_pose = own_uav_pose_string(layout, override=own_pose_override)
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
        'target_source': target_source, 'research_arm': research_arm,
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
        'info': info, 'layout': layout, 'layout_sha256': layout_sha256,
        'own_pose': own_pose, 'effective_own': effective_own, 'context': context,
        # 复位就绪门的上界（**地图属性**；由调用方显式给，缺省沿用 config 默认）
        'startup_reset_max_attempts': _opt_int(
            LaunchConfiguration('startup_reset_max_attempts').perform(context)),
        'startup_reset_timeout_s': _opt_float(
            LaunchConfiguration('startup_reset_timeout_s').perform(context)),
    }


def _compose_lightweight(ctx):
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
    tmp = write_temp_params(merged, backend, scene, seed)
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(task_share, 'launch', 'skeleton.launch.py')),
            launch_arguments=dict({
                'params_file': tmp,
                'gz_args': ctx['gz_args'],
                'use_sim_time': ctx['use_sim_time'],
                'world_obstacles': info['world_obstacles'],
                'world_map': info['world_map'],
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
                # ：安全层开关透传（缺省 true；false = 无 shield 对照臂，纯仿真）
                # （P1）：观测来源——**用已解析的 `target_source`**（含 backend 能力表回退），
                # **不**直接透传 `LaunchConfiguration('target_source')`：后者在未显式给出时为
                # **空串**，会**覆盖** perception_bringup 的默认值 → gt_adapter 不发布
                # 「不发布 /agc/targets」→ 任务无目标 → TIMEOUT（轻量栈回归）。
                'target_source': ctx['target_source'],
                'command_source': ctx['command_source'],
                **ctx['ground_algo_args'],
            }, **world_spawn_args).items(),
        ),
        # 链路中断作用包络（地面侧，无需 PX4）：行为级距离门，只发布包络
        Node(package='agc_task', executable='link_loss_gate',
             name='link_loss_gate',
             parameters=[tmp, {'use_sim_time': ctx['use_sim_time']}], output='screen'),
        Node(package='agc_task', executable='link_loss_monitor', name='link_loss_monitor',
             parameters=[tmp, {'use_sim_time': ctx['use_sim_time']}], output='screen'),
    ]


def _full_params(ctx, agc_root):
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
    running_params = merged if ctx['ground'] else {'target_driver': merged['target_driver']}
    tmp = write_temp_params(running_params, backend, scene, seed)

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


def _px4_env(ctx, agc_root):
    """PX4 工具链路径 / 可写运行根 / 机型 env / warmup 开关（**不组装 actions**）。"""
    px4_dir, px4_build, px4_bin = px4_paths(agc_root)
    # 启动前校验工具链二进制存在（缺失即拒启动，清晰报错）。
    _missing = require_toolchain(agc_root, px4_bin)
    if _missing:
        raise RuntimeError(
            '工具链缺失，拒绝启动：%s\n请确认 agc_root 指向固定项目根（默认 /home/chen/AGC）；'
            '亦可用 agc_root:=<path> 覆盖' % ', '.join(_missing))
    # （ADR-0020）：opt-in 每实例 PX4 可写运行根。空 = 既有共享 build（默认行为逐字不变）。
    # 非空时每实例独立 `-w` 目录 + worker 私有 `etc`（rcS 末段 source 本实例的 px4-rc.params）。
    px4_run_root = LaunchConfiguration('px4_run_root').perform(ctx['context']).strip()
    px4_root = Path(px4_run_root).resolve() if px4_run_root else None
    # 播种参数初态（ADR-0020：共享 build 只读，绝不回写）。
    seed_px4_run_root(px4_root, px4_build)
    gz_models = os.path.join(px4_dir, 'Tools', 'simulation', 'gz', 'models')
    gz_worlds = os.path.join(px4_dir, 'Tools', 'simulation', 'gz', 'worlds')

    # ---- ADR-0035：机载正下视相机机型（起为**默认**，相机是平台基本能力）----
    # 分割标签 → nadir_projection → /agc/obstacles → /agc/map 是感知地图唯一障碍来源，
    # 故默认机型即带相机，不再是 opt-in。`gz_agc_x500_nadir` 的模型资产在**本仓**
    # `install/agc_sim/share/agc_sim/models/agc_x500_nadir/`，不在 PX4 工具链里
    # （工具链只读，**禁止**加 airframe）。机型解析不改工具链，走两条既有机制：
    # ① `PX4_SYS_AUTOSTART=4001` —— rcS:41-44 的该分支**优先于**按 `PX4_SIM_MODEL` 文件名反查
    # （rcS:52-63），故 rcS 仍 source 官方 `4001_gz_x500`（旋翼/参数集与默认臂完全相同），
    # 而 `PX4_SIM_MODEL` 只用于 spawn 时给 gz 的模型名；
    # ② gz 侧按 `GZBridge.cpp:73-77` 的相对路径 `agc_x500_nadir/model.sdf` 解析，靠 gz 服务器
    # 的 `GZ_SIM_RESOURCE_PATH`（world_bringup 已把 `install/agc_sim/share/agc_sim/models`
    # 追加进去）。此处再把同一目录并入**己方 PX4 进程**的 env：standalone 下虽由 gz 服务器
    # 解析，但显式给出可避免将来改成自起 gz 时静默失效。
    # 两个**本仓机型**共用同一注入机制（本仓 models 资源路径 + PX4_SYS_AUTOSTART=4001
    # 让 rcS 仍 source 官方 `4001_gz_x500`，旋翼/参数集逐字不变），差别只在模型名：
    # `gz_agc_x500_nadir`（默认，带相机）与 `gz_agc_x500`（旧默认，纯视觉高亮球、无相机，
    # 仅用于复现历史 run）。显式选 PX4 官方 `gz_x500` 时不加路径、不注入 AUTOSTART，
    # rcS 走原「按名反查 4001_gz_x500」路径，行为与改动前逐字一致。
    nadir_sim_model = 'gz_agc_x500_nadir'
    highlight_sim_model = 'gz_agc_x500'
    own_repo_model = ctx['px4_sim_model'] in (nadir_sim_model, highlight_sim_model)
    own_px4_env_extra = {}
    if own_repo_model:
        own_px4_env_extra['GZ_SIM_RESOURCE_PATH'] = (
            gz_models + ':' + gz_worlds + ':' + os.path.join(ctx['sim_share'], 'models'))
        own_px4_env_extra['PX4_SYS_AUTOSTART'] = '4001'

    # ADR-0027（uXRCE 预热，可选）：own agent 的**首个** DDS participant 在发现图繁忙时可达
    # 1.5–4.9 s（> PX4 1 s 预算）。sacrificial SIH warmup 可让 agent 先付掉首次创建成本；
    # 但 A/B（A4 no-warmup 5/5 vs warmup 5/5）显示：**own 25 s 错峰后 warmup 不再必要**，
    # 故默认关闭；保留开关供极端负载 / 回退使用。warmup 自身允许 create entities failed。
    c = ctx['context']
    warmup_enable = LaunchConfiguration('px4_warmup').perform(c) == 'true'
    warmup_delay_s = float(LaunchConfiguration('px4_warmup_delay_s').perform(c))
    warmup_timeout_s = float(LaunchConfiguration('px4_warmup_timeout_s').perform(c))
    own_px4_delay_s = float(LaunchConfiguration('own_px4_delay_s').perform(c))
    target_px4_delay_s = float(LaunchConfiguration('target_px4_delay_s').perform(c))
    # ADR-0038：就绪门的墙钟上界（**不是**等待时长——就绪即通过）。
    px4_ready_timeout_s = float(LaunchConfiguration('px4_ready_timeout_s').perform(c))
    air_link_timeout_s = float(LaunchConfiguration('air_link_timeout_s').perform(c))
    return {
        'px4_dir': px4_dir, 'px4_build': px4_build, 'px4_bin': px4_bin, 'px4_root': px4_root,
        'gz_models': gz_models, 'gz_worlds': gz_worlds,
        'own_px4_env_extra': own_px4_env_extra,
        'warmup_enable': warmup_enable, 'warmup_delay_s': warmup_delay_s,
        'warmup_timeout_s': warmup_timeout_s, 'own_px4_delay_s': own_px4_delay_s,
        'target_px4_delay_s': target_px4_delay_s,
        'px4_ready_timeout_s': px4_ready_timeout_s, 'air_link_timeout_s': air_link_timeout_s,
        'agent0_port': LaunchConfiguration('agent0_port').perform(c),
        'agent1_port': LaunchConfiguration('agent1_port').perform(c),
        'agent_bin': str(Path(agc_root) / 'toolchain' / 'bin' / 'MicroXRCEAgent'),
    }


def _compose_full(ctx, agc_root):
    """backend:=full 的 actions —— 参数拼装经 composition，PX4 env 经 `_px4_env`，本函数只组装。"""
    info = ctx['info']
    sim_share, perc_share, ground_share = ctx['sim_share'], ctx['perc_share'], ctx['ground_share']
    seed = ctx['seed']
    use_sim_time = ctx['use_sim_time']

    p = _full_params(ctx, agc_root)
    tmp, air_tmp = p['tmp'], p['air_tmp']
    manifest_path = p['manifest_path']
    world_spawn_args = p['world_spawn_args']
    target_cruise = float(info['flight_altitude']['target_cruise_m'])
    highest_obstacle = max(geometry_z_tops(info['geometry'], sim_share), default=0.0)
    target_floor = target_cruise - 0.8
    if not highest_obstacle + 0.25 < target_floor:
        raise RuntimeError('target occlusion fallback overlaps the obstacle height envelope')

    e = _px4_env(ctx, agc_root)
    px4_build, px4_root = e['px4_build'], e['px4_root']
    gz_models, gz_worlds = e['gz_models'], e['gz_worlds']
    own_px4_env_extra = e['own_px4_env_extra']
    agent_bin, agent0_port, agent1_port = e['agent_bin'], e['agent0_port'], e['agent1_port']

    def _px4_cmd(instance=None):
        return px4_cmd(e['px4_bin'], px4_build, px4_root, instance)

    common = [tmp, {'use_sim_time': use_sim_time,
                    'scene_manifest_file': manifest_path, 'params_file': tmp}]
    # `origin_pose`：己方 PX4 局部系原点（世界 ENU）= 己方机 spawn 位姿（同一 launch 参数）；
    # px4_adapter（局部→世界）与 OffboardInterface（世界→局部 setpoint）共用该值。
    air_common = [air_tmp, {'use_sim_time': use_sim_time, 'origin_pose': ctx['own_pose']}]

    # 己方 PX4（实例 0）：standalone，自 spawn 本仓机型（默认带正下视相机）。
    # ADR-0038：启动由就绪门驱动（实体已在世界中 + DDS 发现图已稳定），不再是 25 s 盲等。
    own_px4 = ExecuteProcess(
        cmd=_px4_cmd(), cwd=px4_build,
        additional_env=dict({
            'GZ_SIM_RESOURCE_PATH': gz_models + ':' + gz_worlds,
            'PX4_GZ_STANDALONE': '1', 'PX4_GZ_WORLD': 'agc_world',
            # 己方机型由 launch 参数单一设置（默认 gz_agc_x500_nadir = 带相机）。
            # 目标机（实例 1，attach）仍固定 gz_x500——它不参与视觉链路。
            # 本仓机型（默认 nadir / 旧 gz_agc_x500）由 own_px4_env_extra 注入
            # PX4_SYS_AUTOSTART=4001 + 本仓 models 资源路径；显式选 gz_x500 时该 dict 为空。
            'PX4_SIM_MODEL': ctx['px4_sim_model'], 'PX4_GZ_MODEL_POSE': ctx['own_pose'],
            # 己方实例绑 agent0 端口（显式，与目标机的 agent1 端口对称，配置文件）
            'PX4_UXRCE_DDS_PORT': agent0_port,
            'AGC_PX4_SIM_SEED': str(derive_px4_sim_seed(seed, 0)),
        }, **own_px4_env_extra), output='screen')

    # 目标机 PX4（实例 1）：attach 已生 `target_uav`。
    # ADR-0038：启动条件由**真实就绪事件**给出（见下方 `_px4_startup_gates`），不再是 35 s 盲等。
    # 仍保留 `target_px4_delay_s` 作为**可选下限**（默认 0 = 不额外等待），仅供
    # 极端负载下人工加保险；正确性不依赖它。
    target_px4 = ExecuteProcess(
        cmd=_px4_cmd(1), cwd=px4_build,
        additional_env={
            'GZ_SIM_RESOURCE_PATH': gz_models + ':' + gz_worlds,
            'PX4_GZ_STANDALONE': '1', 'PX4_GZ_WORLD': 'agc_world',
            'PX4_SIM_MODEL': 'gz_x500', 'PX4_GZ_MODEL_NAME': 'target_uav',
            # （uXRCE 实体创建失败排障）：按实例注入 **独立 agent 端口**——rcS 支持
            # `PX4_UXRCE_DDS_PORT` 覆盖（`uxrce_dds_client start -p $uxrce_dds_port`）。此前两实例
            # 都用默认 8888（8889 空置）→ 单 agent 承双客户端，约 1 s 的客户端实体创建超时更易触发
            # `create entities failed: participant: 255`（own 实例无 odom / 不收 arm）。
            'PX4_UXRCE_DDS_PORT': agent1_port,
            'AGC_PX4_SIM_SEED': str(derive_px4_sim_seed(seed, 1)),
        }, output='screen')

    # ADR-0027：sacrificial SIH warmup——只创建 participant，不参与任务。
    # `timeout` 保证它在 own PX4 启动前后被收回；warmup 自身失败不影响 own PX4。
    warmup_action = None
    if e['warmup_enable'] and ctx['own']:
        warmup_action = TimerAction(period=e['warmup_delay_s'], actions=[ExecuteProcess(
            cmd=['timeout', ('%.1f' % e['warmup_timeout_s'])] + _px4_cmd(3),
            cwd=px4_build,
            additional_env={
                'GZ_SIM_RESOURCE_PATH': gz_models + ':' + gz_worlds,
                'PX4_SIMULATOR': 'sihsim', 'PX4_SIM_MODEL': 'none',
                'PX4_UXRCE_DDS_PORT': agent0_port,
                'AGC_PX4_SIM_SEED': str(derive_px4_sim_seed(seed, 3)),
            }, output='screen')])

    actions = [
        # （ADR-0015）：运行时 PX4 failsafe 参数锁定——须在 PX4 启动**之前**执行，
        # 写入 SITL 启动参数文件 `px4-rc.params`（由 rcS source），使每次 SITL 启动确定化。
        ExecuteProcess(
            cmd=['bash', str(agc_root / 'scripts' / 'tools' / 'lock_px4_failsafe_params.sh')],
            # 隔离模式下把锁定写入 worker 私有 etc（空 root 时保持既有共享 build 行为）。
            additional_env=({'AGC_PX4_ETC_DIR': str(px4_root / 'etc')}
                            if px4_root is not None else None),
            output='screen'),
        # PX4 模型库须先入资源路径：world_bringup 生成 `target_uav` 时 merge `model://x500`
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_models + ':' + gz_worlds),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim_share, 'launch', 'world_bringup.launch.py')),
            launch_arguments=dict({
                'gz_args': ctx['gz_args'], 'use_sim_time': use_sim_time,
                'target_controlled': 'true',
                'spawn_car': 'true' if ctx['ground'] else 'false',
                # / ADR-0021：GUI 渲染后端由单一 launch 参数下发（auto | d3d12 | software）。
                'gui_render_backend': ctx['gui_render_backend'],
                # 按障碍轴选择世界（none 生成不含任何障碍的世界）
                'world_obstacles': info['world_obstacles'],
                'world_map': info['world_map'],
            }, **world_spawn_args,
                **{'spawn_verify_timeout_s': LaunchConfiguration(
                    'spawn_verify_timeout_s')}).items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(perc_share, 'launch', 'perception_bringup.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'entities': ctx['entities'],
                # ：`target_source` 恒为 gt_adapter（air_fusion 退役）；仍保留透传口，
                # 因为 gt_adapter 用该参数决定自己是否发布 `/agc/targets`。
                # ：`sensors_file` / `perception` 轴已退役，不再透传。
                'target_source': ctx['target_source'],
                # 障碍先验 / 地图几何由**配置文件派生**（不再读 agc_perception 包内副本）
                'obstacles_file': info['obstacles_file'],
                'map_file': info['derived_map_file'],
                'target_occlusion_floor_m': str(target_floor),
                # 视觉定位路径已于 退役（`perception_path` / `target_plane_z_m` /
                # `obstacles_source` 的 vision 特判一并删除）。`/agc/targets` 的发布者恒为 gt_adapter。
            }.items()),
        *([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ground_share, 'launch', 'ground_bringup.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time,
                              'command_source': ctx['command_source'],
                              # 安全层执行开关（ADR-0045 (k)）：true=正常链路中断；false=只判定不执行。
                              'safety_enforce': 'true' if ctx['safety_enforce'] else 'false',
                              **ctx['ground_algo_args'],
                              }.items())] if ctx['ground'] else []),
        # 两个 uXRCE-DDS Agent（实例各一，端口独立）
        *([ExecuteProcess(cmd=[agent_bin, 'udp4', '-p', agent0_port], output='screen')]
          if ctx['own'] else []),
        ExecuteProcess(cmd=[agent_bin, 'udp4', '-p', agent1_port], output='screen'),
        *([warmup_action] if warmup_action is not None else []),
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
    actions.extend(_px4_startup_gates(ctx, e, own_px4, target_px4))
    if ctx['own']:
        actions.extend(_air_actions(ctx, air_common))
    if ctx['ground']:
        actions.extend(_task_actions(ctx, common))
    return actions


def _px4_startup_gates(ctx, e, own_px4, target_px4):
    """按就绪事件依次启动：己方 PX4 → 目标机 PX4（**永不并发**创建 uXRCE 参与者）。

    链路（每段都有墙钟上界与显式失败，见 ADR-0038）：

        entities_ready（车/目标已确认存在）
          → 启动己方 PX4
          → 等 /fmu/out/vehicle_odometry 新鲜（own 参与者已建立、EKF 在发数据）
          → 启动目标机 PX4（attach 已存在的 target_uav）
    """
    # 就绪门脚本随 `agc_sim` 安装（两个入口都要用，且 agc_air 不得依赖 agc_task：
    # 那会形成 agc_task → agc_air → agc_task 的环，见 ADR-0020 的 #top (b) 包边界）。
    gate_bin = os.path.join(ctx['sim_share'], 'scripts', 'startup_gate.py')
    gate_timeout_s = str(int(e['px4_ready_timeout_s']))
    odom_timeout_s = str(int(e['air_link_timeout_s']))
    # 可选下限（默认 0）：仅供极端负载下人工加保险；**正确性不依赖它**。
    own_floor = float(e['own_px4_delay_s'])
    target_floor = float(e['target_px4_delay_s'])
    world_ready = ['--await', 'entity:agc_world:target_uav',
                   '--await', 'gzservice:/world/agc_world/create']
    if ctx['ground']:
        world_ready.extend(['--await', 'entity:agc_world:agc_car'])
    min_nodes = {'target': '2', 'air': '7'}.get(
        ctx['entities'], LaunchConfiguration('px4_graph_stable_min_nodes'))
    graph_ready = ['--await', ['graph-stable:',
                               LaunchConfiguration('px4_graph_stable_hold_s'), ':', min_nodes]]

    # ① 世界实体就绪 → 己方 PX4
    own_gate = ExecuteProcess(
        cmd=[FindExecutable(name='python3'), gate_bin,
             '--name', 'px4_own_gate',
             '--timeout-s', gate_timeout_s,
             # 判据 = **两个实体都真的在 gz 世界里**（直接查 scene/info）。
             # 为什么不用 `/agc/sim/entities_ready` 话题：那是给外部（run_demo / 排障）
             # 读的呈现层信号；若本门依赖它，就把"实体是否存在"这个事实二次转发成了
             # 一次可能错过的消息投递。查实体本身是同一个事实的更短路径。
             *world_ready,
             # **必须**等 DDS 发现图稳定（节点集合连续数秒不再变化）。
             # 这是旧的 `own_px4_delay_s=25` 真正在保护的东西：整链启动时十几个节点 +
             # 两个 uXRCE Agent 同时上线，此时启动 PX4 会让其 participant 创建撞上发现
             # 风暴，PX4 侧 1 s 硬预算超时 → `create entities failed: participant: 255`
             # → 无 odom / 不 arm / 整链 infra（实体就绪 +12.9 s 就起 PX4
             # 即命中该故障）。判据是可观测的"图不再变化"，不是"过了 25 秒"。
             # 嵌套列表：前缀 + 两个替换必须拼成**同一个** argv 元素
             # （`'…%s…' % LaunchConfiguration(...)` 只会拼出替换对象的 repr）。
             *graph_ready],
        output='screen')
    own_actions = [own_px4] if own_floor <= 0 else [
        TimerAction(period=own_floor, actions=[own_px4])]

    # ② 己方空中链路新鲜 → 目标机 PX4
    target_gate = ExecuteProcess(
        cmd=[FindExecutable(name='python3'), gate_bin,
             '--name', 'px4_target_gate',
             '--timeout-s', odom_timeout_s if ctx['own'] else gate_timeout_s,
             # 判据 = **己方 PX4 的原始链路已在发数据**（`/fmu/out/vehicle_odometry`）。
             # 这一刻之后才创建第二个参与者，二者不会并发（ADR-0027 的错峰理由在此保留）。
             #
             # 为什么不用 `/agc/air/odom`（死锁）：那是 px4_adapter 在
             # **on_activate 之后**才发布的，而 activate 依赖 lifecycle_manager，manager 又
             # 排在本门之后 ⇒ 循环等待。`/fmu/out/*` 由 PX4 经 uXRCE 直发，不经任何 lifecycle
             # 节点，因此它是"own 参与者已建立"的**最短可达**证据。
             *(['--await', 'topic:/fmu/out/vehicle_odometry:3.0',
                '--await', 'entity:agc_world:target_uav'] if ctx['own']
               else world_ready + graph_ready)],
        output='screen')
    target_actions = [target_px4] if target_floor <= 0 else [
        TimerAction(period=target_floor, actions=[target_px4])]

    actions = _start_after_gate(target_gate, target_actions, '目标 PX4')
    if ctx['own']:
        actions = _start_after_gate(own_gate, own_actions, '己方 PX4') + actions
    return actions


def _start_after_gate(gate, actions, label):
    def on_gate_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason=f'{label} 就绪失败'))]
        return actions

    return [RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=on_gate_exit)), gate]


def _air_actions(ctx, air_common):
    actions = []
    # ADR-0038：空中 lifecycle 的启动门墙钟上界（就绪即通过，不是等待时长）。
    air_lifecycle_timeout_s = float(
        LaunchConfiguration('air_lifecycle_timeout_s').perform(ctx['context']))

    # 空中链路节点 + lifecycle（复用 Nav2 lifecycle_manager）
    for exe in ('px4_adapter', 'takeoff_controller', 'trajectory_tracker', 'standoff_follower'):
        actions.append(Node(package='agc_air', executable=exe, name=exe,
                            parameters=air_common, output='screen'))
    lifecycle_manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_air',
        # （ADR-0038）：bond_timeout **不**无条件置 0——被管空中节点已实现 Nav2 bond
        # （topic=bond、id=节点名），故启用 bond 失联检测（被管节点死亡 → manager "IS DOWN" 硬复位）。
        parameters=[{'autostart': True, 'bond_timeout': 5.0,
                     'use_sim_time': ctx['use_sim_time'],
                     'node_names': ['px4_adapter', 'takeoff_controller',
                                    'trajectory_tracker', 'standoff_follower']}],
        output='screen')
    # ADR-0038：manager 启动前预热 lifecycle 服务连接（只读 get_state），避免其阻塞式
    # `change_state` 在 DDS 发现预热期永久挂起（停在 `Configuring takeoff_controller`）。
    #
    # baseline closure：**加硬超时**。原实现只有
    # `RegisterEventHandler(OnProcessExit(target_action=prewarm, on_exit=[lifecycle_manager]))`
    # 这一条**单事件依赖**——若预热进程因 rclpy 收尾竞态挂住不退出（四个节点都打印
    # `ok (attempt 1)` 之后**没有**打印 `done ok=`，进程一直活着直到 SIGINT 才被强杀），
    # `OnProcessExit` 永不触发 → `lifecycle_manager_air` **从不启动** → 空中节点停在 inactive
    # → `/agc/air/odom` 无发布者 → 整链就绪超时（run_demo 报 `air_odom_fresh` 未就绪）。
    #
    # 修复只做**一件事**：用 `timeout` 给预热进程一个确定的上界，使 `OnProcessExit` 必定触发。
    # 预热本身仍是 best-effort（ADR-0038 的语义不变：它只是让 manager 的首次服务调用落在
    # 已建立的连接上；预热没跑满也不改变任何节点状态）。超时值 45 s < run_demo 的 180 s 就绪门，
    # 且远大于正常预热耗时（ T-A 全程数秒）。
    #
    # **必须带 `-k`**：GNU `timeout` 在只给一个时长时，到点只发 SIGTERM 然后**无限期等待**子进程；
    # 若子进程忽略 / 卡住不响应 SIGTERM，`timeout` 自己**永不返回** → `OnProcessExit` 依旧不触发
    # （修复等于没做）。 T-B 的失败形态正是"SIGINT 5 s 不退、SIGTERM 10 s 不退、只能 SIGKILL"，
    # 故单靠 `timeout N` 不成立。`-k KILL_AFTER` 使到点后 `KILL_AFTER` 秒强杀，保证进程一定退出。
    # T1 （本任务）：`timeout 3` 对忽略 TERM 的子进程**永不返回**；`timeout -k 2 3` 在 4.3 s
    # 以 rc=137 退出。故 `prewarm_timeout_s + prewarm_kill_after_s` 才是真正的上界（45 + 5 = 50 s
    # < 180 s 就绪门）。
    prewarm_timeout_s = 45
    prewarm_kill_after_s = 5
    prewarm_bin = os.path.join(
        get_package_prefix('agc_air'), 'lib', 'agc_air', 'air_lifecycle_prewarm')
    prewarm = ExecuteProcess(
        cmd=['timeout', '-k', str(prewarm_kill_after_s), str(prewarm_timeout_s), prewarm_bin,
             'px4_adapter', 'takeoff_controller', 'trajectory_tracker',
             'standoff_follower'],
        output='screen')
    # ADR-0038：prewarm 从"隐式启动依赖"降级为**可选性能优化**。
    #
    # 原链路是「prewarm 退出 → 启动 lifecycle_manager」这一条**单事件依赖**：
    # prewarm 只证明"lifecycle 服务能被调用到"，**不证明** PX4 已就绪 / 模型存在 /
    # odom 新鲜 / 能进 ACTIVE。它退出得太早（PX4 还没起）时 manager 照样会 configure 失败。
    # 现在改为：prewarm 仍先跑（尽力而为），但 manager 的启动由**真实信号**决定——
    # 己方 PX4 的原始链路 `/fmu/out/vehicle_odometry` 新鲜（= 参与者已建立、EKF 在发数据）。
    # prewarm 是否成功、是否超时，都**不**再影响正确性（它只影响首次服务调用是否命中已建连接）。
    air_link_gate = ExecuteProcess(
        cmd=[FindExecutable(name='python3'),
             os.path.join(ctx['sim_share'], 'scripts', 'startup_gate.py'),
             '--name', 'air_lifecycle_gate',
             '--timeout-s', str(int(air_lifecycle_timeout_s)),
             # 判据必须用**PX4 原始链路**，不能用 `/agc/air/odom`。
             #
             # 为什么（死锁）：`/agc/air/odom` 由 px4_adapter 在
             # **on_activate 之后**才发布；而 activate 由 lifecycle_manager 执行，manager 又
             # 在等本门通过 ⇒ 循环等待，150 s 必然超时（ `air_lifecycle_gate` 卡满 150 s，
             # 任务层随后 `air_hover_timeout`）。
             #
             # `/fmu/out/vehicle_odometry` 是 PX4 经 uXRCE 直发的话题，**不经过**任何 lifecycle
             # 节点——它新鲜就证明"PX4 的 DDS 参与者已建立且 EKF 在发数据"，这正是 manager
             # 需要的启动前提。lifecycle 服务本身不必在此等：manager 自己会 `wait_for_service`
             # （Nav2 范式），等不到就是它该报的错，不该由本门代为判定。
             '--await', 'topic:/fmu/out/vehicle_odometry:3.0'],
        output='screen')
    actions.append(prewarm)
    actions.extend(_start_after_gate(air_link_gate, [lifecycle_manager], '空中生命周期'))
    return actions


def _task_actions(ctx, common):
    actions = []
    info = ctx['info']
    for exe in ('scenario_reset', 'task_manager', 'run_logger', 'link_loss_gate', 'link_loss_monitor'):
        # run_logger 另注入世界模型文件路径（记 sha256 作工具链 / 世界身份）
        extra = ([{'world_file': info['world_file']}] if exe == 'run_logger' else [])
        # ：安全层开关（字符串承载→节点内解析）
        if exe == 'run_logger':
            # 该标签只是**声明**；run_logger 以安全层状态里观测到的 `enforced` 为准
            # （两者不一致时产物按观测值写）。见 ADR-0045 (k)。
            extra = extra + [{'shield_layer_enabled': ctx['safety_enforce']}]
            # （裁定 α+，）：**写盘根显式派生自 agc_root**。
            # 原来这两个键在 `base.yaml` 里写死 `/home/chen/AGC/...`，而 `run_logger.cpp` 的
            # C++ 节点默认声明也是同一字面量 → 克隆到别处跑时评测产物**写回原仓库**
            # （summary 落 /home/chen/AGC/experiments/mission-eval/，克隆侧
            # terminal_explanation 报"未取得本轮 summary"）。
            # launch 参数在 yaml 之后生效 → 这里的值**覆盖** yaml 与 C++ 默认值。
            # `git_root` 也必须传：漏了它，summary 里的 git 身份仍读主仓。
            _agc_root = LaunchConfiguration('agc_root').perform(ctx['context'])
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

    # 演示叠加层（viz:=true）**不在此处注册** —— 唯一注册点在
    # `generate_launch_description` 末尾的顶层 `OpaqueFunction(lambda c: _viz_actions(c, sim_share))`。
    # 两处同时注册会使 `backend:=full` 把 static_tf / viz_markers / rviz2 **各起两份**
    # （lightweight 因提前 return 只命中顶层一处，故该缺陷只在 full 链显形；
    # full+viz 三节点各 2 份、lightweight+viz 各 1 份）。回归见
    # `scripts/checks/self/test_viz_registration.py`。

    return actions

def _viz_actions(context, sim_share):
    """演示叠加层：**GUI 纯场景 + RViz 语义层**（用户裁定）。

 `viz:=true` 时起 `viz_markers`（把 targets/obstacles转成
 `visualization_msgs/MarkerArray`）+ `rviz2`（用 `config/agc_demo.rviz` 固定布局）。
 缺省 false → 既有时序与行为**完全不变**。

 为什么不在 Gazebo GUI 里叠加：本机 `ros_gz_bridge` 不映射 `visualization_msgs`，
 叠加只能静态内联或自写桥（不可复现），而 RViz 原生支持 OccupancyGrid / Path /
 LaserScan / MarkerArray。
    """
    if (LaunchConfiguration('viz').perform(context) or '').strip().lower() not in ('true', '1'):
        return []
    from ament_index_python.packages import get_package_share_directory
    rviz_cfg = os.path.join(get_package_share_directory('agc_task'), 'config', 'agc_demo.rviz')
    # RViz 的 Fixed Frame 必须是 TF 里**存在**的帧。本项目所有话题都在 `world` 系，但
    # TF 里没有 `world` 这个帧（ `tf2_echo world map` 报 frame does not exist），
    # 于是 RViz 什么都不画。→ 发一条 map→world 的恒等静态变换，Fixed Frame 用 `map`。
    tf = Node(package='tf2_ros', executable='static_transform_publisher', name='world_frame_tf',
              arguments=['0', '0', '0', '0', '0', '0', 'map', 'world'], output='log')
    # 机体 mesh 的资源根：与 Gazebo 场景**同一份** PX4 模型目录（不复制资产）。
    # 派生自 agc_root 的 toolchain 路径；目录不在时 viz_markers 自行回退几何体。
    _px4_dir, _, _ = px4_paths(Path(LaunchConfiguration('agc_root').perform(context)))
    return [
        tf,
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
    sim_share = get_package_share_directory('agc_sim')
    world_file = os.path.join(sim_share, 'worlds', 'agc_world.sdf')

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'backend', default_value='lightweight',
        description='后端：lightweight（轻量栈，无 PX4）| full（双 PX4 整链）'))
    ld.add_action(DeclareLaunchArgument(
        'scene', default_value='custom',
        description='运行配置或功能验证预设（见 config/scenarios.yaml）'))
    ld.add_action(DeclareLaunchArgument(
        'entities', default_value='all', choices=['target', 'air', 'all'],
        description='生成实体：目标、双方无人机、三实体'))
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
    ld.add_action(DeclareLaunchArgument('seed', default_value='0',
                                        description='episode 种子（run_logger 记录 + spawn 生成）'))
    ld.add_action(DeclareLaunchArgument(
        'world_map', default_value='',
        description='地图覆盖，留空时由运行配置决定，可用地图见地图说明书'))
    ld.add_action(DeclareLaunchArgument(
        'run_id_override', default_value='',
        description='ADR-0020：run_logger run_id 覆盖（多 worker 唯一性；空=默认生成）'))
    # 命令源单一选择（透传 ground_bringup）——
    # rl | baseline（Navfn + 自研 LQR 离线对照基线）| train（外部适配层作命令源，仅 lightweight）。
    ld.add_action(DeclareLaunchArgument(
        'command_source', default_value='rl',
        description='命令源（互斥）：rl（RL 主控）| baseline（离线对照基线）| train（外部适配层）'))
    # 训练视图——按 seed 随机化出生位；缺省空（不改既有 行为）。
    # 清退：`spawn_randomize`（训练视图）已删除。
    # 清退：`shield` 主链开关已删除——**安全层恒定启用**。
    # 无 shield 消融臂属 研究（ADR-0022 已结档），须在临时脚本里自带参数，
    # 不得在主链开"关安全层"的口子（演示/验收永远不该关）。
    ld.add_action(DeclareLaunchArgument(
        'target_source', default_value='',
        description='观测来源覆盖（空=用 backend 能力表值，恒为 gt_adapter；air_fusion 已退役）'))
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
    ld.add_action(DeclareLaunchArgument(
        'gz_args', default_value=['-r -v 3 ', world_file],
        description='gz sim 参数（加 -s 可无头）'))
    ld.add_action(DeclareLaunchArgument(
        'viz', default_value='false',
        description='演示叠加层：true = 起 viz_markers + rviz2 + static_tf。'
                    'standalone 直接 launch 时缺省 false；run_demo.sh 对 GUI / headless '
                    '两种形态均显式传 true（固定、不暴露开关，用户 2026-11-08 裁定）'))
    ld.add_action(DeclareLaunchArgument(
        'gui_render_backend', default_value='auto',
        description='GUI 渲染后端：auto（WSL2 + /dev/dxg + X11 自动 D3D12）| d3d12 | software；'
                    'headless（gz -s）忽略'))
    ld.add_action(DeclareLaunchArgument(
        'px4_own_pose', default_value='',
        description='己方机 spawn 位（world ENU，逗号分隔；**空 = 取自出生布局文件** '
                    'config/spawn_layout.yaml 的 own_uav 段）。该字符串同时用作 '
                    'PX4_GZ_MODEL_POSE 与空中节点 origin_pose（局部系原点），故"起飞参考"与'
                    '"净空校验坐标"不可能不一致。仅 backend:=full 生效。'))
    ld.add_action(DeclareLaunchArgument(
        'agent0_port', default_value='8888', description='uXRCE-DDS Agent 端口（仅 backend:=full）'))
    ld.add_action(DeclareLaunchArgument(
        'agent1_port', default_value='8889', description='uXRCE-DDS Agent 端口（仅 backend:=full）'))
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
        'air_lifecycle_timeout_s', default_value='150.0',
        description='空中 lifecycle 就绪门（等 /agc/air/odom 新鲜 + lifecycle 服务可发现）'
                    '的墙钟上界（s）；就绪即 activate，不空等'))
    ld.add_action(DeclareLaunchArgument(
        'px4_run_root', default_value='',
        description='ADR-0020：PX4 每实例可写运行根（空=既有共享 build 行为）'))
    ld.add_action(DeclareLaunchArgument(
        'agc_root', default_value='/home/chen/AGC',
        description='固定项目根（AGENTS.md；colcon 根即项目根）；工具链在其下 toolchain/'))
    # 视觉定位路径已于 退役：`perception_path` / `vision_detector` /
    # `vision_model_*` / `detector_backend` 六个 launch 参数一并删除（项目不做目标识别，
    # 目标位置始终由真值给出，ADR-0009 (a2)）。summary.json 的对应键保留恒写固定值。
    ld.add_action(DeclareLaunchArgument(
        'px4_sim_model', default_value='gz_agc_x500_nadir',
        description='2026-11-08：己方 PX4 机型。**默认 gz_agc_x500_nadir** = 本仓 `agc_x500_nadir`'
                    '（x500 + 正下视 RGB / 语义分割相机，ADR-0035）。相机是平台基本能力：'
                    '分割标签 → nadir_projection → /agc/obstacles → /agc/map（感知地图唯一障碍来源），'
                    '故默认即带相机，不再是 opt-in。其余可选：gz_agc_x500（旧默认，纯视觉高亮球、'
                    '无相机，仅用于复现历史 run）；gz_x500（PX4 官方原厂）；gz_x500_mono_cam（前视相机）。'
                    '机型是资产选择，不是路线分支（路线分支治理 2.1）。'))
    ld.add_action(OpaqueFunction(function=_compose))
    ld.add_action(OpaqueFunction(function=lambda c: _viz_actions(c, sim_share)))
    return ld
