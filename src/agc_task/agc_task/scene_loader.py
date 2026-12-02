#!/usr/bin/env python3

"""scene_loader —— 场景定义加载：backend 能力表、承载者校验、轴覆盖与参数合并。

三件事，且只有这三件：
 * `BACKENDS` —— **backend 能力表**：每 backend 声明 `air_link` / `px4` / `target_source` /
   `required_nodes`（完整展开节点名）/ `supported_axes`；`coverage_status` 的 `not_carried`
   状态**由能力表派生**（不再逐文件硬编码「轻量栈无空中链路」）。
 * `load_scene` —— 读 `scenarios.yaml` + `scenario_carriers.yaml`，校验声明轴**必有承载者**，
   并按域写出派生文件（感知障碍先验 / 地图几何）。
 * `compose_params` —— base → 场景覆盖的合并，再注入几何派生量。
"""

from dataclasses import dataclass
import math
import os
import re
import tempfile

import yaml

from agc_sim import world_map as maps

from .scene_common import new_run_token
from .scene_geometry import (
    DEFAULT_WORLD_MAP,
    geometry_ids,
    geometry_path,
    geometry_sha256,
    geometry_xs,
    geometry_ys,
    load_geometry,
    obstacle_bbox_size,
    obstacle_shape,
    resolve_world_map,
    work_area_bounds,
)



# backend 能力表：每 backend 声明能力事实，驱动覆盖状态派生与 manifest 节点展开。
# * air_link —— 是否含空中链路（PX4 / 空中节点）；False → requires_air_link 承载者 not_carried。
# * px4 —— 是否起 PX4 SITL 实例。
# * target_source —— 感知轴目标源。** 起恒为 `gt_adapter`**（air_fusion 已退役）。
# * required_nodes —— 该 backend 完整展开的节点 / 进程名（manifest `nodes` 字段）。
# * supported_axes —— 该 backend 实际执行的轴（不含即如实标注 not_carried / N/A）。
BACKENDS = {
    'lightweight': {
        'air_link': False,
        'px4': False,
        'fleet_observer_nodes': ('agc_air_container', 'takeoff_controller', 'lifecycle_manager_air'),
        'target_source': 'gt_adapter',
        'required_nodes': [
            'world_bringup', 'ros_gz_bridge', 'set_pose_bridge',
            'perception_bringup', 'ground_bringup',
            'scenario_reset', 'task_manager', 'run_logger',
            'link_loss_gate', 'link_loss_monitor',
        ],
        # 轻量栈无 PX4 / 空中链路：仅承载地面侧轴（obstacle / outcome）。
        'supported_axes': ['obstacle', 'outcome'],
    },
    'full': {
        'air_link': True,
        'px4': True,
        'target_source': 'gt_adapter',   # 2026-11-04：air_fusion 退役，与 lightweight 一致
        'required_nodes': [
            'world_bringup', 'ros_gz_bridge', 'set_pose_bridge',
            'perception_bringup', 'ground_bringup',
            'uxrce_dds_agent0', 'uxrce_dds_agent1', 'px4_own', 'px4_target',
            'px4_adapter', 'takeoff_controller', 'trajectory_tracker', 'standoff_follower',
            'lifecycle_manager_air',
            'scenario_reset', 'task_manager', 'run_logger',
            'link_loss_gate', 'link_loss_monitor', 'target_driver',
        ],
        # 整链承载 3 轴（obstacle / outcome + target_motion 的空中侧）。
        # `perception` 轴已于 退役（无消费者的 sensors_file 通道变体），不再登记。
        'supported_axes': ['obstacle', 'outcome', 'target_motion'],
    },
}


_AGENT_ID_RE = re.compile(r'[a-zA-Z][a-zA-Z0-9_]*\Z', re.ASCII)
_ROLE_BACKENDS = {
    'own_uav': {'px4_uxrce', 'kinematic_uav', 'inactive'},
    'ugv': {'gazebo'},
    'target_uav': {'gazebo', 'px4_uxrce'},
}


@dataclass(frozen=True)
class VehicleSpec:
    agent_id: str
    role: str
    backend: str
    px4_instance: int | None = None
    uxrce_port: int | None = None
    namespace: str = ''
    base_frame: str = ''
    sensors: tuple[str, ...] = ()


def fleet_agent_id(value):
    if not isinstance(value, str) or not _AGENT_ID_RE.fullmatch(value):
        raise RuntimeError(f'fleet agent_id {value!r} is not a valid ROS name token')
    return value


def parse_fleet_spec(rows):
    """Normalize identities; runtime admission and PX4 allocation are separate checks."""
    if not isinstance(rows, list) or not rows:
        raise RuntimeError('fleet_spec must be a nonempty list')
    fields = set(VehicleSpec.__dataclass_fields__)
    specs = []
    for row in rows:
        if not isinstance(row, dict) or set(row) - fields:
            raise RuntimeError(f'fleet_spec entry has unknown fields or is not a mapping: {row!r}')
        name = fleet_agent_id(row.get('agent_id'))
        role, backend = row.get('role'), row.get('backend')
        if not isinstance(role, str) or role not in _ROLE_BACKENDS:
            raise RuntimeError(f'fleet_spec {name}: invalid role {role!r}')
        if not isinstance(backend, str) or backend not in _ROLE_BACKENDS[role]:
            raise RuntimeError(f'fleet_spec {name}: invalid backend {backend!r} for {role}')
        domain = 'ground' if role == 'ugv' else 'air'
        namespace = row.get('namespace', f'/agc/{domain}/{name}')
        base_frame = row.get('base_frame', f'{name}/base_link')
        if namespace != f'/agc/{domain}/{name}' or base_frame != f'{name}/base_link':
            raise RuntimeError(f'fleet_spec {name}: expected /agc/{domain}/{name} and {name}/base_link')
        sensors = row.get('sensors', [])
        if not isinstance(sensors, list) or any(not isinstance(s, str) or not s for s in sensors):
            raise RuntimeError(f'fleet_spec {name}: sensors must be a list of names')
        if len(sensors) != len(set(sensors)):
            raise RuntimeError(f'fleet_spec {name}: duplicate sensors')
        instance, port = row.get('px4_instance'), row.get('uxrce_port')
        if backend != 'px4_uxrce' and (instance is not None or port is not None):
            raise RuntimeError(f'fleet_spec {name}: PX4 resources require px4_uxrce')
        for field, value in (('px4_instance', instance), ('uxrce_port', port)):
            if value is not None and type(value) is not int:
                raise RuntimeError(f'fleet_spec {name}: {field} must be an integer')
        specs.append(VehicleSpec(name, role, backend, instance, port, namespace, base_frame, tuple(sensors)))
    if len({spec.agent_id for spec in specs}) != len(specs):
        raise RuntimeError('fleet_spec has duplicate agent_id')
    return tuple(specs)


def load_fleet_spec(path):
    """Read a declarative fleet YAML (pose data belongs to the spawn layout)."""
    try:
        with open(path) as stream:
            doc = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise RuntimeError(f'cannot load fleet_spec {path}: {exc}') from exc
    if not isinstance(doc, dict) or set(doc) != {'fleet_spec'}:
        raise RuntimeError(f'{path}: expected only the top-level fleet_spec key')
    return parse_fleet_spec(doc['fleet_spec'])


def legacy_fleet_spec(backend, entities='all', *, own_nadir=True, car_lidar=True):
    """Resolve default runtime instances without renaming primary topics or TF."""
    full = BACKENDS[backend]['px4']
    specs = []
    if entities != 'target':
        specs.append(VehicleSpec('own_uav', 'own_uav', 'px4_uxrce' if full else 'inactive',
                                 0 if full else None, namespace='/agc/air', base_frame='drone/base_link',
                                 sensors=('nadir',) if full and own_nadir else ()))
    if entities == 'all':
        specs.append(VehicleSpec('car', 'ugv', 'gazebo', namespace='/agc/ground',
                                 base_frame='car/base_link', sensors=('lidar',) if car_lidar else ()))
    # The static/lightweight target has a GT pose topic, not a TF broadcaster.
    specs.append(VehicleSpec('target', 'target_uav', 'px4_uxrce' if full else 'gazebo',
                             1 if full else None, namespace='/agc/gt'))
    return tuple(specs)


def admit_fleet_observation(specs, *, backend, entities, command_source, step_mode,
                            target_motion, target_source, use_sim_time):
    """Admit one read-only added air observer; never admit another command chain."""
    cars = [spec for spec in specs if spec.role == 'ugv']
    air = [spec for spec in specs if spec.role != 'ugv']
    if len(cars) != 1:
        raise RuntimeError('fleet launch requires exactly one car and one ground execution port')
    if len(air) >= 3:
        raise RuntimeError('fleet launch does not activate >=3 air entities or a cross-domain Zenoh topology')
    own = [spec for spec in air if spec.role == 'own_uav']
    target = [spec for spec in air if spec.role == 'target_uav']
    if (backend != 'lightweight' or entities != 'all' or command_source not in ('rl', 'baseline')
            or step_mode != 'realtime' or target_motion != 'static'
            or target_source != 'gt_adapter' or not use_sim_time):
        raise RuntimeError('fleet observation requires lightweight, entities=all, a static GT target, '
                           'realtime sim clock, and a single existing ground controller')
    if (len(own) != 1 or own[0].backend != 'kinematic_uav' or own[0].sensors
            or len(target) != 1 or target[0].agent_id != 'target' or target[0].backend != 'gazebo'
            or target[0].sensors or cars[0].agent_id != 'car' or cars[0].sensors not in ((), ('lidar',))):
        raise RuntimeError('fleet observation requires one sensor-free kinematic own_uav, '
                           'one unchanged Gazebo target, and one unchanged car')
    if own[0].agent_id in ('drone', 'nadir', 'status', 'odom', 'target_uav', 'agc_car'):
        raise RuntimeError(f'fleet observer ID {own[0].agent_id!r} is reserved by the primary stack')
    return own[0]


def derive_px4_sim_seed(master_seed, instance):
    """Derive a stable per-PX4 simulation seed from the experiment seed.

    The PX4 processes are outside Python's RNG graph, so passing the experiment
    seed only to ``scenario_reset`` is insufficient. Use the allocated instance
    number in the stable mixer for each PX4 process and the run manifest.
    """
    z = (int(master_seed) + 0x9E3779B9 + int(instance) * 0x85EBCA6B) & 0xFFFFFFFF
    z = ((z ^ (z >> 16)) * 0x85EBCA6B) & 0xFFFFFFFF
    z = ((z ^ (z >> 13)) * 0xC2B2AE35) & 0xFFFFFFFF
    return (z ^ (z >> 16)) & 0xFFFFFFFF


def carrier_entry(carriers, axis, value, scene):
    """声明轴值必须有承载者；无承载者 → 显式拒绝运行（不以命名当执行；ADR-0018）。"""
    ent = (carriers.get(axis) or {}).get(value)
    if ent is None:
        raise RuntimeError(
            '场景 %s 声明 %s=%s：scenario_carriers.yaml 无承载者登记 → 拒绝运行' % (
                scene, axis, value))
    if not ent.get('supported', False):
        raise RuntimeError(
            '场景 %s 声明 %s=%s 无承载者（%s）→ 拒绝运行（不支持轴，不以命名推定已覆盖）' % (
                scene, axis, value, ent.get('reason', 'unsupported')))
    return ent


def coverage_status(entry, backend):
    """承载者状态：**由 backend 能力表派生**——需空中链路而该 backend 无 → not_carried。

不再硬编码 `backend == 'lightweight'`，而以 `BACKENDS[backend]['air_link']` 判定。
    """
    if entry.get('requires_air_link') and not BACKENDS[backend]['air_link']:
        return 'not_carried', 'backend=%s 无空中链路 / PX4（能力表 air_link=False），承载者不生效' % (
            backend,)
    return 'covered', ''


def apply_target_motion_override(info, carriers, motion, backend):
    """用登记规则覆盖运动参数、声明轴及其承载者。"""
    if not motion:
        return info
    if 'target_motion' not in BACKENDS[backend]['supported_axes']:
        raise RuntimeError(
            'backend=%s 不承载 target_motion 轴（无 target_driver）：'
            'target_motion:=%s 无法生效 → 拒绝运行（不静默忽略）' % (backend, motion))
    catalog = carriers['target_motion']
    if motion not in catalog:
        raise RuntimeError('未知 target_motion：%s' % motion)
    entry = carrier_entry(carriers, 'target_motion', motion, info['scene'])
    params = info['sc'].setdefault('params', {})
    drv = params.setdefault('target_driver', {})
    # 运动改选应恢复规则缺省参数，避免继承上一预设的速度、包络或边界。
    motion_keys = {key for rule in catalog.values() for key in rule.get('params', {})}
    motion_keys.add('run_region_radius_m')
    for key in motion_keys:
        drv.pop(key, None)
    drv.update(entry.get('params', {}))
    drv['motion'] = motion
    if info['sc'].get('kind') == 'main':
        params.setdefault('task_manager', {})['goal_follow_target'] = motion != 'static'
    info['axes'] = dict(info['axes'])
    info['axes']['target_motion'] = motion
    info['entries'] = dict(info['entries'])
    info['entries']['target_motion'] = entry
    return info


def _visibility_boxes(obstacle):
    """World-centered boxes for the same primitives used by the simulator."""
    composite = maps.is_composite(obstacle)
    yaw = float(obstacle.get('yaw', 0.0))
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    for part in maps.obstacle_parts(obstacle):
        if composite:
            x, y = float(part['x']), float(part['y'])
            center = [float(obstacle['x']) + cos_yaw * x - sin_yaw * y,
                      float(obstacle['y']) + sin_yaw * x + cos_yaw * y, float(part['z'])]
            part_yaw = yaw + float(part['yaw'])
        else:
            center = [float(part[axis]) for axis in ('x', 'y', 'z')]
            part_yaw = yaw
        yield {'center': center, 'yaw': part_yaw,
               'half_size': [size / 2.0 for size in maps.obstacle_bbox_size(part)]}


def write_derived_obstacles(geometry, scene, seed, token=None, sim_share=None):
    """由几何源文件派生**感知障碍先验文件**（`obstacles.yaml` 形态），返回 (路径, id 列表)。

`size` 取**感知可表达尺寸**——box 原值、cylinder 降级为外接矩形
 （`obstacle_bbox_size`；感知障碍模型是 OBB，无圆柱分支，降级为保守外扩）。
    """
    token = token or new_run_token()
    source = geometry.get('obstacles') or []
    obstacles = [{
        'id': ob['id'], 'x': float(ob['x']), 'y': float(ob['y']), 'z': float(ob['z']),
        'yaw': float(ob.get('yaw', 0.0)), 'size': obstacle_bbox_size(ob, sim_share),
        'shape': obstacle_shape(ob, sim_share),
    } for ob in source]
    visibility_boxes = [box for ob in source for box in _visibility_boxes(ob)]
    path = os.path.join(tempfile.gettempdir(), 'w6_derived_obstacles_%s_%d_%s.yaml' % (scene, seed, token))
    with open(path, 'w') as f:
        yaml.safe_dump({'obstacles': obstacles, 'visibility_boxes': visibility_boxes},
                       f, allow_unicode=True, sort_keys=True)
    return path, [o['id'] for o in obstacles]


def write_derived_map(geometry, scene, seed, token=None):
    """由几何源文件 `work_area` 派生**感知地图几何文件**（`map.yaml` 形态），返回路径。"""
    token = token or new_run_token()
    wa = geometry['work_area']
    doc = {'resolution': float(wa['resolution']), 'size_x': float(wa['size_x']),
           'size_y': float(wa['size_y']), 'origin_x': float(wa['origin_x']),
           'origin_y': float(wa['origin_y'])}
    path = os.path.join(tempfile.gettempdir(), 'w6_derived_map_%s_%d_%s.yaml' % (scene, seed, token))
    with open(path, 'w') as f:
        yaml.safe_dump(doc, f, allow_unicode=True, sort_keys=True)
    return path


def load_scene(task_share, sim_share, scene, seed, token=None,
               world_map=None):
    """加载场景配置：base / registry / carriers，校验 scene 存在与 support_status，逐轴取承载者。

 返回结构化 dict（含 base / sc / axes / support_status / entries 与按轴选择的文件路径）；
额外返回配置文件（`geometry` / `geometry_sha256`）与**按域派生文件**
 （`derived_obstacles_file` / `derived_map_file`）。
地图解析**两级**（优先级从高到低）：
 1. `world_map` 参数**显式非空** → 用它（launch `world_map:=` 覆盖；未知值拒绝运行）；
 2. 否则用**场景登记**的 `sc.world_map`（`scenarios.yaml` 的 `world_map:` 键）；
 3. 都没有 → `DEFAULT_WORLD_MAP`。
 返回的 `world_map_source` 记明来源（`launch` / `scene` / `default`），供 manifest 审计。
    """
    token = token or new_run_token()
    base = yaml.safe_load(open(os.path.join(task_share, 'config', 'base.yaml')))
    registry = yaml.safe_load(open(os.path.join(task_share, 'config', 'scenarios.yaml')))
    carriers = yaml.safe_load(
        open(os.path.join(task_share, 'config', 'scenario_carriers.yaml')))['axes']
    scenes = registry.get('scenes', {})
    if scene not in scenes:
        raise RuntimeError('unknown scene: %s; available=%s' % (scene, list(scenes)))
    sc = scenes[scene] or {}
    axes = dict(sc.get('axes') or {})
    if 'obstacle' in axes:
        raise RuntimeError('场景 %s 的障碍由地图派生，请移除 axes.obstacle' % scene)
    support_status = sc.get('support_status', 'supported')

    # 地图选择（launch 覆盖 > 场景登记 > 缺省）；未知值一律拒绝运行。
    requested = (world_map or '').strip()
    if requested:
        map_name, map_source = resolve_world_map(requested, sim_share), 'launch'
    elif (sc.get('world_map') or '').strip():
        map_name, map_source = resolve_world_map(sc['world_map'], sim_share), 'scene'
    else:
        map_name, map_source = DEFAULT_WORLD_MAP, 'default'

    _, geom_source = geometry_path(sim_share, map_name)
    geometry = load_geometry(sim_share, map_name)
    world_obstacles = maps.obstacle_mode(map_name, geometry)
    axes['obstacle'] = world_obstacles
    entries = {ax: carrier_entry(carriers, ax, val, scene) for ax, val in axes.items()}
    if str(support_status).startswith('unsupported'):
        raise RuntimeError(
            '场景 %s support_status=%s（声明轴无承载者）→ 拒绝运行' % (scene, support_status))

    params = sc.setdefault('params', {})
    driver = dict(entries['target_motion'].get('params', {}))
    driver.update(params.get('target_driver', {}))
    driver['motion'] = axes['target_motion']
    params['target_driver'] = driver
    params.setdefault('run_logger', {})['scenario'] = scene

    obstacles_file_name = entries['obstacle']['obstacles_file']
    geometry_hash = geometry_sha256(sim_share, map_name)
    derived_obstacles_file, derived_obstacles_ids = write_derived_obstacles(
        geometry, scene, seed, token, sim_share=sim_share)
    derived_map_file = write_derived_map(geometry, scene, seed, token)
    world_file = os.path.join(sim_share, 'worlds', 'agc_world.sdf')

    return {
        'scene': scene, 'seed': seed,
        'base': base, 'sc': sc, 'axes': axes,
        # carriers 随 info 带出：CLI 覆盖场景轴时须按新轴值重取承载者（配置文件，不二次读盘）。
        'carriers': carriers,
        'support_status': support_status, 'entries': entries,
        'obstacles_file_name': obstacles_file_name,
        'world_obstacles': world_obstacles,
        'world_map': map_name,
        'world_map_source': map_source,
        'obstacles_file': derived_obstacles_file,          # 派生路径（非包内副本）
        'derived_obstacles_file': derived_obstacles_file,
        'derived_obstacles_ids': derived_obstacles_ids,
        'derived_map_file': derived_map_file,
        'geometry': geometry,
        'geometry_source': geom_source,
        'geometry_sha256': geometry_hash,
        'world_file': world_file,
    }


def compose_params(base, sc, backend, seed, own_uav=(0.0, 0.0), geometry=None,
                   spawn_randomize=None, goal_follow_target=None,
                   startup_reset_max_attempts=None, startup_reset_timeout_s=None):
    """合并参数（base + 场景覆盖）并按 backend 注入运行模式。

 lightweight：`task_manager.air_present=False`（无空中域，相位复位门禁不适用）。
 full：`task_manager.air_present=True` + `scenario_reset.own_uav_present/x/y`（己方机在场 + 出生净空校验透传）。
 seed 经 launch 单一覆盖（run_logger 记录 + scenario_reset 生成 spawn， 可复现）。
 `spawn_randomize`：`None` = 不改（沿用 base / 场景值）；显式 `True/False` = 覆盖——
 训练视图按 seed 随机化出生位（spawn 流），缺省 `None` → 既有 行为不变。
`scenario_reset` 障碍清单 / 作业区边界由**单一配置文件**注入（base 不再硬编码几何）。
    """
    merged = {node: dict(sec.get('ros__parameters', {})) for node, sec in base.items()}
    for node, over in (sc.get('params') or {}).items():
        merged.setdefault(node, {}).update(over)
    if backend == 'lightweight':
        # 轻量栈不起空中链路：task_manager 显式声明无空中域，不得由服务缺席推定。
        merged['task_manager']['air_present'] = False
    else:
        # 整链起真实空中链路：相位复位门禁强制。
        merged['task_manager']['air_present'] = True
        merged['scenario_reset']['target_px4_controlled'] = True
        merged['scenario_reset']['target_hover_tolerance_m'] = float(
            merged.get('target_driver', {}).get('start_tol_m', 0.4))
        # 己方机在出生净空校验中视为在场（显式运行模式），并透传其 spawn 位（world ENU）。
        merged['scenario_reset']['own_uav_present'] = True
        merged['scenario_reset']['own_uav_x'] = own_uav[0]
        merged['scenario_reset']['own_uav_y'] = own_uav[1]
    merged['run_logger']['seed'] = seed
    merged['scenario_reset']['spawn_seed'] = seed
    # 训练视图按 seed 随机化出生位（显式覆盖；缺省 None → 沿用 base / 场景值）。
    if spawn_randomize is not None:
        merged['scenario_reset']['spawn_randomize'] = bool(spawn_randomize)
    # P2 v3（ADR-0022）：任务目标是否跟随感知目标——显式覆盖场景值（None=不改）。
    if goal_follow_target is not None:
        merged.setdefault('task_manager', {})['goal_follow_target'] = bool(goal_follow_target)
    # 复位就绪门的上界（**地图属性**，与出生位同一论证）：
    # `dense_map` 有数百个障碍（620 时的70–94 s），而默认 60 次 × 1 s = 60 s
    # 必然失败。**必须写进参数文件**：`scenario_reset` 读的是 params_file，
    # 靠 launch 字典覆盖在这里不生效（传了 :=300 但节点仍按 60 次跑）。
    if startup_reset_max_attempts is not None:
        merged['scenario_reset']['startup_reset_max_attempts'] = int(
            startup_reset_max_attempts)
    if startup_reset_timeout_s is not None:
        merged['scenario_reset']['startup_reset_timeout_s'] = float(startup_reset_timeout_s)
    # 静态障碍清单 + 作业区边界由**配置文件**派生注入（物理世界为 static 时注入 pole_*）。
    if geometry is not None:
        merged['scenario_reset']['obstacle_names'] = geometry_ids(geometry)
        merged['scenario_reset']['obstacle_x'] = geometry_xs(geometry)
        merged['scenario_reset']['obstacle_y'] = geometry_ys(geometry)
        merged['scenario_reset'].update(work_area_bounds(geometry))
    return merged
