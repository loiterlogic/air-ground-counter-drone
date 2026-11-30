#!/usr/bin/env python3

"""scene_px4 —— `backend:=full` 的空中链路参数拼装与 PX4 进程编排（ADR-0027）。

口径：`main.launch.py` 只做"读 launch 参数 → 调本模块 → 组装 launch actions"；
所有 yaml 读取 / 合并 / 派生 / 落临时文件都在这里。这样"参数拼装只有一条派生链"
（ADR-0007）不会被 launch 编排层的条件分支绕开。

PX4 路径解析 / 命令拼装 / 运行根种子也在此：它们是**进程编排**，不是场景语义。
"""

from dataclasses import dataclass, replace
import os
import tempfile
from pathlib import Path

import yaml

from .scene_common import new_run_token
from .scene_altitude import apply_air_geometry, apply_flight_altitude_air
from .scene_loader import VehicleSpec, derive_px4_sim_seed


WARMUP_INSTANCE = 3
# Upstream px4-rc.mavlink clamps the remote offboard port above instance 9.
_MAX_PX4_INSTANCE = 9


@dataclass(frozen=True)
class VehicleAllocation:
    spec: VehicleSpec
    gazebo_model: str | None = None
    px4_dds_namespace: str | None = None
    mavlink_udp: dict[str, int] | None = None
    px4_workdir: str | None = None
    px4_seed: int | None = None


def _mavlink_udp(instance, *, warmup=False):
    # These are the actual formulas from PX4 ROMFS init.d-posix/px4-rc.mavlink.
    # The default GCS destination (14550) is a shared receiver, not a bind.
    base = {'gcs_local': 18570, 'offboard_local': 14580, 'offboard_remote': 14540,
            'payload_local': 14280, 'payload_remote': 14030,
            'gimbal_local': 13030, 'gimbal_remote': 13280}
    if warmup:
        base.update(sih_local=19450, sih_remote=19410)
    return {name: port + instance for name, port in base.items()}


def _udp_port(value, label):
    if isinstance(value, str) and value.isascii() and value.isdecimal():
        value = int(value)
    if type(value) is not int or not 1024 <= value <= 65535:
        raise RuntimeError(f'{label} must be a UDP port in [1024, 65535]')
    return value


def allocate_fleet_resources(specs, seed, *, agent0_port=8888, agent1_port=8889,
                             own_sim_model='gz_agc_x500_nadir', discovery_port=None,
                             reserved_models=(), warmup_enabled=False):
    """Allocate inside one isolated simulation/fleet; no live topology is authorized here."""
    specs = tuple(specs)
    if len({spec.agent_id for spec in specs}) != len(specs):
        raise RuntimeError('fleet has duplicate agent_id')
    px4 = [spec for spec in specs if spec.backend == 'px4_uxrce']
    if px4 and (not own_sim_model.startswith('gz_') or not own_sim_model[3:]):
        raise RuntimeError('PX4 Gazebo fleet requires a gz_ model name')
    assigned = {}
    # Slot 0 is the unprefixed primary own PX4, 1 is the legacy target, 3 is SIH warmup.
    # Extras cannot acquire a reserved slot even if the corresponding vehicle is absent.
    used_slots = {0, 1, WARMUP_INSTANCE}
    for role, slot in (('own_uav', 0), ('target_uav', 1)):
        primary_id = 'own_uav' if role == 'own_uav' else 'target'
        primary = sorted((spec for spec in px4 if spec.role == role),
                         key=lambda spec: (spec.agent_id != primary_id, spec.agent_id))
        if primary:
            first = primary[0]
            if first.px4_instance not in (None, slot):
                raise RuntimeError(f'fleet {first.agent_id}: primary PX4 instance must be {slot}')
            assigned[first.agent_id] = slot
    extras = sorted((spec for spec in px4 if spec.agent_id not in assigned), key=lambda spec: spec.agent_id)
    for spec in extras:
        slot = spec.px4_instance
        if slot is not None:
            if type(slot) is not int or not 0 <= slot <= _MAX_PX4_INSTANCE or slot in used_slots:
                raise RuntimeError(f'fleet {spec.agent_id}: unavailable PX4 instance {slot}')
            used_slots.add(slot)
            assigned[spec.agent_id] = slot
    for spec in extras:
        if spec.agent_id not in assigned:
            slot = next((n for n in range(_MAX_PX4_INSTANCE + 1) if n not in used_slots), None)
            if slot is None:
                raise RuntimeError('no collision-free PX4 instance: upstream MAVLink limit (instances 0..9)')
            used_slots.add(slot)
            assigned[spec.agent_id] = slot

    used_ports = {14550}
    if discovery_port is not None:
        used_ports.add(_udp_port(discovery_port, 'Discovery Server'))
    for slot in (*assigned.values(), *((WARMUP_INSTANCE,) if warmup_enabled else ())):
        mavlink = set(_mavlink_udp(slot, warmup=slot == WARMUP_INSTANCE).values())
        if used_ports & mavlink:
            raise RuntimeError(f'PX4 instance {slot}: MAVLink UDP collision {sorted(used_ports & mavlink)}')
        used_ports.update(mavlink)
    primary_ports = {0: agent0_port, 1: agent1_port}
    ports = {}
    for spec in px4:
        slot = assigned[spec.agent_id]
        value = spec.uxrce_port if spec.uxrce_port is not None else primary_ports.get(slot)
        if value is None and slot not in primary_ports:
            continue
        port = _udp_port(value, f'fleet {spec.agent_id}: uXRCE port')
        if port in used_ports:
            raise RuntimeError(f'fleet {spec.agent_id}: uXRCE UDP port {port} collides')
        ports[spec.agent_id] = port
        used_ports.add(port)
    next_port = _udp_port(agent0_port, 'agent0_port') + 2 if extras else None
    for spec in extras:
        if spec.agent_id in ports:
            continue
        while next_port in used_ports:
            next_port += 1
        port = _udp_port(next_port, f'fleet {spec.agent_id}: uXRCE port')
        ports[spec.agent_id] = port
        used_ports.add(port)

    allocations, models = [], set(reserved_models)
    for spec in specs:
        slot = assigned.get(spec.agent_id)
        if slot is not None:
            model = ('target_uav' if spec.role == 'target_uav' and slot == 1 else
                     f"{('x500' if spec.role == 'target_uav' else own_sim_model[3:])}_{slot}")
            if spec.namespace.startswith('/agc/air/'):
                dds_ns = spec.namespace.lstrip('/')
            else:
                dds_ns = '' if slot == 0 else f'px4_{slot}'
            spec = replace(spec, px4_instance=slot, uxrce_port=ports[spec.agent_id])
            allocation = VehicleAllocation(spec, model, dds_ns, _mavlink_udp(slot),
                                           f'instance_{slot}', derive_px4_sim_seed(seed, slot))
        else:
            model = {'ugv': 'agc_car' if spec.agent_id == 'car' else f'agc_car_{spec.agent_id}',
                     'target_uav': 'target_uav' if spec.agent_id == 'target' else f'target_uav_{spec.agent_id}',
                     'own_uav': f'agc_observer_{spec.agent_id}' if spec.backend == 'kinematic_uav' else None,
                     }[spec.role]
            allocation = VehicleAllocation(spec, model)
        if model is not None:
            if model in models:
                raise RuntimeError(f'fleet {spec.agent_id}: Gazebo model name {model!r} collides')
            models.add(model)
        allocations.append(allocation)
    return tuple(allocations)


# --------------------------------------------------------------------------------------
# backend:=full 的**参数拼装**（B2：从 main.launch.py 的 _compose 交回本模块）
#
# 口径：main.launch.py 只做"读 launch 参数 → 调本模块 → 组装 launch actions"；
# 所有 yaml 读取 / 合并 / 派生 / 落临时文件都在这里。这样"参数拼装只有一条派生链"
# （ADR-0007）不会被 launch 编排层的条件分支绕开。
# --------------------------------------------------------------------------------------

def merge_air_params(air_share, scene_params, geometry, sim_share=None):
    """空中链路节点参数 = `air.yaml` 基参 + 场景覆盖 → 几何 / 高度派生（**唯一**合并入口）。

    `main.launch.py` 原先内联做三件事（读 yaml / 合并 / 派生），现全部在此：
    本函数是"配置文件 → 空中参数"的唯一实现，launch 只调它。

    返回合并后的 `{node: {param: value}}`（未包 `ros__parameters`）。
    """
    with open(os.path.join(air_share, 'config', 'air.yaml')) as f:
        air_base = yaml.safe_load(f)
    air_merged = {n: dict(sec.get('ros__parameters', {})) for n, sec in air_base.items()}
    for n, over in (scene_params or {}).items():
        if n in air_merged:
            air_merged[n].update(over)
    # 静态障碍几何由**配置文件**注入空中安全列表（obstacle_names/x/y；半径 / margin 仍来自 air.yaml）。
    apply_air_geometry(air_merged, geometry, sim_share=sim_share)
    # ADR-0007：高度随地图派生注入（空中侧：跟踪高度 / 起飞高度）——与 apply_air_geometry
    # 同款同位置，保证"配置文件 → 空中参数"只有一条派生链。
    apply_flight_altitude_air(air_merged, geometry)
    return air_merged


def write_air_params(air_merged, backend, scene, seed, token=None):
    """把空中参数写入临时 yaml（`w6_<backend>_air_<scene>_<seed>_<token>.yaml`），返回路径。"""
    token = token or new_run_token()
    doc = {n: {'ros__parameters': dict(p)} for n, p in air_merged.items()}
    tracker = doc.get('trajectory_tracker', {}).get('ros__parameters', {})
    if 'safety' in tracker:
        # Jazzy's composable-node loader cannot infer the type of an empty YAML array.
        # The tracker declares the correctly typed empty obstacle arrays by default.
        tracker['safety'] = {key: value for key, value in tracker['safety'].items()
                             if not (key.startswith('obstacle_') and value == [])}
    path = os.path.join(
        tempfile.gettempdir(), 'w6_%s_air_%s_%d_%s.yaml' % (backend, scene, seed, token))
    with open(path, 'w') as f:
        yaml.safe_dump(doc, f, allow_unicode=True, sort_keys=True)
    return path


def spawn_args(effective_spawn):
    """世界 spawn 的 launch 参数 —— **取自 `apply_spawn_layout()` 的返回值**。

    这样"世界 spawn == 复位位置"对**每个场景**都成立（场景覆盖出生位时，两侧一起变），
 对所有场景使用世界生成与复位共用的车高。
    """
    car, tgt = effective_spawn['car'], effective_spawn['target']
    return {
        'car_x': str(car['x']), 'car_y': str(car['y']),
        'car_z': str(car['world_z']), 'car_yaw': str(car['yaw']),
        'target_x': str(tgt['x']), 'target_y': str(tgt['y']),
        'target_z': str(tgt['z']), 'target_yaw': str(tgt['yaw']),
    }
