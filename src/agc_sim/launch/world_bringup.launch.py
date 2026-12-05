#!/usr/bin/env python3

"""world_bringup —— 世界启动编排（世界 + 桥 + spawn 车/目标）。

单一入口，供 顶层 launch include。参数配置文件：
 * 车 / 目标模型与 spawn 位默认值取自 config/car.yaml、config/target.yaml；
 * 桥配置取自 config/bridge.yaml；
 * 作业区与障碍按 `world_map` 解析到地图文件（ADR-0007）。
 * Gazebo 以 `agc_world.sdf` 为底板，按地图配置派生地表与静态障碍；
 * 全部经 launch 单一设置（../../../docs/adr/0020-package-boundaries-and-runtime-topology.md#params），节点不得覆写。
"""

import math
import os
import shlex
import tempfile
from xml.etree import ElementTree

# Gazebo 参数与地图派生由可安装的 Python 模块提供。
from agc_sim.fleet_observation import OBSERVER_SDF, observer_spawns
from agc_sim.gui_render_backend import describe, select_gui_render_env
from agc_sim.render_fidelity import (
    fidelity_launch_arguments,
    fidelity_launch_values,
    fidelity_profile,
    patch_world_shadows,
    write_nadir_model,
)
from agc_sim.step_mode import (
    DEFAULT_STEP_MODE,
    STEP_MODES,
    apply_gz_pause_flag,
    patch_world_physics_rtf,
    resolve_sim_rtf,
    resolve_start_paused,
    resolve_step_mode,
)
# 配置文件「按地图分文件」的**单一清单**（路径解析 / 形状规范化）在此，不在本文件重复。
from agc_sim.world_map import (
    DEFAULT_WORLD_MAP,
    FINISH_PBR,
    GROUND_DECOR_PREFIXES,
    WORLD_MAPS,
    ground_car_spawn_z,
    ground_style as _ground_style,
    is_composite,
    obstacle_finish,
    obstacle_geometry_sdf,
    obstacle_mode,
    obstacle_part_geometry_sdf,
    obstacle_parts,
    part_finish,
)
from agc_sim.world_map import geometry_path as geometry_file_for_map
from agc_sim.launch_gates import pause_world_on_shutdown

import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import LaunchConfigurationEquals
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, FindExecutable, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def _load_yaml(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def _load_geometry(path):
    """读**单一几何来源**（ADR-0007）；路径由 `world_map` 决定。"""
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def _material_sdf(color, finish=None):
    """经典材质（ambient/diffuse/specular）+ **可选标量 PBR**（视觉保真，2026-10-29）。

 `finish` 留空 → 输出与旧版**逐字节一致**（无 `<pbr>` 块），保证 minimal / open_field 与
 历史证据不漂移。`finish` 合法值见 `world_map.FINISHES` / `FINISH_PBR`（标量 metalness /
 roughness，依据本机 sdformat 1.11 `material.sdf`，**不需要贴图**）。
    """
    r, g, b = color[0], color[1], color[2]
    if finish is None:
        return ('          <material>\n'
                '            <ambient>%(r)s %(g)s %(b)s 1</ambient>\n'
                '            <diffuse>%(r)s %(g)s %(b)s 1</diffuse>\n'
                '            <specular>%(sr)s %(sg)s %(sb)s 1</specular>\n'
                '          </material>' % {
                    'r': r, 'g': g, 'b': b,
                    # 高光略亮于本体（同一颜色族的 1.15 倍，上限 1.0），给单色图元一点层次
                    'sr': min(1.0, r * 1.15 + 0.08),
                    'sg': min(1.0, g * 1.15 + 0.08),
                    'sb': min(1.0, b * 1.15 + 0.08)})
    metal, rough, spec, dk = FINISH_PBR[finish]
    dr, dg, db = min(1.0, r * dk), min(1.0, g * dk), min(1.0, b * dk)
    return ('          <material>\n'
            '            <ambient>%(dr)s %(dg)s %(db)s 1</ambient>\n'
            '            <diffuse>%(dr)s %(dg)s %(db)s 1</diffuse>\n'
            '            <specular>%(sp)s %(sp)s %(sp)s 1</specular>\n'
            '            <pbr>\n'
            '              <metal>\n'
            '                <metalness>%(m)s</metalness>\n'
            '                <roughness>%(rg)s</roughness>\n'
            '              </metal>\n'
            '            </pbr>\n'
            '          </material>' % {
                'dr': dr, 'dg': dg, 'db': db, 'sp': spec, 'm': metal, 'rg': rough})


def _link_sdf(link_name, pose, geom_sdf, color, finish=None):
    return (
        '      <link name="%(ln)s">\n'
        '        <pose>%(px)s %(py)s %(pz)s %(pr)s %(pp)s %(pyaw)s</pose>\n'
        '        <collision name="%(ln)s_collision">\n'
        '          <geometry>%(geom)s</geometry>\n'
        '        </collision>\n'
        '        <visual name="%(ln)s_visual">\n'
        '          <geometry>%(geom)s</geometry>\n'
        '%(mat)s\n'
        '        </visual>\n'
        '      </link>' % {
            'ln': link_name, 'geom': geom_sdf, 'mat': _material_sdf(color, finish),
            'px': pose[0], 'py': pose[1], 'pz': pose[2],
            'pr': pose[3], 'pp': pose[4], 'pyaw': pose[5]})


# 语义分割标签：障碍统一用同一个 label，地面/其它实体不打标签（gz-sim-label-system
# 把未打标签实体视为背景）。该组件只被分割 / 包围盒传感器消费，不改物理、视觉或碰撞；
# 默认机型无分割相机时它是惰性的，故无条件注入不影响「默认行为逐字不变」。
OBSTACLE_SEG_LABEL = 10


def _label_plugin_sdf():
    return ('      <plugin filename="gz-sim-label-system" '
            'name="gz::sim::systems::Label">\n'
            '        <label>%d</label>\n'
            '      </plugin>\n' % OBSTACLE_SEG_LABEL)


def _obstacle_model_sdf(ob):
    """单个实体 → 一个 `<model>`（复合实体 = 一个 model 含多个 static link）。

 **视觉与碰撞同源**：同一 `<geometry>` 片段同时注入 collision 与 visual（禁止装饰性实体）。
 复合模型（`parts`）的 part pose 是**相对锚点**的局部偏移 + 局部 yaw。
    """
    color = ob.get('color') or [0.7, 0.7, 0.7]
    if not is_composite(ob):
        return ('\n    <model name="%(id)s">\n'
                '      <static>true</static>\n'
                '      <pose>%(x)s %(y)s %(z)s 0 0 %(yaw)s</pose>\n'
                '%(label)s'
                '%(link)s\n'
                '    </model>' % {
                    'id': ob['id'], 'x': ob['x'], 'y': ob['y'], 'z': ob['z'],
                    'yaw': ob.get('yaw', 0.0), 'label': _label_plugin_sdf(),
                    'link': _link_sdf('link', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                                      obstacle_geometry_sdf(ob), color,
                                      obstacle_finish(ob))})
    links = []
    for part in obstacle_parts(ob):
        part_color = part.get('color') or color
        # 材质档：part 级优先，缺省继承实体级；两者都无 → 不写 PBR（旧行为）
        links.append(_link_sdf(
            part['id'], (part['x'], part['y'], part['z'], 0.0, 0.0, part['yaw']),
            obstacle_part_geometry_sdf(part), part_color,
            part_finish(part) or obstacle_finish(ob)))
    return ('\n    <model name="%(id)s">\n'
            '      <static>true</static>\n'
            '      <pose>%(x)s %(y)s %(z)s 0 0 %(yaw)s</pose>\n'
            '%(label)s'
            '%(links)s\n'
            '    </model>' % {
                'id': ob['id'], 'x': ob['x'], 'y': ob['y'], 'z': ob['z'],
                'yaw': ob.get('yaw', 0.0), 'label': _label_plugin_sdf(),
                'links': '\n'.join(links)})


def _strip_ground_decor(text):
    """把地表装饰 `<model>` 块从 world 文本里整块删掉（只留基层 `ground_plane`）。

 为什么用**文本块剥离**而不是 XML 重写：base world 里有大量注释，XML 往返会丢注释，
 使「生成世界 vs base world」的逐字节对比失效（核查 (b) 与 `none` 世界口径都依赖它）。
 判据：从 `<model name="<前缀>…">` 起，到与之配对的 `</model>` 止（模型块内无嵌套 model）。
    """
    lines = text.split('\n')
    out = []
    i = 0
    removed = 0
    while i < len(lines):
        line = lines[i]
        stripped = line.strip()
        name = None
        if stripped.startswith('<model name="'):
            try:
                name = stripped.split('"')[1]
            except IndexError:
                name = None
        if name and any(name.startswith(p) for p in GROUND_DECOR_PREFIXES):
            depth = 0
            while i < len(lines):
                depth += lines[i].count('<model') - lines[i].count('</model>')
                i += 1
                if depth <= 0:
                    break
            removed += 1
            continue
        out.append(line)
        i += 1
    return '\n'.join(out), removed


def _inject_static_obstacles(src_path, dst_path, geometry, sim_rtf=1.0, start_paused=False,
                             *, enable_shadows=True):
    """派生地图、步进与渲染设置，生成运行期世界。"""
    with open(src_path, 'r') as f:
        text = f.read()
    if '</world>' not in text:
        raise RuntimeError('world 生成失败：base world %s 无 </world> 锚点' % src_path)
    style = _ground_style(geometry)
    if style != 'layered':
        text, removed = _strip_ground_decor(text)
        print('[world_bringup] ground_style=%s → 剥离地表装饰 %d 块' % (style, removed))
    if style == 'untextured':
        root = ElementTree.fromstring(text)
        material = root.find("./world/model[@name='ground_plane']/link/visual/material")
        if material is None:
            raise RuntimeError('空地世界缺少 ground_plane 地面材质')
        for layer in material.findall('pbr') + material.findall('script'):
            material.remove(layer)
        text = ElementTree.tostring(root, encoding='unicode')
    text = patch_world_physics_rtf(text, sim_rtf, start_paused=start_paused)
    if not enable_shadows:
        text = patch_world_shadows(text)
    obstacles = geometry.get('obstacles') or []
    injected = ''.join(map(_obstacle_model_sdf, obstacles))
    idx = text.rfind('</world>')
    out = text[:idx] + injected + '\n\n  ' + text[idx:]
    with open(dst_path, 'w') as f:
        f.write(out)
    return dst_path


def _make_gz_sim(world_file, ros_gz_sim_launch, sim_share, make_spawn_gate):
    """按运行参数选择世界，生成的静态世界在本次 launch 内独享。"""
    def _opaque(context, *args, **kwargs):
        gz_args = LaunchConfiguration('gz_args').perform(context)
        requested_obstacles = LaunchConfiguration('world_obstacles').perform(context)
        world_map = LaunchConfiguration('world_map').perform(context)
        step_mode = resolve_step_mode(LaunchConfiguration('step_mode').perform(context))
        sim_rtf = resolve_sim_rtf(LaunchConfiguration('sim_rtf').perform(context), step_mode)
        start_paused = resolve_start_paused(
            LaunchConfiguration('start_paused').perform(context), step_mode)
        map_name, geom_path = geometry_file_for_map(sim_share, world_map)
        geometry = _load_geometry(geom_path)
        world_obstacles = obstacle_mode(map_name, geometry)
        if requested_obstacles not in ('auto', world_obstacles):
            raise RuntimeError('地图 %s 的障碍模式为 %s，收到 %s' % (
                map_name, world_obstacles, requested_obstacles))
        fidelity = fidelity_profile(
            gz_args,
            has_nadir=LaunchConfiguration('nadir_model_active', default='false').perform(context) == 'true',
            has_car_lidar=(LaunchConfiguration('spawn_car', default='true').perform(context) == 'true'
                           and LaunchConfiguration('car_enable_lidar', default='true').perform(context) == 'true'),
            **fidelity_launch_values(context))
        actions = []
        needs_temp_world = (
            world_obstacles == 'static'
            or _ground_style(geometry) != 'layered'
            or abs(sim_rtf - 1.0) > 1e-9
            or start_paused
            or not fidelity['enable_shadows']
        )
        world = world_file
        if needs_temp_world or fidelity['nadir_active']:
            staging = tempfile.TemporaryDirectory(prefix='agc-world-')
            actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[
                OpaqueFunction(function=lambda _context: staging.cleanup()),
            ])))
            if fidelity['nadir_active']:
                write_nadir_model(sim_share, staging.name, fidelity)
                # The Gazebo server resolves PX4's relative model filename, not the PX4 process.
                actions.append(AppendEnvironmentVariable(
                    'GZ_SIM_RESOURCE_PATH', staging.name, prepend=True))
            if needs_temp_world:
                suffix = '' if map_name == DEFAULT_WORLD_MAP else '_' + map_name
                world = os.path.join(staging.name, 'agc_world_static_obstacles%s.sdf' % suffix)
                _inject_static_obstacles(
                    world_file, world, geometry, sim_rtf=sim_rtf, start_paused=start_paused,
                    enable_shadows=fidelity['enable_shadows'])
        base = os.path.basename(world_file)
        tokens = apply_gz_pause_flag(shlex.split(gz_args), start_paused)
        replaced = [world if os.path.basename(t) == base else t for t in tokens]
        if not any(os.path.basename(t) == base for t in tokens):
            replaced.append(world)
        backend = LaunchConfiguration('gui_render_backend').perform(context)
        render_env = select_gui_render_env(backend)
        print('[world_bringup] world_map=%s world_obstacles=%s step_mode=%s sim_rtf=%g '
              'start_paused=%s geometry=%s'
              % (map_name, world_obstacles, step_mode, sim_rtf, start_paused, geom_path))
        print('[world_bringup] world_sdf=%s fidelity_profile=%s' % (world, fidelity))
        print('[world_bringup] %s' % describe(backend, render_env))
        actions.extend(SetEnvironmentVariable(k, v) for k, v in sorted(render_env.items()))

        def gazebo(args):
            # Replace ros_gz_sim's shell so launch signals Gazebo itself after pausing physics.
            return GroupAction([
                SetLaunchConfiguration('launch-prefix', 'exec'),
                SetLaunchConfiguration('launch-prefix-filter', r'^gz sim$'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(ros_gz_sim_launch),
                    launch_arguments={
                        'gz_args': shlex.join(args), 'on_exit_shutdown': 'false',
                    }.items(),
                ),
            ])

        # The upstream on-exit action emits another Shutdown even while SIGINT is
        # already tearing down launch_ros. Keep required-process semantics once.
        gazebo_exited = False

        def gazebo_finished(event, context):
            nonlocal gazebo_exited
            if context.is_shutdown or gazebo_exited:
                return []
            gazebo_exited = True
            return [EmitEvent(event=Shutdown(
                reason=f'{event.process_name} exited (returncode={event.returncode})'))]

        if not any(flag in tokens for flag in ('-g', '--gui-only')):
            actions.append(RegisterEventHandler(OnShutdown(on_shutdown=pause_world_on_shutdown)))
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=lambda action: (action.process_details or {}).get(
                'name', '').startswith('gazebo-'),
            on_exit=gazebo_finished)))
        # Bind the SDF directly to the server. The optional GUI attaches only after spawn.
        split_gui = not any(flag in tokens for flag in ('-s', '--server-only', '-g', '--gui-only'))
        actions.append(gazebo(['-s', *replaced] if split_gui else replaced))
        gate = make_spawn_gate(context)

        def spawn_finished(event, context):
            if context.is_shutdown:
                return []
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(
                    reason=f'scene_spawn_gate failed (returncode={event.returncode})'))]
            return [gazebo(['-g', *replaced])] if split_gui else []

        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=gate, on_exit=spawn_finished)))
        actions.append(gate)
        return actions
    return OpaqueFunction(function=_opaque)


def generate_launch_description():
    share = get_package_share_directory('agc_sim')
    car = _load_yaml(os.path.join(share, 'config', 'car.yaml'))['agc_sim']['car']
    target = _load_yaml(os.path.join(share, 'config', 'target.yaml'))['agc_sim']['target']

    world_file = os.path.join(share, 'worlds', 'agc_world.sdf')
    car_xacro = os.path.join(share, 'models', 'agc_car', 'agc_car.sdf.xacro')
    target_xacro = os.path.join(share, 'models', 'target_uav', 'target_uav.sdf.xacro')
    bridge_cfg = os.path.join(share, 'config', 'bridge.yaml')
    ros_gz_sim_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    car_m = car['model']
    car_s = car['spawn']
    tgt_m = target['model']
    tgt_s = target['spawn']

    # spawn 位可被上层（`main.launch.py` 由出生布局配置文件派生）显式覆盖；
    # 缺省 **'auto'** = 用本文件读到的 car.yaml / target.yaml 值 → standalone 行为逐字不变。
    # 为什么需要这个口：世界 spawn 与 `/agc/scenario/reset` 的复位位置必须**同一组坐标**，
    # 否则复位会把实体从出生点"挪走"（口径见 composition.apply_spawn_layout）。
    def _spawn_arg(name, default):
        return DeclareLaunchArgument(
            name, default_value=str(default),
            description='spawn %s（world ENU；auto=用 config 里的缺省值）' % name)

    spawn_args = [
        _spawn_arg('car_x', car_s['x']), _spawn_arg('car_y', car_s['y']),
        _spawn_arg('car_z', 'auto'), _spawn_arg('car_yaw', car_s['yaw']),
        _spawn_arg('target_x', tgt_s['x']), _spawn_arg('target_y', tgt_s['y']),
        _spawn_arg('target_z', tgt_s['z']), _spawn_arg('target_yaw', tgt_s['yaw']),
    ]

    def _spawn_value(context, name, default):
        """`auto`/空 → 用 config 缺省；否则解析为**有限**数值（非法 / NaN / ±Inf → 拒绝运行）。

 `auto` 分支同样校验：config 缺省值来自 `car.yaml` / `target.yaml`，若被改成 `.nan`
 也必须在启动前挡住——否则实体被静默放到 NaN 位姿上（`gz create` 不报错）。
        """
        raw = (LaunchConfiguration(name).perform(context) or '').strip()
        src = 'config 缺省'
        if raw not in ('', 'auto'):
            src = 'launch 参数'
        else:
            raw = str(default)
        try:
            val = float(raw)
        except ValueError as exc:
            raise RuntimeError(
                'spawn 参数 %s=%r（来源：%s）非数值（可用：有限数值 | auto）→ 拒绝运行'
                % (name, raw, src)) from exc
        if not math.isfinite(val):
            # NaN 会让一切区间比较恒假；±Inf 会让 create/物理出现非有限位姿。
            raise RuntimeError(
                'spawn 参数 %s=%r（来源：%s）非有限值（NaN/±Inf）→ 拒绝运行' % (name, raw, src))
        return raw

    def _spawn_kwargs(context):
        world_map = LaunchConfiguration('world_map').perform(context)
        _, geometry_file = geometry_file_for_map(share, world_map)
        car_z = ground_car_spawn_z(
            world_file, _load_geometry(geometry_file), car_s['z'],
            override=LaunchConfiguration('car_z').perform(context).strip())
        return {
            'car_x': _spawn_value(context, 'car_x', car_s['x']),
            'car_y': _spawn_value(context, 'car_y', car_s['y']),
            'car_z': str(car_z),
            'car_yaw': _spawn_value(context, 'car_yaw', car_s['yaw']),
            'target_x': _spawn_value(context, 'target_x', tgt_s['x']),
            'target_y': _spawn_value(context, 'target_y', tgt_s['y']),
            'target_z': _spawn_value(context, 'target_z', tgt_s['z']),
            'target_yaw': _spawn_value(context, 'target_yaw', tgt_s['yaw']),
        }

    declared = [
        DeclareLaunchArgument(
            'gz_args', default_value=['-r -v 3 ', world_file],
            description='Arguments passed to gz sim（更 -s 可无头）'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # 车（spawn 位可被上层显式覆盖；`auto` = 用 config 缺省）
        *spawn_args[:4],
        *fidelity_launch_arguments(),
        DeclareLaunchArgument('nadir_model_active', default_value='false', choices=['true', 'false'],
                              description='为外部 PX4 spawn 准备本次运行的 agc_x500_nadir 模型'),
        DeclareLaunchArgument('spawn_car', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('fleet_observer_spawns', default_value='[]',
                              description='Internal: validated static observer pose list from main.launch.py'),
        DeclareLaunchArgument('car_wheel_separation', default_value=str(car_m['wheel_separation'])),
        DeclareLaunchArgument('car_wheel_radius', default_value=str(car_m['wheel_radius'])),
        DeclareLaunchArgument('car_wheel_width', default_value=str(car_m['wheel_width'])),
        DeclareLaunchArgument('car_max_wheel_torque', default_value=str(car_m['max_wheel_torque'])),
        DeclareLaunchArgument('car_max_wheel_acceleration', default_value=str(car_m['max_wheel_acceleration'])),
        DeclareLaunchArgument('car_max_linear_velocity', default_value=str(car_m['max_linear_velocity'])),
        DeclareLaunchArgument('car_max_angular_velocity', default_value=str(car_m['max_angular_velocity'])),
        DeclareLaunchArgument('car_body_length', default_value=str(car_m['body_length'])),
        DeclareLaunchArgument('car_body_width', default_value=str(car_m['body_width'])),
        DeclareLaunchArgument('car_body_height', default_value=str(car_m['body_height'])),
        DeclareLaunchArgument('car_body_mass', default_value=str(car_m['body_mass'])),
        DeclareLaunchArgument('car_payload_mass', default_value=str(car_m['payload_mass'])),
        DeclareLaunchArgument('car_cmd_deadman_timeout_s', default_value=str(car_m['cmd_deadman_timeout_s'])),
        DeclareLaunchArgument('car_wheel_mu', default_value=str(car_m.get('wheel_mu', 1.0))),
        DeclareLaunchArgument('car_wheel_mu2', default_value=str(car_m.get('wheel_mu2', 0.2))),
        DeclareLaunchArgument('car_cmd_delay_s', default_value=str(car_m.get('cmd_delay_s', 0.0))),
        DeclareLaunchArgument(
            'car_enable_lidar', default_value='true', choices=['true', 'false'],
            description='是否启用车载 3D GPU LiDAR 插件（false 仅用于 P0-1 传感器消融，保留整套地面栈）'),
        # 目标（spawn 位同样可覆盖；`auto` = 用 config 缺省）
        *spawn_args[4:],
        DeclareLaunchArgument('target_body_length', default_value=str(tgt_m['body_length'])),
        DeclareLaunchArgument('target_body_width', default_value=str(tgt_m['body_width'])),
        DeclareLaunchArgument('target_body_height', default_value=str(tgt_m['body_height'])),
        DeclareLaunchArgument('target_body_mass', default_value=str(tgt_m['body_mass'])),
        DeclareLaunchArgument(
            'target_controlled', default_value='false',
            description='目标模型模式：false=被动失重；'
                        'true=PX4 可控机型（merge x500，由第二 PX4 实例控制）'),
        DeclareLaunchArgument(
            'world_obstacles', default_value='auto',
            description='地图障碍一致性检查：auto | static | none'),
        DeclareLaunchArgument(
            'world_map', default_value=DEFAULT_WORLD_MAP,
            description='地图几何：' + ' | '.join(WORLD_MAPS)),
        DeclareLaunchArgument(
            'gui_render_backend', default_value='auto', choices=['auto', 'software'],
            description='渲染后端：auto（系统默认）| software'),
        # ADR-0038：事务式 spawn 的就绪上界（**墙钟**）。这是"愿意等多久"的上限，
        # 不是"等多久就认为就绪"的判据——判据是 create 服务 + 世界时钟推进 + 实体存在。
        DeclareLaunchArgument(
            'spawn_ready_timeout_s', default_value='120.0',
            description='事务式 spawn 的世界就绪上界（墙钟秒；就绪即创建，不空等）'),
        # **实体存在性校验窗口**（秒）。与上面的"世界就绪上界"是**两个**判据：
        # 前者等 create 服务/时钟，后者等"实体真的出现在 scene/info 里"。
        #
        # **为什么必须可配**：该值原先写死在 `scene_spawn_gate.py` 里（30 s）。
        # `dense_map`（数百个障碍；下述取自 620 个的版本）加载时，`agc_car` 从 create 请求到出现在 `scene/info`
        # 用了 **30.13 s** —— 紧贴 30 s 上限，差 0.13 s 就判失败。而 `agc_car` 其实已由
        # `world_bringup` 预创建（日志里 "already exists"），gate 只是在等确认。
        # 场景越密这个窗口越紧，写死等于让"世界大一点"变成"随机启动失败"。
        # 默认 60 s（原写死 30 s 的两倍）： `dense_map` 已用到 30.13 s，
        # 30 s 没有余量。这是**上界**不是延时——实体一出现就立刻继续，不会空等。
        DeclareLaunchArgument(
            'spawn_verify_timeout_s', default_value='60.0',
            description='每个实体创建后等待其出现在 scene/info 的上界（墙钟秒）；'
                        '就绪即继续、不空等'),
        DeclareLaunchArgument(
            'perception_container_name', default_value='agc_perception_container',
            description='高频感知组件容器名（与 ros_gz_bridge 同进程 intra-process 零拷贝；'
                        '置空退回独立 parameter_bridge 进程）'),
        DeclareLaunchArgument(
            'control_container', default_value='',
            description='非空时将控制话题移到独立容器，保留高带宽感知进程内桥'),
        DeclareLaunchArgument(
            'step_mode', default_value=DEFAULT_STEP_MODE, choices=list(STEP_MODES),
            description='仿真步进模式：realtime（连续实时，默认）| lockstep_sync（同步锁步加速）'),
        DeclareLaunchArgument(
            'sim_rtf', default_value='auto',
            description='仿真 RTF 上限：auto（realtime=1.0，lockstep_sync=0.0 不限速）| 有限非负数值'),
        DeclareLaunchArgument(
            'start_paused', default_value='auto', choices=['auto', 'true', 'false'],
            description='是否以暂停态启动 Gazebo：auto=false（启动期推进以过 PX4/spawn 门，'
                        'lockstep_sync 由步进控制器在任务进入活跃态后接管暂停）'),
        DeclareLaunchArgument(
            'step_default_dt_s', default_value='0.1',
            description='lockstep_sync 模式下 /agc/sim/step 缺省单拍仿真步长（秒，默认 0.1=25 物理拍）'),
        DeclareLaunchArgument(
            'step_require_map', default_value='false', choices=['true', 'false'],
            description='锁步管线是否要求新鲜有效的导航地图（完整地面栈启用）'),
        DeclareLaunchArgument(
            'step_map_max_lag_s', default_value='0.55',
            description='锁步导航地图最大仿真时间滞后（秒，默认略长于 2 Hz 出图周期）'),
    ]

    def _bridge_parameters(config_file):
        return [{
            'config_file': config_file,
            'expand_gz_topic_names': True,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }]

    def _bridge_container(container, executable, routes):
        # Gazebo Transport can still hold a subscription callback during shutdown.
        # Pin its bridge DSO until process exit, past the component manager's unload.
        bridge_library = os.path.join(get_package_prefix('ros_gz_bridge'), 'lib',
                                      'libros_gz_bridge.so')
        return ComposableNodeContainer(
            name=container, namespace='', package='rclcpp_components', executable=executable,
            additional_env={'LD_PRELOAD': [bridge_library, ' ',
                                           EnvironmentVariable('LD_PRELOAD', default_value='')]},
            composable_node_descriptions=[
                ComposableNode(
                    package='ros_gz_bridge', plugin='ros_gz_bridge::RosGzBridge', name=name,
                    parameters=_bridge_parameters(config_file),
                    extra_arguments=[{'use_intra_process_comms': intra_process}],
                ) for name, config_file, intra_process in routes
            ],
            output='screen',
        )

    def _wire_topic_bridges(context):
        perception = LaunchConfiguration('perception_container_name').perform(context).strip()
        control = LaunchConfiguration('control_container').perform(context).strip()
        if not control and not perception:
            return [Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
                         parameters=_bridge_parameters(bridge_cfg), output='screen')]
        if control and (not perception or control == perception):
            raise RuntimeError('control_container requires a distinct perception_container_name')

        # Gazebo keeps publishing /clock while paused. DDS delivery avoids waking an
        # intra-process guard condition from its receive thread during ROS shutdown.
        control_topics = {'/agc/sim/ground_odom_raw', '/model/agc_car/cmd_vel',
                          '/agc/ground/contact'}
        entries = _load_yaml(bridge_cfg)
        clock = [entry for entry in entries if entry['ros_topic_name'] == '/clock']
        remaining = [entry for entry in entries if entry['ros_topic_name'] != '/clock']
        low = [entry for entry in remaining if entry['ros_topic_name'] in control_topics]
        if len(clock) != 1 or (control and (len(low) != len(control_topics) or
                                           {e['ros_topic_name'] for e in low} != control_topics)):
            raise RuntimeError('bridge.yaml must define each control topic exactly once')
        high = [entry for entry in remaining if entry['ros_topic_name'] not in control_topics]
        staging = tempfile.TemporaryDirectory(prefix='agc-bridges-')
        try:
            def write_config(name, rows):
                path = os.path.join(staging.name, name + '.yaml')
                with open(path, 'w', encoding='utf-8') as stream:
                    yaml.safe_dump(rows, stream)
                return path

            clock_bridge = ('ros_gz_clock_bridge', write_config('clock', clock), False)
            sensor_bridge = ('ros_gz_bridge', write_config(
                'perception', high if control else remaining), True)
            actions = [
                RegisterEventHandler(OnShutdown(on_shutdown=[
                    OpaqueFunction(function=lambda _context: staging.cleanup()),
                ]))
            ]
            if control:
                control_bridge = ('ros_gz_control_bridge', write_config('control', low), True)
                actions.append(_bridge_container(control, 'component_container',
                                                 [clock_bridge, control_bridge]))
            # Depth and point clouds keep their existing high-bandwidth intra-process delivery.
            actions.append(_bridge_container(perception, 'component_container_mt',
                                             [sensor_bridge] if control else [clock_bridge, sensor_bridge]))
            return actions
        except BaseException:
            staging.cleanup()
            raise

    # ros_gz 桥（set_pose 服务，CLI 形式）
    # 本机 ros_gz_bridge(1.0.24) 的 YAML 服务条目在 factory 侧会因空 topic 名崩溃，
    # 故该服务以 CLI 形式桥接（等价），见 config/bridge.yaml 注释。
    set_pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='set_pose_bridge',
        arguments=['/world/agc_world/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
    )

    # spawn 车（xacro → SDF 字符串）
    car_desc = Command([
        FindExecutable(name='xacro'), ' ', car_xacro,
        ' wheel_separation:=', LaunchConfiguration('car_wheel_separation'),
        ' wheel_radius:=', LaunchConfiguration('car_wheel_radius'),
        ' wheel_width:=', LaunchConfiguration('car_wheel_width'),
        ' max_wheel_torque:=', LaunchConfiguration('car_max_wheel_torque'),
        ' max_wheel_acceleration:=', LaunchConfiguration('car_max_wheel_acceleration'),
        ' max_linear_velocity:=', LaunchConfiguration('car_max_linear_velocity'),
        ' max_angular_velocity:=', LaunchConfiguration('car_max_angular_velocity'),
        ' body_length:=', LaunchConfiguration('car_body_length'),
        ' body_width:=', LaunchConfiguration('car_body_width'),
        ' body_height:=', LaunchConfiguration('car_body_height'),
        ' body_mass:=', LaunchConfiguration('car_body_mass'),
        ' payload_mass:=', LaunchConfiguration('car_payload_mass'),
        ' cmd_deadman_timeout_s:=', LaunchConfiguration('car_cmd_deadman_timeout_s'),
        ' wheel_mu:=', LaunchConfiguration('car_wheel_mu'),
        ' wheel_mu2:=', LaunchConfiguration('car_wheel_mu2'),
        ' cmd_delay_s:=', LaunchConfiguration('car_cmd_delay_s'),
        ' enable_lidar:=', LaunchConfiguration('car_enable_lidar'),
    ])
    # spawn 车 / 目标（坐标在 OpaqueFunction 内**解析后**注入——`auto` 落到 config 缺省，
    # 显式值时逐值使用；同时把生效值打印出来，便于与复位日志逐项比对）。
    #
    # ADR-0038：**事务式创建**替代 `TimerAction(period=15.0)` 盲等。
    # 原实现无论 Gazebo 是否就绪都固定等 15 s：就绪快则白等，就绪慢则 spawn 失败且无人重试。
    # `scene_spawn_gate` 核对 create、时钟与初始场景，再逐个创建并校验实体。
    # 失败有界重试并**非零退出**；成功后发布 `/agc/sim/entities_ready`（latched），
    # 供上层（PX4 / 复位 / 感知）作为**真实就绪信号**依赖。
    def _spawn_gate(context):
        kw = _spawn_kwargs(context)
        step_mode_val = resolve_step_mode(LaunchConfiguration('step_mode').perform(context))
        allow_paused = resolve_start_paused(
            LaunchConfiguration('start_paused').perform(context), step_mode_val)
        entities = []
        if LaunchConfiguration('spawn_car').perform(context) == 'true':
            entities.append(('--entity=agc_car', 'car', car_desc))
        entities.append(('--entity=target_uav', 'target', target_desc))
        spawn = []
        for entity_arg, key, description in entities:
            pose = [kw[f'{key}_{axis}'] for axis in ('x', 'y', 'z', 'yaw')]
            print(f'[world_bringup] spawn {key}={pose}')
            spawn.extend([entity_arg, '--pose=%s,%s,%s,0,0,%s' % tuple(pose),
                          ['--sdf=', description]])
        for observer in observer_spawns(LaunchConfiguration('fleet_observer_spawns').perform(context)):
            pose = tuple(observer[axis] for axis in ('x', 'y', 'z', 'yaw'))
            spawn.extend([f"--entity={observer['model']}", '--pose=%s,%s,%s,0,0,%s' % pose,
                          f'--sdf={OBSERVER_SDF}'])
        cmd = [
            FindExecutable(name='python3'),
            os.path.join(share, 'scripts', 'scene_spawn_gate.py'),
            '--world', 'agc_world',
            '--timeout-s', LaunchConfiguration('spawn_ready_timeout_s'),
            '--verify-timeout-s', LaunchConfiguration('spawn_verify_timeout_s'),
        ]
        if allow_paused:
            cmd.append('--allow-paused')
        cmd.extend(spawn)
        return ExecuteProcess(cmd=cmd, output='screen')

    step_controller = Node(
        package='agc_sim',
        executable='sim_step_controller',
        name='sim_step_controller',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'world_name': 'agc_world',
            'physics_dt_s': 0.004,
            'default_step_dt_s': ParameterValue(
                LaunchConfiguration('step_default_dt_s'), value_type=float),
            'require_map': ParameterValue(LaunchConfiguration('step_require_map'), value_type=bool),
            'map_max_lag_s': ParameterValue(
                LaunchConfiguration('step_map_max_lag_s'), value_type=float),
        }],
        condition=LaunchConfigurationEquals('step_mode', 'lockstep_sync'),
        output='screen',
    )

    # spawn 目标（与车同一条 OpaqueFunction，见上；此处只构造模型描述串）
    target_desc = Command([
        FindExecutable(name='xacro'), ' ', target_xacro,
        ' controlled:=', LaunchConfiguration('target_controlled'),
        ' body_length:=', LaunchConfiguration('target_body_length'),
        ' body_width:=', LaunchConfiguration('target_body_width'),
        ' body_height:=', LaunchConfiguration('target_body_height'),
        ' body_mass:=', LaunchConfiguration('target_body_mass'),
    ])

    ld = LaunchDescription()
    for a in declared:
        ld.add_action(a)
    ld.add_action(Node(package='agc_sim', executable='sensor_transforms.py',
                       output='screen'))
    # 模型与材质资源路径：agc_car 的 mesh 用 `model://agc_car/...`（sim_models），
    # agc_world.sdf 的贴图用 `package://agc_sim/materials/albedo/...`（share_parent），
    # 两者均追加到 GZ_SIM_RESOURCE_PATH（不覆盖 air_bringup 追加的 PX4 模型库）。
    sim_models = os.path.join(share, 'models')
    share_parent = os.path.dirname(share)
    ld.add_action(AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.pathsep.join((sim_models, share_parent)), prepend=True))
    # （ADR-0010）：gz 进程加载 GZ 侧末端失效停车插件 agc_cmd_deadman。
    # 插件库装于 <pkg prefix>/lib（install/agc_sim/lib），追加到 GZ_SIM_SYSTEM_PLUGIN_PATH
    # （gz_sim.launch.py 会再并入 LD_LIBRARY_PATH，故内置系统插件仍可加载）。**追加**而非覆盖。
    plugin_dir = os.path.join(get_package_prefix('agc_sim'), 'lib')
    ld.add_action(AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', plugin_dir, prepend=True))
    ld.add_action(OpaqueFunction(function=_wire_topic_bridges))
    ld.add_action(set_pose_bridge)
    ld.add_action(step_controller)
    ld.add_action(_make_gz_sim(world_file, ros_gz_sim_launch, share, _spawn_gate))
    return ld
