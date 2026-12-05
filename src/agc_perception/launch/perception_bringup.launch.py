#!/usr/bin/env python3

"""perception_bringup —— 感知一键启动。

由上层 launch（air_bringup / m0_skeleton）**include**；参数配置文件 `config/perception.yaml`。

分段：
 * ：gt_bypass（真值旁路）+ ground_odom_adapter + gt_adapter
 * ：map_adapter

## 已退役的路线（用户裁定）

**① 视觉定位路径**（`perception_path=vision`，含 `camera_tf` + `vision_target`：像素检测 →
射线 × 高度平面求交 → `/agc/targets`）已**整体删除**（2026-11-04）。项目不做目标识别，
目标位置始终由真值给出。

**② `air_fusion`**（两路空中通道观测融合 → `/agc/targets` + `/agc/obstacles`）已**删除**
（2026-11-04）：目标位置既然只由真值给出，融合就没有独立价值。

**③ `air_perception` 与 `perception` 场景轴**（2026-11-06，用户裁定「彻底删」）：
`air_fusion` 退役后 `/agc/air/obs` 恒无订阅者，`sensors_file` 通道变体
（nominal / dropout / fov / no_target）在运行期**行为完全相同**，属"退役了功能但没退役
承载物"。本次一并删除：节点、4 个 `perception_sensors*.yaml`、场景 `perception` 轴、
`sensors_file` 解析/注入链、专项验收脚本。防复活闸门见
`scripts/checks/self/test_retirement_ledger.py`；处置依据见
[路线分支治理](../conventions/路线分支治理.md#retire) 5.2 台账。

`/agc/targets` 的唯一发布者是 `gt_adapter`（默认真值直通，可显式开启几何门控）；
`/agc/obstacles` 由 `nadir_projection` 发布，
`map_adapter` 以感知观测为 `/agc/map` 的唯一障碍来源，`obstacles_source` 只折入内容身份 hash。

`/agc/map` 链（map_adapter → /agc/map → costmap）**不在本次清退范围**：它是 `baseline`
命令源（规范 已批准分支）的组成部分，状态为「待建」，见治理规范 台账。
"""


import math
import os
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import yaml

from agc_control import DEFAULT_ODOM_CLOCK_SKEW_TOLERANCE_S
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


FALLBACK_WORLD_MAP = 'empty_field'
XACRO = '{http://www.ros.org/wiki/xacro}'
STL_TRIANGLE = struct.Struct('<12fH')


def _geometry_values(text, length, description):
    values = [float(value) for value in (text or '').split()]
    if len(values) != length or not all(map(math.isfinite, values)):
        raise ValueError(f'{description}: expected {length} finite numbers')
    return values


def _pose_values(element):
    pose = element.find('pose')
    if pose is None:
        return [0.0] * 6
    if pose.attrib:
        raise ValueError(f'{element.get("name")}: expected a local XYZ/RPY pose')
    return _geometry_values(pose.text, 6, f'{element.get("name")} pose')


def _visual_stl_bounds(visual, model_dir):
    mesh = visual.find('geometry/mesh')
    uri = mesh.findtext('uri', '').strip() if mesh is not None else ''
    prefix = 'model://agc_car/'
    relative = Path(uri.removeprefix(prefix))
    if (not uri.startswith(prefix) or relative.is_absolute() or '..' in relative.parts
            or relative.suffix.lower() != '.stl' or mesh.find('submesh') is not None):
        raise ValueError(f'{visual.get("name")}: expected an agc_car STL resource')
    scale = _geometry_values(mesh.findtext('scale', '1 1 1'), 3, f'{uri} scale')
    if min(scale) <= 0.0:
        raise ValueError(f'{uri}: STL scale must be positive')

    tx, ty, tz, roll, pitch, yaw = _pose_values(visual)
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    rotation = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    stl = (model_dir / relative).read_bytes()
    triangles = struct.unpack_from('<I', stl, 80)[0] if len(stl) >= 84 else 0
    if triangles == 0 or len(stl) != 84 + triangles * STL_TRIANGLE.size:
        raise ValueError(f'{uri}: expected a nonempty binary STL')

    minimum, maximum = [math.inf] * 3, [-math.inf] * 3
    for triangle in STL_TRIANGLE.iter_unpack(memoryview(stl)[84:]):
        for offset in (3, 6, 9):
            x, y, z = triangle[offset:offset + 3]
            vertex = (x * scale[0], y * scale[1], z * scale[2])
            for axis, (row, origin) in enumerate(zip(rotation, (tx, ty, tz))):
                coordinate = origin + row[0] * vertex[0] + row[1] * vertex[1] + row[2] * vertex[2]
                if not math.isfinite(coordinate):
                    raise ValueError(f'{uri}: nonfinite vertex')
                minimum[axis] = min(minimum[axis], coordinate)
                maximum[axis] = max(maximum[axis], coordinate)
    if any(lo >= hi for lo, hi in zip(minimum, maximum)):
        raise ValueError(f'{uri}: degenerate STL bounds')
    return minimum + maximum


def _car_visual_boxes(sdf, model_dir, model_params):
    model = sdf.find("./model[@name='agc_car']")
    if model is None:
        raise ValueError('car model is missing')
    base = model.find("link[@name='car/base_link']")
    if base is None or any(_pose_values(base)):
        raise ValueError('car/base_link must coincide with the model frame')
    visuals = base.findall('visual')
    if not visuals:
        raise ValueError('car/base_link has no visual geometry')
    boxes = [_visual_stl_bounds(visual, model_dir) for visual in visuals]

    # Each wheel rotates about Y. Its envelope comes from the wheel cylinder dimensions.
    radius = float(model_params['wheel_radius'])
    half_width = float(model_params['wheel_width']) / 2.0
    if not all(math.isfinite(v) and v > 0.0 for v in (radius, half_width)):
        raise ValueError('invalid car wheel dimensions')
    wheels = model.findall(f'{XACRO}wheel_link')
    names = {wheel.get('name') for wheel in wheels}
    if len(wheels) != 4 or len(names) != 4 or not all(names):
        raise ValueError('expected four distinct car wheels')
    for wheel in wheels:
        name = wheel.get('name')
        x, y, z, roll, pitch, yaw = _geometry_values(wheel.get('pose'), 6, f'{name} pose')
        joint = model.find(f"joint[child='car/{name}']")
        if (roll or pitch or yaw or joint is None or joint.findtext('parent') != 'car/base_link'
                or _geometry_values(joint.findtext('axis/xyz'), 3, f'{name} axis') != [0, 1, 0]):
            raise ValueError(f'{name}: expected alignment to the vehicle Y axis')
        boxes.append([x - radius, y - half_width, z - radius,
                      x + radius, y + half_width, z + radius])
    return [coordinate for box in boxes for coordinate in box]


def _check_geometry_fallback(context, *args, **kwargs):
    """包内回退副本只用于独立启动的空地。"""
    name = (LaunchConfiguration('world_map').perform(context) or FALLBACK_WORLD_MAP).strip()
    map_file_ = LaunchConfiguration('map_file').perform(context)
    obstacles_file_ = LaunchConfiguration('obstacles_file').perform(context)
    share = get_package_share_directory('agc_perception')
    fallback = (os.path.realpath(os.path.join(share, 'config', 'map.yaml')),
                os.path.realpath(os.path.join(share, 'config', 'obstacles.yaml')))
    using_fallback = (os.path.realpath(map_file_) == fallback[0]
                      or os.path.realpath(obstacles_file_) == fallback[1])
    if name != FALLBACK_WORLD_MAP and using_fallback:
        raise RuntimeError(
            'perception_bringup: world_map=%s 但 map_file/obstacles_file 指向包内回退副本'
            '（几何对应 %s）。其他地图须由上层派生注入。' % (name, FALLBACK_WORLD_MAP))
    return []


def generate_launch_description():
    share = get_package_share_directory('agc_perception')
    params_file = os.path.join(share, 'config', 'perception.yaml')
    default_obstacles_file = os.path.join(share, 'config', 'obstacles.yaml')
    default_map_file = os.path.join(share, 'config', 'map.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    target_source = LaunchConfiguration('target_source')
    # （ADR-0007）：地图几何文件由上层经**配置文件**派生注入（缺省 = 包内回退副本）。
    obstacles_file = LaunchConfiguration('obstacles_file')
    map_file = LaunchConfiguration('map_file')
    # （ADR-0007）：场景 / 源版本 → 折入地图内容身份 hash（诊断，非 ABI）
    scenario_version = LaunchConfiguration('scenario_version')

    declared = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('target_gate', default_value='off', choices=['off', 'on']),
        DeclareLaunchArgument('clock_skew_tolerance_s',
                              default_value=DEFAULT_ODOM_CLOCK_SKEW_TOLERANCE_S),
        DeclareLaunchArgument('target_occlusion_floor_m', default_value='0.0'),
        DeclareLaunchArgument('entities', default_value='all', choices=['target', 'air', 'all']),
        # `target_source` 保留：gt_adapter 用它决定自己是否发布 `/agc/targets`。
        # air_fusion 已退役，故**唯一有效值**是 `gt_adapter`（其它值 = gt_adapter 不发布 → 无目标源）。
        DeclareLaunchArgument('target_source', default_value='gt_adapter',
                              description='契约 /agc/target/source：gt_adapter（air_fusion 已退役）'),
        DeclareLaunchArgument('obstacles_file', default_value=default_obstacles_file,
                              description='障碍真值文件（缺省 = 包内默认；none 场景传空障碍文件）'),
        DeclareLaunchArgument('map_file', default_value=default_map_file,
                              description='地图几何文件（缺省 = 包内回退副本；由上层按单一几何来源派生注入）'),
        # 地图名。**回退副本只支持 minimal**——standalone 启动若声明非 minimal 地图
        # （且未显式给派生文件），必须显式报错（比静默用错几何好）。
        DeclareLaunchArgument('world_map', default_value=FALLBACK_WORLD_MAP,
                              description='地图名；'
                                          '回退副本仅支持 minimal，其余须由上层派生注入'),
        DeclareLaunchArgument('scenario_version', default_value='',
                              description='场景 / 源版本（由上层按场景轴选择；折入地图内容身份 hash）'),
        DeclareLaunchArgument(
            'obstacle_sources', default_value='',
            description='map_adapter 障碍地图源覆盖（空=沿用 perception.yaml；'
                        '可选逗号分隔 nadir_projection,car_lidar | car_lidar | nadir_projection）'),
        DeclareLaunchArgument(
            'target_container', default_value='',
            description='外部高频感知容器名（非空时以 LoadComposableNodes 注入以与 ros_gz_bridge '
                        '共享进程内零拷贝；空时自行拉起 agc_perception_container）'),
        DeclareLaunchArgument(
            'control_container', default_value='',
            description='拆分拓扑的外部控制桥容器；非空时承载地面 odom 适配及其真值源'),
    ]

    sim = Path(get_package_share_directory('agc_sim'))
    car = yaml.safe_load((sim / 'config/car.yaml').read_text())['agc_sim']['car']
    model = car['model']
    car_model_dir = sim / 'models/agc_car'
    sdf = ET.parse(car_model_dir / 'agc_car.sdf.xacro')
    extrinsics = yaml.safe_load((sim / 'config/sensor_extrinsics.yaml').read_text())
    ground_lidar = extrinsics['car_lidar']
    overhead = extrinsics['drone_nadir']
    mount = ground_lidar['pose']
    scan = sdf.find(".//link[@name='car/lidar_link']//sensor[@name='lidar3d']/lidar/scan")
    max_points = int(scan.findtext('horizontal/samples')) * int(scan.findtext('vertical/samples'))
    roof_height = float(car['spawn']['z']) + mount[2]
    lidar_params = {'lidar_max_points': max_points,
                    'lidar_h_top_m': roof_height,
                    'lidar_h_min_m': float(car['perception']['min_obstacle_height_m'])}
    common = [params_file, {'use_sim_time': use_sim_time}]

    intra = [{'use_intra_process_comms': True}]
    car_visual_boxes = _car_visual_boxes(sdf, car_model_dir, model)

    # ---- 组件描述：同一多线程感知容器内共享 DDS Participant 与进程内零拷贝 ----
    gt_bypass_comp = ComposableNode(
        package='agc_perception',
        plugin='agc_perception::GtBypass',
        name='gt_bypass',
        parameters=common,
        extra_arguments=intra,
    )
    ground_odom_comp = ComposableNode(
        package='agc_perception',
        plugin='agc_perception::GroundOdomAdapter',
        name='ground_odom_adapter',
        parameters=common + [{'clock_skew_tolerance_s': ParameterValue(
            LaunchConfiguration('clock_skew_tolerance_s'), value_type=float)}],
        extra_arguments=intra,
    )
    gt_adapter_comp = ComposableNode(
        package='agc_perception',
        plugin='agc_perception::GtAdapter',
        name='gt_adapter',
        parameters=common + [extrinsics['drone_front'], {
            'target_source': target_source,
            'obstacles_file': obstacles_file,
            'gate_enabled': ParameterValue(
                EqualsSubstitution(LaunchConfiguration('target_gate'), 'on'), value_type=bool),
        }],
        extra_arguments=intra,
    )
    map_adapter_comp = ComposableNode(
        package='agc_perception',
        plugin='agc_perception::MapAdapter',
        name='map_adapter',
        parameters=common + [lidar_params, {
            'camera_frame': overhead['camera_frame'],
            'cam_info_topic': overhead['camera_info_topic'],
            'footprint_topic': overhead['footprint_topic'],
            'body_frame': ground_lidar['body_frame'],
            'lidar_frame': ground_lidar['cloud_frame'],
            'lidar_topic': ground_lidar['points_topic'],
            'map_file': map_file,
            'self_filter_half_length_m': model['body_length'] / 2,
            'self_filter_half_width_m': model['body_width'] / 2,
            'obstacles_file': obstacles_file,
            # 障碍唯一来源 = 感知观测；该值只折入内容身份 hash，不控制加载分支。
            'obstacles_source': 'nadir_depth_car_lidar',
            'scenario_version': scenario_version,
        }],
        extra_arguments=intra,
    )
    # 正下视只读 RGBD 深度；语义标签不参与在线感知。
    nadir_comp = ComposableNode(
        package='agc_perception',
        plugin='agc_perception::NadirProjection',
        name='nadir_projection',
        parameters=common + [{
            'car_visual_boxes': car_visual_boxes,
            'camera_info_topic': overhead['camera_info_topic'],
            'footprint_topic': overhead['footprint_topic'],
            'h_min_m': lidar_params['lidar_h_min_m'],
            'require_ground_pose': ParameterValue(
                PythonExpression(["'", LaunchConfiguration('entities'), "' == 'all'"]),
                value_type=bool),
            'target_occlusion_floor_m': ParameterValue(
                LaunchConfiguration('target_occlusion_floor_m'), value_type=float),
        }],
        extra_arguments=intra,
    )

    def _wire_perception_container(context):
        target = LaunchConfiguration('target_container').perform(context).strip()
        control = LaunchConfiguration('control_container').perform(context).strip()
        entities = LaunchConfiguration('entities').perform(context).strip()
        raw_sources = LaunchConfiguration('obstacle_sources').perform(context).strip()
        map_adapter_node = map_adapter_comp
        if raw_sources:
            parsed_sources = [item.strip() for item in raw_sources.split(',') if item.strip()]
            valid_sources = {'nadir_projection', 'car_lidar'}
            if (not parsed_sources or len(set(parsed_sources)) != len(parsed_sources)
                    or any(item not in valid_sources for item in parsed_sources)):
                raise RuntimeError(
                    'perception_bringup: invalid obstacle_sources=%r '
                    '(expected unique nadir_projection and/or car_lidar)' % raw_sources)
            map_adapter_node = ComposableNode(
                package='agc_perception',
                plugin='agc_perception::MapAdapter',
                name='map_adapter',
                parameters=list(map_adapter_comp.parameters) + [{'obstacle_sources': parsed_sources}],
                extra_arguments=intra,
            )
        odom_components = [gt_bypass_comp]
        if entities == 'all':
            odom_components.append(ground_odom_comp)
        components = [] if control else odom_components.copy()
        if entities != 'target':
            components.extend([gt_adapter_comp, map_adapter_node, nadir_comp])
        actions = []
        if control:
            # 适配器并不消费桥出的 raw odom；必须同时搬走其 gt_bypass 真值源。
            if control == (target or 'agc_perception_container'):
                raise RuntimeError('control_container must differ from the perception container')
            actions.append(LoadComposableNodes(
                target_container=control, composable_node_descriptions=odom_components,
            ))
        if target and components:
            actions.append(LoadComposableNodes(
                target_container=target, composable_node_descriptions=components,
            ))
        elif not target and components:
            actions.append(ComposableNodeContainer(
                name='agc_perception_container', namespace='', package='rclcpp_components',
                executable='component_container_mt', composable_node_descriptions=components,
                output='screen',
            ))
        return actions

    ld = LaunchDescription()
    for a in declared:
        ld.add_action(a)
    ld.add_action(OpaqueFunction(function=_check_geometry_fallback))
    ld.add_action(OpaqueFunction(function=_wire_perception_container))
    return ld
