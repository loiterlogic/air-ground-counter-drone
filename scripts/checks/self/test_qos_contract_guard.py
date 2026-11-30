"""Offline QoS policy contract & middleware monitoring guard.

Verifies:
1. Production C++ and Python nodes use centralized QoS profiles from `agc_control`
   (`sensorStreamQoS` / `controlCmdQoS` / `stateLatchedQoS` / `eventReliableQoS` /
   `px4OutQoS` / `px4InQoS`) rather than raw magic integer depths or ad-hoc `QoSProfile` /
   `rclcpp::QoS(...)` / `rclcpp::SensorDataQoS(...)`.
2. Production nodes wire `QosEventMonitor` (directly or via `AgcLifecycleNode`) so QoS
   and type mismatches produce explicit error logs and anomaly accounting instead of silent drops.
3. The pure-core OMG DDS RxO compatibility matrix holds for all canonical AGC topic links
   (including PX4 uXRCE-DDS and `ros_gz_bridge`), and rejects known-incompatible pairs.
"""

from __future__ import annotations

import ast
from pathlib import Path
import re
import sys


ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'agc_control'))

from agc_control.qos_profiles import (  # noqa: E402
    QosSpec,
    check_qos_compatibility,
    control_cmd_spec,
    event_reliable_spec,
    px4_in_spec,
    px4_out_spec,
    sensor_stream_spec,
    state_latched_spec,
)


PROD_CPP_NODES = (
    'src/agc_air/src/offboard_interface.cpp',
    'src/agc_air/src/px4_adapter.cpp',
    'src/agc_air/src/standoff_follower.cpp',
    'src/agc_air/src/takeoff_controller.cpp',
    'src/agc_air/src/trajectory_tracker.cpp',
    'src/agc_perception/src/gt_bypass.cpp',
    'src/agc_perception/src/ground_odom_adapter.cpp',
    'src/agc_perception/src/gt_adapter.cpp',
    'src/agc_perception/src/map_adapter.cpp',
    'src/agc_perception/src/nadir_projection.cpp',
    'src/agc_ground/src/ground_drive_relay.cpp',
    'src/agc_ground/src/ground_safety_filter.cpp',
    'src/agc_ground/src/hybrid_astar_se2_planner.cpp',
    'src/agc_ground/src/ground_baseline.cpp',
    'src/agc_task/src/task_manager.cpp',
    'src/agc_task/src/link_loss_gate.cpp',
    'src/agc_task/src/scenario_reset.cpp',
    'src/agc_task/src/target_takeoff_guard.cpp',
    'src/agc_task/src/run_logger.cpp',
)

PROD_PY_NODES = (
    'src/agc_task/scripts/link_loss_monitor.py',
    'src/agc_task/scripts/target_driver.py',
    'src/agc_task/scripts/viz_markers.py',
    'src/agc_rl/agc_rl/env.py',
    'src/agc_rl/agc_rl/high_level_node.py',
    'src/agc_rl/agc_rl/inference_node.py',
    'src/agc_sim/scripts/scene_spawn_gate.py',
    'src/agc_sim/scripts/startup_gate.py',
)

_CPP_ADHOC_QOS = re.compile(r'\brclcpp::(?:QoS|SensorDataQoS)\s*\(')
_CPP_MAGIC_QOS = re.compile(
    r'create_(?:publisher|subscription)\s*<[^>]+>\s*\([^;]*?,\s*\d+\s*[,)]',
    re.S,
)


def _strip_cpp_comments(text: str) -> str:
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)
    text = re.sub(r'//[^\n]*', '', text)
    return text


def test_prod_cpp_nodes_use_centralized_qos_profiles_and_monitor():
    violations: list[str] = []
    for rel in PROD_CPP_NODES:
        path = ROOT / rel
        assert path.is_file(), f'missing C++ node source: {rel}'
        code = _strip_cpp_comments(path.read_text(encoding='utf-8'))

        if _CPP_ADHOC_QOS.search(code):
            violations.append(f'{rel}: uses ad-hoc rclcpp::QoS()/SensorDataQoS() instead of agc_control profiles')

        for m in _CPP_MAGIC_QOS.finditer(code):
            snippet = ' '.join(m.group(0).split())[:100]
            violations.append(f'{rel}: magic integer QoS depth in {snippet}')

        uses_monitor = (
            'qos_monitor_' in code
            or 'makePubOptions(' in code
            or 'makeSubOptions(' in code
        )
        if not uses_monitor:
            violations.append(f'{rel}: missing QosEventMonitor wiring')

    assert not violations, 'C++ QoS contract violations:\n' + '\n'.join(violations)


def test_prod_python_nodes_use_centralized_qos_profiles_and_monitor():
    violations: list[str] = []
    for rel in PROD_PY_NODES:
        path = ROOT / rel
        assert path.is_file(), f'missing Python node source: {rel}'
        src = path.read_text(encoding='utf-8')
        tree = ast.parse(src, filename=rel)

        if 'agc_control.qos_profiles' not in src:
            violations.append(f'{rel}: does not import agc_control.qos_profiles')
        if 'QosEventMonitor' not in src:
            violations.append(f'{rel}: missing QosEventMonitor wiring')

        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            func = node.func
            name = func.attr if isinstance(func, ast.Attribute) else (
                func.id if isinstance(func, ast.Name) else ''
            )
            if name == 'QoSProfile':
                violations.append(f'{rel}:{node.lineno}: ad-hoc QoSProfile() call')
            elif name == 'create_publisher' and len(node.args) >= 3:
                qos_arg = node.args[2]
                if isinstance(qos_arg, ast.Constant) and isinstance(qos_arg.value, int):
                    violations.append(f'{rel}:{node.lineno}: magic integer QoS {qos_arg.value} in create_publisher')
            elif name == 'create_subscription' and len(node.args) >= 4:
                qos_arg = node.args[3]
                if isinstance(qos_arg, ast.Constant) and isinstance(qos_arg.value, int):
                    violations.append(f'{rel}:{node.lineno}: magic integer QoS {qos_arg.value} in create_subscription')

    assert not violations, 'Python QoS contract violations:\n' + '\n'.join(violations)


def test_canonical_agc_topic_graph_is_rxo_compatible():
    # External producers modeled faithfully from PX4 uXRCE-DDS and ros_gz_bridge config
    gz_sensor_data = QosSpec(depth=5, reliability='BEST_EFFORT', durability='VOLATILE')
    gz_default_reliable = QosSpec(depth=10, reliability='RELIABLE', durability='VOLATILE')
    px4_fmu_out = QosSpec(depth=5, reliability='BEST_EFFORT', durability='TRANSIENT_LOCAL')
    px4_fmu_in_reader = QosSpec(depth=5, reliability='BEST_EFFORT', durability='VOLATILE')

    canonical_links = [
        # (topic, offered_spec, requested_spec)
        ('/fmu/out/vehicle_odometry', px4_fmu_out, px4_out_spec()),
        ('/fmu/out/vehicle_status', px4_fmu_out, px4_out_spec()),
        ('/fmu/out/vehicle_odometry (startup_gate probe)', px4_fmu_out, sensor_stream_spec()),
        ('/fmu/in/trajectory_setpoint', px4_in_spec(), px4_fmu_in_reader),
        ('/agc/air/nadir/depth', gz_sensor_data, sensor_stream_spec()),
        ('/agc/air/nadir/camera_info', gz_sensor_data, sensor_stream_spec()),
        ('/agc/car_lidar/points', gz_sensor_data, sensor_stream_spec()),
        ('/agc/ground/scan', gz_sensor_data, sensor_stream_spec()),
        ('/agc/ground/contact', gz_default_reliable, event_reliable_spec()),
        ('/clock', gz_default_reliable, sensor_stream_spec()),
        ('/model/agc_car/cmd_vel', control_cmd_spec(), gz_default_reliable),
        ('/agc/air/odom', sensor_stream_spec(), sensor_stream_spec()),
        ('/agc/ground/odom', sensor_stream_spec(), sensor_stream_spec()),
        ('/agc/ground/cmd_vel_raw', control_cmd_spec(), control_cmd_spec()),
        ('/agc/ground/cmd_vel', control_cmd_spec(), control_cmd_spec()),
        ('/agc/targets', control_cmd_spec(), control_cmd_spec()),
        ('/agc/gt/agc_car', control_cmd_spec(), control_cmd_spec()),
        ('/agc/map', state_latched_spec(), state_latched_spec()),
        ('/agc/obstacle_footprints', control_cmd_spec(), control_cmd_spec()),
        ('/agc/task/state', state_latched_spec(), state_latched_spec()),
        ('/agc/ground/safety_status', state_latched_spec(), state_latched_spec()),
        ('/agc/task/link_loss_confirm', event_reliable_spec(), event_reliable_spec()),
    ]
    for topic, pub_spec, sub_spec in canonical_links:
        res = check_qos_compatibility(pub_spec, sub_spec)
        assert res.compatible, f'{topic} QoS mismatch: {res.summary}'

    # Negative regression cases (prove the pure-core RxO check can fail red)
    assert check_qos_compatibility(px4_fmu_out, control_cmd_spec()).summary == 'RELIABILITY'
    assert check_qos_compatibility(control_cmd_spec(), state_latched_spec()).summary == 'DURABILITY'
    assert check_qos_compatibility(control_cmd_spec(0), control_cmd_spec(100)).summary == 'DEADLINE'
    assert check_qos_compatibility(control_cmd_spec(250), control_cmd_spec(100)).summary == 'DEADLINE'
