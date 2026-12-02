"""Production lifecycle endpoints with simulated telemetry; PX4 SITL is not needed."""

import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import rclpy
from agc_control.qos_profiles import (
    control_cmd_qos, px4_in_qos, px4_out_qos, sensor_stream_qos, state_latched_qos,
)
from agc_msgs.msg import AirControlPermit, AirTrajectoryCommand, AirVehicleStatus
from ament_index_python.packages import get_package_prefix
from bond.msg import Status as BondStatus
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleOdometry, VehicleStatus
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger


@pytest.fixture
def ros(tmp_path):
    domain = 205 + os.getpid() % 20
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('air_backend_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    children = []
    log = tmp_path / 'air.log'

    def wait(predicate, timeout=4.0, drive=lambda: None):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            drive()
            executor.spin_once(timeout_sec=0.01)
            if predicate():
                return
        pytest.fail(f'condition timed out\n{log.read_text()}')

    with log.open('w') as output:
        def launch(executable, *args, namespace='', bond=False):
            path = Path(get_package_prefix('agc_air')) / 'lib/agc_air' / executable
            bond_period = '0.1' if bond else '0.0'
            children.append(subprocess.Popen(
                [str(path), '--ros-args', '-p', f'bond_heartbeat_period:={bond_period}', *args],
                env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
                stdout=output, stderr=subprocess.STDOUT))
            change = node.create_client(ChangeState, f'{namespace}/{executable}/change_state')
            assert change.wait_for_service(timeout_sec=10), log.read_text()
            for phase in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                future = change.call_async(ChangeState.Request(transition=Transition(id=phase)))
                wait(future.done)
                assert future.result().success, log.read_text()
            return children[-1]

        try:
            yield node, wait, launch
        finally:
            for child in children:
                child.terminate()
            for child in children:
                try:
                    child.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=2)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)


def test_px4_preflight_retry_and_status_loss(ros):
    node, wait, launch = ros
    odom_pub = node.create_publisher(VehicleOdometry, '/fmu/out/vehicle_odometry', px4_out_qos())
    status_pub = node.create_publisher(VehicleStatus, '/fmu/out/vehicle_status', px4_out_qos())
    commands, setpoints, normalized = [], [], []
    node.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', commands.append, px4_in_qos())
    node.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint',
                             setpoints.append, px4_in_qos())
    node.create_subscription(AirVehicleStatus, '/agc/air/status', normalized.append, control_cmd_qos())
    launch('px4_adapter')
    launch('takeoff_controller', '-p', 'arm_after_setpoints:=5', '-p', 'offboard_after_setpoints:=3',
           '-p', 'arm_retry_ticks:=100', '-p', 'status_timeout_s:=0.3', '-p', 'setpoint_rate_hz:=25.0')

    def drive(preflight=False, armed=False, offboard=False, failsafe=False, *, status=True):
        stamp_us = node.get_clock().now().nanoseconds // 1000
        odom_pub.publish(VehicleOdometry(
            timestamp=stamp_us, pose_frame=VehicleOdometry.POSE_FRAME_NED,
            velocity_frame=VehicleOdometry.VELOCITY_FRAME_NED, q=[1., 0., 0., 0.]))
        if status:
            status_pub.publish(VehicleStatus(
                timestamp=stamp_us, pre_flight_checks_pass=preflight, failsafe=failsafe,
                arming_state=(VehicleStatus.ARMING_STATE_ARMED if armed else
                              VehicleStatus.ARMING_STATE_DISARMED),
                nav_state=(VehicleStatus.NAVIGATION_STATE_OFFBOARD if offboard else
                           VehicleStatus.NAVIGATION_STATE_MANUAL)))

    wait(lambda: len(setpoints) >= 12 and normalized, drive=drive)
    assert not commands
    assert normalized[-1].backend_mode == 'px4_uxrce'
    assert normalized[-1].schema_version == AirVehicleStatus.VERSION
    assert not normalized[-1].failsafe
    assert normalized[-1].nav_state == AirVehicleStatus.NAV_OTHER
    assert normalized[-1].arming_state == AirVehicleStatus.ARM_DISARMED
    assert {ep.node_name for ep in node.get_subscriptions_info_by_topic('/fmu/out/vehicle_status')} == {
        'px4_adapter'}
    # Readiness goes true well after both warmup ticks, but before the four-second retry interval.
    wait(lambda: len(commands) == 1, timeout=0.8, drive=lambda: drive(preflight=True))
    assert commands[0].command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
    wait(lambda: len(commands) == 2, timeout=0.8, drive=lambda: drive(preflight=True, armed=True))
    assert commands[1].command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE
    wait(lambda: any(sp.position[2] < -2.0 for sp in setpoints),
         drive=lambda: drive(True, True, True))
    wait(lambda: normalized and normalized[-1].failsafe,
         drive=lambda: drive(True, True, True, True))
    assert not normalized[-1].offboard and not normalized[-1].preflight_pass
    assert normalized[-1].nav_state == AirVehicleStatus.NAV_OFFBOARD
    assert normalized[-1].arming_state == AirVehicleStatus.ARM_ARMED
    # Drain in-flight samples, then verify fresh failsafe traffic itself cuts output.
    settled = time.monotonic() + 0.15
    wait(lambda: time.monotonic() >= settled, drive=lambda: drive(True, True, True, True))
    count = len(setpoints)
    settled = time.monotonic() + 0.45
    wait(lambda: time.monotonic() >= settled, drive=lambda: drive(True, True, True, True))
    assert len(setpoints) == count
    wait(lambda: len(setpoints) > count, drive=lambda: drive(True, True, True))
    # A formerly healthy status must expire even though odometry keeps arriving.
    settled = time.monotonic() + 0.55
    wait(lambda: time.monotonic() >= settled, drive=lambda: drive(status=False))
    count = len(setpoints)
    settled = time.monotonic() + 0.20
    wait(lambda: time.monotonic() >= settled, drive=lambda: drive(status=False))
    assert len(setpoints) == count


@pytest.mark.parametrize('tracking_z', [3.0, 1.4])
def test_kinematic_reset_reclaims_hover_and_invalidates_permit(ros, tracking_z):
    node, wait, launch = ros
    now = lambda: node.get_clock().now().to_msg()
    odom, permits, active, hover_epochs = [], [], [], []
    node.create_subscription(Int32, '/agc/air/hover_ready_epoch', hover_epochs.append,
                             state_latched_qos())
    node.create_subscription(Odometry, '/agc/air/odom', odom.append, sensor_stream_qos())
    node.create_subscription(AirControlPermit, '/agc/air/control_permit', permits.append,
                             state_latched_qos())
    node.create_subscription(String, '/agc/air/active_controller', active.append, state_latched_qos())
    epoch = node.create_publisher(Int32, '/agc/scenario/reset_epoch', state_latched_qos())
    command = node.create_publisher(AirTrajectoryCommand, '/agc/air/tracking_command', control_cmd_qos())
    release = node.create_client(Trigger, '/agc/air/release_control')
    epoch.publish(Int32(data=7))
    launch('takeoff_controller', '-p', 'air_backend:=kinematic_uav', '-p', 'arm_after_setpoints:=2',
           '-p', 'offboard_after_setpoints:=3')
    wait(lambda: odom and odom[-1].pose.pose.position.z > 1.0)
    assert not hover_epochs or hover_epochs[-1].data == -1
    wait(lambda: hover_epochs and hover_epochs[-1].data == 7)
    future = release.call_async(Trigger.Request())
    wait(future.done)
    assert future.result().success
    wait(lambda: permits and permits[-1].allowed)
    tracking_epoch = permits[-1].epoch_id
    msg = AirTrajectoryCommand(schema_version=AirTrajectoryCommand.VERSION, epoch_id=tracking_epoch,
                               instance_id='test_runner')
    msg.header.frame_id = 'agc_world'
    msg.position.x = 3.0
    msg.position.z = tracking_z

    def send_command():
        msg.header.stamp = now()
        command.publish(msg)

    wait(lambda: odom[-1].pose.pose.position.x > 1.0
         and abs(odom[-1].pose.pose.position.z - tracking_z) < 0.05, drive=send_command)
    epoch.publish(Int32(data=8))
    wait(lambda: permits[-1].epoch_id > tracking_epoch and not permits[-1].allowed,
         drive=send_command)
    assert permits[-1].mode == AirControlPermit.HOLD
    wait(lambda: hover_epochs[-1].data == 8)
    wait(lambda: active and active[-1].data == 'takeoff_controller')
    wait(lambda: abs(odom[-1].twist.twist.linear.x) < 0.02
         and abs(odom[-1].twist.twist.linear.z) < 0.02)
    held = odom[-1].pose.pose.position
    assert held.x > 1.0
    assert 2.3 < held.z < 3.01
    hold_epoch = permits[-1].epoch_id
    epoch.publish(Int32(data=7))
    settled = time.monotonic() + 0.4
    wait(lambda: time.monotonic() >= settled, drive=send_command)
    assert permits[-1].epoch_id == hold_epoch
    assert odom[-1].pose.pose.position.x == pytest.approx(held.x, abs=0.02)
    assert odom[-1].pose.pose.position.z == pytest.approx(held.z, abs=0.02)
    assert node.count_publishers('/fmu/in/trajectory_setpoint') == 0
    future = release.call_async(Trigger.Request())
    wait(future.done)
    assert future.result().success
    wait(lambda: permits[-1].allowed and permits[-1].epoch_id > hold_epoch)


def test_namespaced_observer_only_publishes_telemetry(ros):
    node, wait, launch = ros
    ns = '/agc/air/uav_probe'
    odom, status = [], []
    node.create_subscription(Odometry, f'{ns}/odom', odom.append, sensor_stream_qos())
    node.create_subscription(AirVehicleStatus, f'{ns}/status', status.append, control_cmd_qos())
    launch('takeoff_controller', '-r', f'__ns:={ns}', '-p', 'air_backend:=kinematic_uav',
           '-p', 'observation_only:=true', '-p', 'base_frame:=uav_probe/base_link',
           '-p', 'origin_xyz_m:=[4.0,-2.0,6.0]', '-p', 'origin_yaw_rad:=1.0', namespace=ns)
    wait(lambda: len(odom) > 5 and status)
    first, last = odom[0], odom[-1]
    assert last.header.frame_id == 'agc_world'
    assert last.child_frame_id == 'uav_probe/base_link'
    assert (last.pose.pose.position.x, last.pose.pose.position.y, last.pose.pose.position.z) == (4., -2., 6.)
    assert last.pose.pose.orientation.z == pytest.approx(0.479425539)
    assert first.pose.pose == last.pose.pose
    assert status[-1].ekf_valid and not status[-1].armed and not status[-1].offboard
    assert status[-1].backend_mode == 'kinematic_uav'
    assert not status[-1].failsafe
    assert status[-1].nav_state == AirVehicleStatus.NAV_OTHER
    assert status[-1].arming_state == AirVehicleStatus.ARM_DISARMED
    assert not node.create_client(Trigger, '/agc/air/release_control').service_is_ready()
    assert node.count_publishers('/agc/air/control_permit') == 0
    assert node.count_subscribers('/agc/scenario/reset_epoch') == 0
    assert node.count_publishers('/agc/air/hover_ready_epoch') == 0


def test_active_bond_shutdown_does_not_create_timer_after_context_invalidation(ros, tmp_path):
    node, wait, launch = ros
    received = []
    peer = node.create_publisher(BondStatus, '/bond', 10)
    node.create_subscription(BondStatus, '/bond', received.append, 10)
    proc = launch('takeoff_controller', '-p', 'air_backend:=kinematic_uav', bond=True)
    status = BondStatus(id='takeoff_controller', instance_id='test_peer', active=True,
                        heartbeat_timeout=4.0, heartbeat_period=0.1)

    def heartbeat():
        status.header.stamp = node.get_clock().now().to_msg()
        peer.publish(status)

    wait(lambda: sum(msg.instance_id != status.instance_id and msg.active for msg in received) >= 3,
         drive=heartbeat)
    log = tmp_path / 'air.log'
    wait(lambda: 'bond formed' in log.read_text(), drive=heartbeat)
    proc.send_signal(signal.SIGINT)
    assert proc.wait(timeout=5) == 0, log.read_text()
