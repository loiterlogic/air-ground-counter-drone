# Exercise the production tracker's early target-expiration transition.

import json
import os
from contextlib import ExitStack
from pathlib import Path
import subprocess
import time

import pytest
import rclpy
from agc_control.qos_profiles import (
    control_cmd_qos,
    event_reliable_qos,
    px4_in_qos,
    sensor_stream_qos,
)
from agc_msgs.msg import AirVehicleStatus, TargetTrack, TargetTrackArray
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Transform, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
from px4_msgs.msg import TrajectorySetpoint
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint


@pytest.mark.parametrize('hold_before_tracking', [False, True])
def test_first_tracking_reference_freezes_when_target_expires(tmp_path, hold_before_tracking):
    binary = Path(get_package_prefix('agc_air')) / 'lib/agc_air/trajectory_tracker'
    takeoff_binary = binary.with_name('takeoff_controller')
    domain = 110 + os.getpid() % 80
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('tracker_reference_expiration_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    statuses, setpoints = [], []
    odom_pub = node.create_publisher(Odometry, '/agc/air/odom', sensor_stream_qos())
    ref_pub = node.create_publisher(MultiDOFJointTrajectory, '/agc/air/tracking_ref', control_cmd_qos())
    target_pub = node.create_publisher(TargetTrackArray, '/agc_test/targets', control_cmd_qos())
    status_pub = node.create_publisher(AirVehicleStatus, '/agc/air/status', control_cmd_qos())
    node.create_subscription(String, '/agc/air/tracking_status',
                             lambda msg: statuses.append(json.loads(msg.data)), event_reliable_qos())
    node.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint',
                             setpoints.append, px4_in_qos())
    change_state = node.create_client(ChangeState, '/trajectory_tracker/change_state')
    takeoff_state = node.create_client(ChangeState, '/takeoff_controller/change_state')
    release = node.create_client(Trigger, '/agc/air/release_control')
    reset = node.create_client(Trigger, '/agc/air/reset_phase')

    def wait_for(predicate, timeout=5.0, drive=lambda: None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            drive()
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        pytest.fail(f'Predicate timed out. Last tracker state: {statuses[-1:]}')

    def drive(reference_x=4.0):
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.0
        odom.pose.pose.position.z = 2.0
        odom_pub.publish(odom)
        status = AirVehicleStatus(schema_version=AirVehicleStatus.VERSION, armed=True,
                                  offboard=True, preflight_pass=True, ekf_valid=True,
                                  backend_mode='px4_uxrce',
                                  nav_state=AirVehicleStatus.NAV_OFFBOARD,
                                  arming_state=AirVehicleStatus.ARM_ARMED)
        status.header.frame_id = 'agc_world'
        status.header.stamp = node.get_clock().now().to_msg()
        status_pub.publish(status)
        transform = Transform()
        transform.rotation.w = 1.0
        transform.translation.x = reference_x
        transform.translation.z = 2.0
        velocity = Twist()
        velocity.linear.x = 0.5
        point = MultiDOFJointTrajectoryPoint(transforms=[transform], velocities=[velocity])
        msg = MultiDOFJointTrajectory(points=[point])
        msg.header.stamp = node.get_clock().now().to_msg()
        ref_pub.publish(msg)

    log = tmp_path / 'tracker.log'
    preacquisition_source = 'hold' if hold_before_tracking else 'base'
    with ExitStack() as stack:
        output = stack.enter_context(log.open('w'))
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
        takeoff = subprocess.Popen(
            [str(takeoff_binary), '--ros-args', '-p', 'takeoff_altitude_m:=0.0'],
            env=env, stdout=output, stderr=subprocess.STDOUT)
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-p', 'origin_xyz_m:=[0.0,0.0,0.0]',
             '-p', 'safety.enabled:=false', '-p', 'target_topic:=/agc_test/targets',
             '-p', f'hold_before_tracking:={str(hold_before_tracking).lower()}'],
            env=env, stdout=output,
            stderr=subprocess.STDOUT,
        )
        try:
            for service in (change_state, takeoff_state):
                assert service.wait_for_service(timeout_sec=10), log.read_text()
                for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                    future = service.call_async(
                        ChangeState.Request(transition=Transition(id=transition)))
                    wait_for(future.done, drive=drive)
                    assert future.result().success, log.read_text()
            wait_for(lambda: len(setpoints) >= 6, drive=drive)
            px4_topics = ('trajectory_setpoint', 'offboard_control_mode', 'vehicle_command')
            for topic in px4_topics:
                writers = node.get_publishers_info_by_topic(f'/fmu/in/{topic}')
                assert [writer.node_name for writer in writers] == ['takeoff_controller']
            assert release.wait_for_service(timeout_sec=5)
            future = release.call_async(Trigger.Request())
            wait_for(future.done, drive=drive)
            assert future.result().success, log.read_text()
            wait_for(lambda: statuses and statuses[-1]['source'] == preacquisition_source,
                     drive=drive)
            assert not statuses[-1]['acquired']

            target = TargetTrack(confidence=0.9)
            target.header.stamp = node.get_clock().now().to_msg()
            target_pub.publish(TargetTrackArray(tracks=[target]))
            wait_for(lambda: statuses[-1]['source'] == 'tracking', drive=drive)
            # Refresh the input reference, but age out the target. The hold must use x=4.
            wait_for(lambda: statuses[-1]['ref_fresh'] and not statuses[-1]['target_fresh'],
                     drive=drive, timeout=2.0)
            hold = statuses[-1]
            assert hold['source'] == 'hold'
            assert hold['frozen'] and hold['acquired']
            assert 0 <= hold['freshness_time_ns'] - hold['ref_stamp_ns'] < 500_000_000
            assert hold['freshness_time_ns'] - hold['target_stamp_ns'] >= 500_000_000
            wait_for(lambda: setpoints and setpoints[-1].velocity[1] == 0.0,
                     drive=lambda: drive(9.0))
            assert setpoints[-1].position[1] == pytest.approx(4.0, abs=0.02)
            for topic in px4_topics:
                assert node.count_publishers(f'/fmu/in/{topic}') == 1

            future = reset.call_async(Trigger.Request())
            wait_for(future.done, drive=drive)
            assert future.result().success
            wait_for(lambda: statuses[-1]['source'] == preacquisition_source
                     and not statuses[-1]['acquired'], drive=drive)
            assert statuses[-1]['frozen'] == hold_before_tracking
        finally:
            for child in (proc, takeoff):
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
