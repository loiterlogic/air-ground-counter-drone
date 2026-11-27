# Exercise the production tracker's early target-expiration transition.

import json
import os
from pathlib import Path
import subprocess
import time

import pytest
import rclpy
from agc_msgs.msg import TargetTrack, TargetTrackArray
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Transform, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
from px4_msgs.msg import TrajectorySetpoint
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint


@pytest.mark.parametrize('hold_before_tracking', [False, True])
def test_first_tracking_reference_freezes_when_target_expires(tmp_path, hold_before_tracking):
    binary = Path(get_package_prefix('agc_air')) / 'lib/agc_air/trajectory_tracker'
    domain = 110 + os.getpid() % 80
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('tracker_reference_expiration_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    statuses, setpoints = [], []
    odom_pub = node.create_publisher(Odometry, '/agc/air/odom', 1)
    ref_pub = node.create_publisher(MultiDOFJointTrajectory, '/agc/air/tracking_ref', 1)
    target_pub = node.create_publisher(TargetTrackArray, '/agc_test/targets', 1)
    authority_pub = node.create_publisher(
        String, '/agc/air/active_controller',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, '/agc/air/tracking_status',
                             lambda msg: statuses.append(json.loads(msg.data)), 10)
    node.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint',
                             setpoints.append, 10)
    change_state = node.create_client(ChangeState, '/trajectory_tracker/change_state')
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
    with log.open('w') as output:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-p', 'origin_pose:=0,0,0,0,0,0',
             '-p', 'safety.enabled:=false', '-p', 'target_topic:=/agc_test/targets',
             '-p', f'hold_before_tracking:={str(hold_before_tracking).lower()}'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), stdout=output,
            stderr=subprocess.STDOUT,
        )
        try:
            assert change_state.wait_for_service(timeout_sec=10), log.read_text()
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                future = change_state.call_async(
                    ChangeState.Request(transition=Transition(id=transition)))
                wait_for(future.done)
                assert future.result().success, log.read_text()
            authority_pub.publish(String(data='trajectory_tracker'))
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

            future = reset.call_async(Trigger.Request())
            wait_for(future.done, drive=drive)
            assert future.result().success
            wait_for(lambda: statuses[-1]['source'] == preacquisition_source
                     and not statuses[-1]['acquired'], drive=drive)
            assert statuses[-1]['frozen'] == hold_before_tracking
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
