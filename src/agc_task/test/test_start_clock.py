# Exercise the start transaction with a controlled ROS clock and reset service.

import os
import signal
import subprocess
import time

import pytest
import rclpy
from agc_msgs.msg import AgcTaskState, GroundOdomState
from agc_msgs.srv import ResetScene
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Int32
from std_srvs.srv import Trigger


@pytest.mark.parametrize(('advance_after_reset', 'lose_receipt', 'late_old_odom'), [
    (True, False, False), (False, False, False), (True, True, False), (True, False, True),
])
def test_start_waits_for_transaction_clock(advance_after_reset, lose_receipt, late_old_odom, tmp_path):
    executable = os.getenv('TASK_MANAGER_EXECUTABLE')
    if not executable:
        pytest.skip('run through the agc_task CMake test target')
    domain = 70 + os.getpid() % 25
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('start_clock_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    from agc_control.qos_profiles import control_cmd_qos, state_latched_qos
    latched = state_latched_qos()
    clock = node.create_publisher(Clock, '/clock', 10)
    odom = node.create_publisher(GroundOdomState, '/agc/ground/odom_state', control_cmd_qos())
    command = node.create_publisher(TwistStamped, '/agc/ground/cmd_vel', control_cmd_qos())
    epoch = node.create_publisher(Int32, '/agc/scenario/reset_epoch', latched)
    epoch.publish(Int32(data=0))
    episode_received = []
    reset_requests = []
    states = []
    node.create_subscription(AgcTaskState, '/agc/task/state', states.append, latched)
    node.create_subscription(
        Int32, '/agc/task/episode', lambda _: episode_received.append(time.monotonic()), latched)

    def reset(request, response):
        reset_requests.append(request.request_id)
        if len(reset_requests) == 1:
            epoch.publish(Int32(data=1))
            if lose_receipt:
                # Return the first receipt after the task manager has abandoned that RPC.
                time.sleep(0.55)
        response.request_id = request.request_id
        response.success = True
        response.committed_epoch = 1
        response.committed_at = reading.clock
        return response

    node.create_service(ResetScene, '/agc/scenario/reset_transaction', reset)
    start = node.create_client(Trigger, '/agc/task/start')
    log = tmp_path / 'task_manager.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [executable, '--ros-args', '-p', 'use_sim_time:=true',
             '-p', 'air_present:=false', '-p', 'scenario_ready_topic:=""',
             '-p', 'reset_call_timeout_s:=0.4'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), stdout=output, stderr=subprocess.STDOUT)
        try:
            reading = Clock()
            reading.clock.sec = 10

            def tick(odom_epoch):
                clock.publish(reading)
                sample = Odometry(child_frame_id='car/base_link')
                sample.header.frame_id = 'agc_world'
                sample.header.stamp = reading.clock
                sample.pose.pose.orientation.w = 1.0
                odom.publish(GroundOdomState(schema_version=GroundOdomState.VERSION,
                                             epoch_id=odom_epoch, valid=True, odom=sample))
                command.publish(TwistStamped())
                executor.spin_once(timeout_sec=0.02)

            deadline = time.monotonic() + 6.0
            while time.monotonic() < deadline and not (
                    start.service_is_ready() and any(s.header.stamp.sec == 10 for s in states)):
                tick(0)
            assert start.service_is_ready() and any(s.header.stamp.sec == 10 for s in states), (
                log.read_text())

            response = start.call_async(Trigger.Request())
            deadline = time.monotonic() + 4.0
            old_samples_rejected = False
            while time.monotonic() < deadline and not response.done():
                odom_epoch = int(bool(reset_requests))
                if (advance_after_reset and episode_received
                        and time.monotonic() - episode_received[0] > 0.2):
                    reading.clock.nanosec = 32000000
                    if late_old_odom:
                        elapsed = time.monotonic() - episode_received[0]
                        if elapsed < 0.48:
                            odom_epoch = 0
                        else:
                            old_samples_rejected = True
                elif late_old_odom:
                    odom_epoch = 0
                tick(odom_epoch)
            assert response.done(), log.read_text()
            result = response.result()
            assert result.success is advance_after_reset, result.message
            if late_old_odom:
                assert old_samples_rejected, 'start succeeded on an old epoch with a fresh stamp'
            if lose_receipt:
                assert len(reset_requests) == 2
                assert reset_requests[0] == reset_requests[1] != ''
                assert len(episode_received) == 1
            if not advance_after_reset:
                assert 'clock_not_progressing' in result.message
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
