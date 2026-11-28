# Exercise the start transaction with a controlled ROS clock and reset service.

import os
import signal
import subprocess
import time

import pytest
import rclpy
from agc_msgs.msg import AgcTaskState
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Int32
from std_srvs.srv import Trigger


@pytest.mark.parametrize('advance_after_reset', [True, False])
def test_start_waits_for_transaction_clock(advance_after_reset, tmp_path):
    executable = os.getenv('TASK_MANAGER_EXECUTABLE')
    if not executable:
        pytest.skip('run through the agc_task CMake test target')
    domain = 70 + os.getpid() % 25
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('start_clock_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    clock = node.create_publisher(Clock, '/clock', 10)
    valid = node.create_publisher(Bool, '/agc/ground/odom_valid', 10)
    odom = node.create_publisher(Odometry, '/agc/ground/odom', 10)
    command = node.create_publisher(TwistStamped, '/agc/ground/cmd_vel', 10)
    epoch = node.create_publisher(Int32, '/agc/scenario/reset_epoch', latched)
    episode_received = []
    states = []
    node.create_subscription(AgcTaskState, '/agc/task/state', states.append, 10)
    node.create_subscription(
        Int32, '/agc/task/episode', lambda _: episode_received.append(time.monotonic()), latched)

    def reset(_, response):
        epoch.publish(Int32(data=1))
        response.success = True
        return response

    node.create_service(Trigger, '/agc/scenario/reset', reset)
    start = node.create_client(Trigger, '/agc/task/start')
    log = tmp_path / 'task_manager.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [executable, '--ros-args', '-p', 'use_sim_time:=true',
             '-p', 'air_present:=false', '-p', 'scenario_ready_topic:=""'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), stdout=output, stderr=subprocess.STDOUT)
        try:
            reading = Clock()
            reading.clock.sec = 10

            def tick():
                clock.publish(reading)
                valid.publish(Bool(data=True))
                odom.publish(Odometry())
                command.publish(TwistStamped())
                executor.spin_once(timeout_sec=0.02)

            deadline = time.monotonic() + 6.0
            while time.monotonic() < deadline and not (
                    start.service_is_ready() and any(s.header.stamp.sec == 10 for s in states)):
                tick()
            assert start.service_is_ready() and any(s.header.stamp.sec == 10 for s in states), (
                log.read_text())

            response = start.call_async(Trigger.Request())
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline and not response.done():
                if (advance_after_reset and episode_received
                        and time.monotonic() - episode_received[0] > 0.2):
                    reading.clock.nanosec = 32000000
                tick()
            assert response.done(), log.read_text()
            result = response.result()
            assert result.success is advance_after_reset, result.message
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
