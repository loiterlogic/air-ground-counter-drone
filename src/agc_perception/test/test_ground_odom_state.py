"""Check that the odometry adapter uses the source time at the reset boundary."""

import os
from pathlib import Path
import subprocess
import time

from agc_control.qos_profiles import control_cmd_qos, state_latched_qos
from agc_msgs.msg import GroundOdomState, SceneResetCommit
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rosgraph_msgs.msg import Clock


def test_ground_odom_state_rejects_source_samples_from_before_commit(tmp_path):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('ground_odom_commit_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_ground_odom_commit_{os.getpid()}'
    remaps = {
        '/clock': f'{prefix}/clock',
        '/agc/scenario/reset_commit': f'{prefix}/commit',
        '/agc/gt/agc_car': f'{prefix}/pose',
        '/agc/ground/odom_state': f'{prefix}/state',
        '/agc/ground/odom': f'{prefix}/odom',
        '/agc/ground/odom_valid': f'{prefix}/valid',
        '/agc/ground/odom_diag': f'{prefix}/diag',
        '/tf': f'{prefix}/tf',
    }
    clock_pub = node.create_publisher(Clock, remaps['/clock'], 10)
    commit_pub = node.create_publisher(
        SceneResetCommit, remaps['/agc/scenario/reset_commit'], state_latched_qos())
    pose_pub = node.create_publisher(PoseStamped, remaps['/agc/gt/agc_car'], control_cmd_qos())
    states = []
    node.create_subscription(
        GroundOdomState, remaps['/agc/ground/odom_state'], states.append, control_cmd_qos())

    def stamp(ms):
        return Time(nanoseconds=ms * 1_000_000).to_msg()

    def commit(epoch, ms):
        commit_pub.publish(SceneResetCommit(schema_version=SceneResetCommit.VERSION,
                                            epoch_id=epoch, committed_at=stamp(ms)))

    def pose(ms, x):
        msg = PoseStamped()
        msg.header.frame_id = 'agc_world'
        msg.header.stamp = stamp(ms)
        msg.pose.position.x = x
        msg.pose.orientation.w = 1.0
        pose_pub.publish(msg)

    clock_ms = 19_950

    def spin():
        clock_pub.publish(Clock(clock=stamp(clock_ms)))
        executor.spin_once(timeout_sec=0.02)

    def wait_until(predicate):
        deadline = time.monotonic() + 4.0
        while not predicate() and time.monotonic() < deadline:
            spin()
        assert predicate(), log.read_text()

    def wait_for_valid(epoch, ms):
        wait_until(lambda: states and states[-1].epoch_id == epoch and states[-1].valid
                   and states[-1].odom.header.stamp == stamp(ms))
        return states[-1]

    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/ground_odom_adapter'
    log = tmp_path / 'ground_odom_adapter.log'
    cmd = [str(binary), '--ros-args', '-p', 'use_sim_time:=true']
    for source, target in remaps.items():
        cmd.extend(['-r', f'{source}:={target}'])
    with log.open('w') as output:
        proc = subprocess.Popen(cmd, stdout=output, stderr=subprocess.STDOUT)
        try:
            wait_until(lambda: all(p.get_subscription_count() for p in
                                   (clock_pub, commit_pub, pose_pub)))
            commit(1, 19_800)
            wait_until(lambda: states and states[-1].epoch_id == 1)
            pose(19_900, -4.0)
            assert wait_for_valid(1, 19_900).odom.pose.pose.position.x == -4.0

            clock_ms = 20_100
            commit(2, 20_000)
            wait_until(lambda: states and states[-1].epoch_id == 2 and not states[-1].valid)

            # Both frames are fresh by the age limit and newer than the previous accepted
            # source stamp. They reach the adapter only after it handles the second commit.
            for rejected_stamp in (19_980, 20_000):
                start = len(states)
                deadline = time.monotonic() + 0.2
                while time.monotonic() < deadline:
                    pose(rejected_stamp, 99.0)
                    spin()
                assert not any(state.valid for state in states[start:]), log.read_text()

            pose(20_050, 2.0)
            accepted = wait_for_valid(2, 20_050)
            assert accepted.schema_version == GroundOdomState.VERSION
            assert accepted.odom.header.frame_id == 'agc_world'
            assert accepted.odom.child_frame_id == 'car/base_link'
            assert accepted.odom.pose.pose.position.x == 2.0
            assert accepted.odom.twist.twist.linear.x == 0.0

            start = len(states)
            commit(1, 19_800)
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline:
                spin()
            pose(20_075, 2.1)
            assert wait_for_valid(2, 20_075).odom.pose.pose.position.x == 2.1
            assert all(state.epoch_id == 2 for state in states[start:]), log.read_text()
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
