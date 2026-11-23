# Exercise the production planner with synthetic ROS messages.

import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from agc_msgs.msg import AgcTaskState, GroundMapSnapshot
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMessage
import pytest
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String


@pytest.mark.parametrize('case', ['refresh', 'replan', 'timeout', 'obstacle'])
def test_start_waits_for_usable_paired_evidence(tmp_path, case):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('start_snapshot_wait_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_start_snapshot_{os.getpid()}'
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = {
        'map_topic': ('map', OccupancyGrid, latched),
        'map_valid_topic': ('map_valid', Bool, latched),
        'odom_topic': ('odom', Odometry, 20),
        'odom_valid_topic': ('odom_valid', Bool, 10),
        'goal_topic': ('goal', PoseStamped, 10),
        'state_topic': ('state', AgcTaskState, 20),
        'replan_request_topic': ('replan', String, 1),
    }
    publishers = {
        parameter: node.create_publisher(message, f'{prefix}/{topic}', qos)
        for parameter, (topic, message, qos) in topics.items()
    }
    snapshot_pub = node.create_publisher(GroundMapSnapshot, f'{prefix}/map/ground_snapshot', latched)
    paths, statuses = [], []
    node.create_subscription(PathMessage, f'{prefix}/path', paths.append, 10)
    node.create_subscription(
        String, f'{prefix}/status', lambda msg: statuses.append(json.loads(msg.data)), latched)

    def publish_input(x=0.25):
        stamp = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'world'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = 0.25
        odom.pose.pose.orientation.w = 1.0
        publishers['odom_topic'].publish(odom)
        publishers['odom_valid_topic'].publish(Bool(data=True))
        publishers['map_valid_topic'].publish(Bool(data=True))
        goal = PoseStamped()
        goal.header = odom.header
        goal.pose.position.x = 4.25
        goal.pose.position.y = 0.25
        goal.pose.orientation.w = 1.0
        publishers['goal_topic'].publish(goal)
        publishers['state_topic'].publish(AgcTaskState(state=AgcTaskState.GROUND_APPROACH))

    def publish_map(age, obstacle=False, pair=True, clear=False):
        now = node.get_clock().now()
        grid = OccupancyGrid()
        grid.header.frame_id = 'world'
        grid.header.stamp = now.to_msg()
        grid.info.width = grid.info.height = 40
        grid.info.resolution = 0.5
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 1600
        index = 20 * 40 + 20
        grid.data[index] = 0 if clear else 100 if obstacle else -1
        snapshot = GroundMapSnapshot(map=grid, fine_factor=2)
        snapshot.odom_stamp = snapshot.observation_stamp = (now - Duration(seconds=age)).to_msg()
        snapshot.half_length_m, snapshot.half_width_m = 0.5037, 0.28545
        snapshot.coarse_indices, snapshot.self_masks = [index], [15]
        publishers['map_topic'].publish(grid)
        if pair:
            snapshot_pub.publish(snapshot)
        return snapshot

    def spin_for(seconds, drive=lambda: None, done=lambda: False):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not done():
            drive()
            executor.spin_once(timeout_sec=0.02)

    binary = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/hybrid_astar_se2_planner'
    params = [arg for key, (topic, _, _) in topics.items()
              for arg in ('-p', f'{key}:={prefix}/{topic}')]
    log = tmp_path / 'planner.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', *params, '-p', f'path_topic:={prefix}/path',
             '-p', f'status_topic:={prefix}/status', '-p', 'rate_hz:=20.0',
             '-p', 'map_timeout_s:=6.0'], stdout=output, stderr=subprocess.STDOUT)
        try:
            connected = list(publishers.values()) + [snapshot_pub]
            spin_for(6.0, done=lambda: all(p.get_subscription_count() for p in connected))
            assert all(p.get_subscription_count() for p in connected), log.read_text()
            if case == 'replan':
                publish_map(0.01, clear=True)
                spin_for(2.0, drive=publish_input, done=lambda: bool(statuses and paths))
                assert statuses[-1]['success'] and paths, log.read_text()
                statuses.clear()
                paths.clear()
            snapshot = publish_map(0.7, obstacle=case == 'obstacle', pair=case != 'refresh')
            spin_for(0.15)
            if case == 'replan':
                publishers['replan_request_topic'].publish(String(data='test evidence during replan'))
            if case == 'obstacle':
                spin_for(1.0, drive=publish_input, done=lambda: bool(statuses))
                assert statuses[-1]['failure'] == 'start_not_free', log.read_text()
                assert statuses[-1]['start_snapshot_wait_ms'] == 0.0
                assert not paths
                return

            spin_for(0.5, drive=publish_input)
            assert '起步等待有效的自车遮挡快照' in log.read_text()
            assert not statuses and not paths
            if case in ('refresh', 'replan'):
                snapshot.odom_stamp = snapshot.observation_stamp = node.get_clock().now().to_msg()
                snapshot_pub.publish(snapshot)
                spin_for(2.0, drive=lambda: publish_input(0.27), done=lambda: bool(paths))
                assert paths, log.read_text()
                assert paths[0].poses[0].pose.position.x == pytest.approx(0.27)
                spin_for(0.5, done=lambda: bool(statuses))
                assert statuses[-1]['success']
                raw_stamp = snapshot.map.header.stamp
                assert statuses[-1]['planning_map_stamp_ns'] == raw_stamp.sec * 10**9 + raw_stamp.nanosec
                assert statuses[-1]['planning_self_used']
                assert 100.0 < statuses[-1]['start_snapshot_wait_ms'] < 3500.0
            else:
                publish_map(0.01, pair=False)
                # 证据缺口有自己的等待窗（`start_evidence_wait_s = 0.6`）与失败码
                # `start_evidence_missing`，不再是吃满整段规划预算的 `search_timeout`。
                spin_for(2.0, drive=publish_input, done=lambda: bool(statuses))
                assert not paths
                assert statuses[-1]['failure'] == 'start_evidence_missing', log.read_text()
                assert 400.0 < statuses[-1]['plan_wall_ms'] <= 1500.0
                assert statuses[-1]['retryable_failure']
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
