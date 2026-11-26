# Exercise the production planner with synthetic ROS messages.

import json
import os
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace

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


@pytest.fixture
def planner_node(tmp_path, request, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('start_snapshot_wait_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_ground_planner_{os.getpid()}'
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

    def publish_input(x=0.25, goal_x=4.25):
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
        goal.pose.position.x = goal_x
        goal.pose.position.y = 0.25
        goal.pose.orientation.w = 1.0
        publishers['goal_topic'].publish(goal)
        publishers['state_topic'].publish(AgcTaskState(state=AgcTaskState.GROUND_APPROACH))

    def publish_map(age, obstacle=False, pair=True, clear=False, width=40, blocked_cell=None):
        now = node.get_clock().now()
        grid = OccupancyGrid()
        grid.header.frame_id = 'world'
        grid.header.stamp = now.to_msg()
        grid.info.width = width
        grid.info.height = 40
        grid.info.resolution = 0.5
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (grid.info.width * grid.info.height)
        index = 20 * grid.info.width + 20
        grid.data[index] = 0 if clear else 100 if obstacle else -1
        if blocked_cell is not None:
            col, row = blocked_cell
            grid.data[row * width + col] = 100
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
    extra = [arg for key, value in getattr(request, 'param', {}).items()
             for arg in ('-p', f'{key}:={value}')]
    log = tmp_path / 'planner.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', *params, '-p', f'path_topic:={prefix}/path',
             '-p', f'status_topic:={prefix}/status', '-p', f'goal_info_topic:={prefix}/goal_info',
             '-p', 'rate_hz:=20.0', '-p', 'map_timeout_s:=6.0', *extra],
            stdout=output, stderr=subprocess.STDOUT)
        try:
            connected = list(publishers.values()) + [snapshot_pub]
            spin_for(6.0, done=lambda: all(p.get_subscription_count() for p in connected))
            assert all(p.get_subscription_count() for p in connected), log.read_text()
            yield SimpleNamespace(
                log=log, paths=paths, statuses=statuses, spin_for=spin_for,
                publish_input=publish_input, publish_map=publish_map,
                snapshot_pub=snapshot_pub, clock=node.get_clock(),
                replan_pub=publishers['replan_request_topic'])
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()

@pytest.mark.parametrize('case', ['refresh', 'replan', 'timeout', 'obstacle'])
def test_start_waits_for_usable_paired_evidence(planner_node, case):
    planner = planner_node
    if case == 'replan':
        planner.publish_map(0.01, clear=True)
        planner.spin_for(2.0, drive=planner.publish_input,
                         done=lambda: bool(planner.statuses and planner.paths))
        assert planner.statuses[-1]['success'] and planner.paths, planner.log.read_text()
        planner.statuses.clear()
        planner.paths.clear()
    snapshot = planner.publish_map(0.7, obstacle=case == 'obstacle', pair=case != 'refresh')
    planner.spin_for(0.15)
    if case == 'replan':
        planner.replan_pub.publish(String(data='test evidence during replan'))
    if case == 'obstacle':
        planner.spin_for(1.0, drive=planner.publish_input, done=lambda: bool(planner.statuses))
        assert planner.statuses[-1]['failure'] == 'start_not_free', planner.log.read_text()
        assert planner.statuses[-1]['start_snapshot_wait_ms'] == 0.0
        assert not planner.paths
        return

    planner.spin_for(0.5, drive=planner.publish_input)
    assert '起步等待有效的自车遮挡快照' in planner.log.read_text()
    assert not planner.statuses and not planner.paths
    if case in ('refresh', 'replan'):
        snapshot.odom_stamp = snapshot.observation_stamp = planner.clock.now().to_msg()
        planner.snapshot_pub.publish(snapshot)
        planner.spin_for(2.0, drive=lambda: planner.publish_input(0.27),
                         done=lambda: bool(planner.paths))
        assert planner.paths, planner.log.read_text()
        assert planner.paths[0].poses[0].pose.position.x == pytest.approx(0.27)
        planner.spin_for(0.5, done=lambda: bool(planner.statuses))
        status = planner.statuses[-1]
        assert status['success']
        raw_stamp = snapshot.map.header.stamp
        assert status['planning_map_stamp_ns'] == raw_stamp.sec * 10**9 + raw_stamp.nanosec
        assert status['planning_self_used']
        assert 100.0 < status['start_snapshot_wait_ms'] < 3500.0
    else:
        planner.publish_map(0.01, pair=False)
        planner.spin_for(2.0, drive=planner.publish_input, done=lambda: bool(planner.statuses))
        assert not planner.paths
        status = planner.statuses[-1]
        assert status['failure'] == 'start_evidence_missing', planner.log.read_text()
        assert 400.0 < status['plan_wall_ms'] <= 1500.0
        assert status['retryable_failure']


@pytest.mark.parametrize(
    ('case', 'planner_node'),
    [
        (case, {
            'search_time_budget_s': 0.12,
            'frontier_min_expansions': 2,
            'replan_period_s': 20.0,
            'replan_anchor_enabled': 'true' if case == 'anchor' else 'false',
            'replan_anchor_min_remaining_m': 2.0,
        })
        for case in ('first', 'replan', 'anchor')
    ],
    indirect=['planner_node'],
    ids=['first', 'replan', 'anchor'],
)
def test_search_timeout_keeps_publication_and_revision(planner_node, case):
    planner = planner_node
    planner.publish_map(0.0, pair=False, clear=True, width=120)
    original_stamps = []
    revision = 0
    if case != 'first':
        planner.spin_for(2.0, drive=lambda: planner.publish_input(goal_x=3.75),
                         done=lambda: bool(planner.statuses and planner.paths))
        assert planner.paths and planner.statuses[-1]['success'], planner.log.read_text()
        assert len(planner.paths) == 1
        original_stamps.append(planner.paths[0].header.stamp)
        revision = planner.statuses[-1]['path_revision']
        planner.statuses.clear()

    def publish_far_goal():
        planner.publish_input(goal_x=40.25)

    planner.spin_for(5.0, drive=publish_far_goal, done=lambda: bool(planner.statuses))
    assert planner.statuses, planner.log.read_text()
    status = planner.statuses[-1]
    assert not status['success'], status
    assert status['failure'] == 'search_timeout', status
    assert status['detail'] == 'search wall-clock budget exhausted', status
    assert status['expanded_nodes'] > 2, status
    assert status['path_revision'] == revision, status
    if case == 'anchor':
        assert status['anchor_reject'] == 'suffix_search_timeout', status
    planner.spin_for(0.25, drive=publish_far_goal)
    assert [path.header.stamp for path in planner.paths] == original_stamps


@pytest.mark.parametrize('planner_node', [{'replan_period_s': 20.0}], indirect=True)
def test_new_blocked_cell_independently_triggers_commit(planner_node):
    planner = planner_node
    planner.publish_map(0.0, pair=False, clear=True)
    planner.spin_for(2.0, drive=planner.publish_input,
                     done=lambda: bool(planner.statuses and planner.paths))
    assert planner.statuses and planner.paths, planner.log.read_text()
    first_status, first_path = planner.statuses[-1], planner.paths[-1]
    assert first_status['success'] and first_status['replan_reason'] == 'first_goal'
    planner.spin_for(0.3, drive=planner.publish_input)
    assert len(planner.statuses) == len(planner.paths) == 1

    new_map = planner.publish_map(0.0, pair=False, clear=True, blocked_cell=(30, 34)).map
    planner.spin_for(2.0, drive=planner.publish_input,
                     done=lambda: len(planner.statuses) > 1 and len(planner.paths) > 1)
    assert len(planner.statuses) == len(planner.paths) == 2, planner.log.read_text()
    status, path = planner.statuses[-1], planner.paths[-1]
    assert status['success'], status
    assert status['replan_reason'] == 'map_blocked_changed', status
    assert status['path_revision'] == first_status['path_revision'] + 1, status
    assert status['map_signature'] != first_status['map_signature'], status
    stamp = new_map.header.stamp
    assert status['planning_map_stamp_ns'] == stamp.sec * 10**9 + stamp.nanosec
    assert (path.header.stamp.sec, path.header.stamp.nanosec) > (
        first_path.header.stamp.sec, first_path.header.stamp.nanosec)

    planner.publish_map(0.0, pair=False, clear=True)
    planner.spin_for(0.4, drive=planner.publish_input)
    assert len(planner.statuses) == len(planner.paths) == 2, planner.log.read_text()
