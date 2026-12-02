"""Drive the production adapter with ROS messages and a controlled simulation clock."""

import json
import math
import os
from pathlib import Path
import subprocess
import time

from agc_control.qos_profiles import control_cmd_qos, sensor_stream_qos, state_latched_qos
from agc_msgs.msg import TargetTrackArray
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Int32, String


def stamp(ms):
    return Time(nanoseconds=ms * 1_000_000).to_msg()


class AdapterTest:
    def __init__(self, tmp_path):
        self.tmp_path = tmp_path
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node('target_observation_test', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.prefix = f'/test_target_observation_{os.getpid()}'
        self.clock = self.node.create_publisher(Clock, self.prefix + '/clock', 10)
        self.gt = self.node.create_publisher(
            PoseStamped, self.prefix + '/pose', control_cmd_qos())
        self.odom = self.node.create_publisher(
            Odometry, self.prefix + '/odom', sensor_stream_qos())
        self.epoch = self.node.create_publisher(
            Int32, self.prefix + '/epoch', state_latched_qos())
        self.sim_ms = 10_000
        self.procs = []

    def spin(self, seconds=0.08):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.clock.publish(Clock(clock=stamp(self.sim_ms)))
            self.executor.spin_once(timeout_sec=0.01)

    def wait(self, predicate):
        deadline = time.monotonic() + 4
        while not predicate() and time.monotonic() < deadline:
            self.spin(0.02)
        assert predicate(), '\n'.join(log.read_text() for _, log in self.procs)

    def advance(self, ms):
        self.sim_ms = ms
        self.spin()

    def spawn(self, name, **parameters):
        tracks, diagnostics = [], []
        remaps = {
            '/clock': '/clock', '/agc/gt/target_uav': '/pose', '/agc/air/odom': '/odom',
            '/agc/scenario/reset_epoch': '/epoch', '/agc/targets': f'/{name}/tracks',
            '/agc/perception/target_gate_diag': f'/{name}/diag',
        }
        self.node.create_subscription(
            TargetTrackArray, self.prefix + remaps['/agc/targets'], tracks.append, control_cmd_qos())
        self.node.create_subscription(
            String, self.prefix + remaps['/agc/perception/target_gate_diag'],
            lambda msg: diagnostics.append(json.loads(msg.data)), state_latched_qos())
        binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/gt_adapter'
        cmd = [str(binary), '--ros-args', '-r', f'__node:={name}', '-p', 'use_sim_time:=true']
        for original, mapped in remaps.items():
            cmd.extend(['-r', f'{original}:={self.prefix}{mapped}'])
        for key, value in parameters.items():
            cmd.extend(['-p', f'{key}:={value}'])
        log = self.tmp_path / f'{name}.log'
        with log.open('w') as output:
            self.procs.append((subprocess.Popen(cmd, stdout=output, stderr=subprocess.STDOUT), log))
        self.wait(lambda: diagnostics and self.gt.get_subscription_count() >= len(self.procs)
                  and self.epoch.get_subscription_count() >= len(self.procs))
        return tracks, diagnostics

    def target(self, ms, x, y=0.0):
        msg = PoseStamped()
        msg.header.stamp = stamp(ms)
        msg.header.frame_id = 'agc_world'
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.w = 1.0
        self.gt.publish(msg)
        self.spin()

    def own_pose(self, ms, yaw=0.0):
        msg = Odometry()
        msg.header.stamp = stamp(ms)
        msg.header.frame_id = 'agc_world'
        msg.child_frame_id = 'drone/base_link'
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        self.odom.publish(msg)
        self.spin()

    def close(self):
        for process, _ in self.procs:
            process.terminate()
        for process, _ in self.procs:
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


@pytest.fixture
def adapter(tmp_path):
    test = AdapterTest(tmp_path)
    try:
        yield test
    finally:
        test.close()


def test_truth_default_equals_explicit_off_with_seeded_noise(adapter):
    noise = dict(seed="'253'", sigma_xy_m=0.3, sigma_z_m=0.3, drop_prob=0.2, latency_s=0.2)
    default, default_diag = adapter.spawn('gt_default', **noise)
    explicit, explicit_diag = adapter.spawn('gt_explicit', gate_enabled='false', **noise)
    adapter.advance(10_000)
    adapter.epoch.publish(Int32(data=1))
    adapter.wait(lambda: default_diag[-1]['epoch_id'] == explicit_diag[-1]['epoch_id'] == 1)
    for t in range(10_200, 12_400, 200):
        adapter.advance(t)
        adapter.target(t - 10, -10.0 + (t - 10_000) * 0.001)
    adapter.advance(12_450)
    adapter.wait(lambda: default_diag[-1]['n_src'] == explicit_diag[-1]['n_src'] == 11
                 and default[-1].header.stamp == explicit[-1].header.stamp == stamp(12_450))

    first = [serialize_message(msg.tracks[0]) for msg in default if msg.tracks]
    second = [serialize_message(msg.tracks[0]) for msg in explicit if msg.tracks]
    assert first and first == second
    assert default_diag[-1] == explicit_diag[-1]
    assert default_diag[-1]['n_channel_drop'] > 0
    assert default_diag[-1]['noise_seed'] == '253'


def test_geometry_hands_off_only_on_publication_then_gates_without_recue(adapter):
    boxes = adapter.tmp_path / 'obstacles.yaml'
    boxes.write_text('visibility_boxes: [{center: [2.5, 0, 0], half_size: [0.1, 0.5, 1], yaw: 0}]')
    tracks, diag = adapter.spawn(
        'gt_geometry', gate_enabled='true', cam_offset_m='[0.0, 0.0, 0.0]',
        obstacles_file=boxes, latency_s=0.2)
    adapter.wait(lambda: adapter.odom.get_subscription_count() == 1)
    adapter.advance(10_000)
    adapter.epoch.publish(Int32(data=1))
    adapter.wait(lambda: diag[-1]['epoch_id'] == 1 and diag[-1]['cue_active'])

    adapter.advance(10_120)
    adapter.target(10_110, -5)
    adapter.advance(10_320)
    adapter.wait(lambda: diag[-1]['n_cue_published'] == 1)
    assert diag[-1]['first_acquire_sim_t'] is None

    adapter.advance(10_440)
    adapter.own_pose(10_420)
    adapter.target(10_430, 5, 3)
    adapter.advance(10_560)
    adapter.wait(lambda: diag[-1]['n_pass'] == 1)
    assert diag[-1]['first_acquire_sim_t'] is None
    adapter.advance(10_680)
    adapter.wait(lambda: diag[-1]['first_acquire_sim_t'] is not None)
    assert not diag[-1]['cue_active']
    assert tracks[-1].tracks[0].header.stamp == stamp(10_430)

    adapter.advance(10_800)
    adapter.own_pose(10_780)
    adapter.target(10_790, 5, 0)  # Occluded by the box.
    adapter.advance(10_920)
    adapter.own_pose(10_900, yaw=math.pi)
    adapter.target(10_910, 5, 3)  # Now behind the camera.
    adapter.advance(11_250)
    adapter.target(11_240, 5, 3)  # Odometry source age exceeds 0.2 s.
    adapter.advance(11_380)
    adapter.wait(lambda: diag[-1]['n_gated_no_own_pose'] == 1)
    assert diag[-1]['n_gated_occlusion'] == diag[-1]['n_gated_fov'] == 1
    assert diag[-1]['n_cue_published'] == 1
    assert not tracks[-1].tracks

    adapter.advance(11_500)
    adapter.own_pose(11_480)
    adapter.target(11_490, 5, 3)
    adapter.advance(11_750)
    adapter.wait(lambda: diag[-1]['n_published_post_acquire'] == 1)
    assert diag[-1]['visible_ratio_post_acquire'] == 0.25

    adapter.epoch.publish(Int32(data=2))
    adapter.wait(lambda: diag[-1]['epoch_id'] == 2)
    assert diag[-1]['cue_active']
    assert diag[-1]['first_acquire_sim_t'] is None
    assert diag[-1]['n_src'] == 0
