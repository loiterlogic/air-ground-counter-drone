# Exercise projection stage reporting with synthetic images.

import json
import os
from pathlib import Path
import struct
import subprocess
import time

import rclpy
from agc_msgs.msg import ObstacleFootprintArray
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


def test_diagnostics_preserve_production_points(tmp_path):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('self_projection_diagnostics_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_self_projection_{os.getpid()}'
    topics = {
        '/agc/air/nadir/seg/labels_map': ('labels', Image),
        '/agc/air/nadir/depth': ('depth', Image),
        '/agc/air/nadir/seg/camera_info': ('info', CameraInfo),
        '/agc/air/odom': ('odom', Odometry),
    }
    publishers = {
        name: node.create_publisher(msg_type, f'{prefix}/{name}', 20)
        for name, msg_type in topics.values()
    }
    footprints, diagnostics = [], []
    node.create_subscription(
        ObstacleFootprintArray, f'{prefix}/footprints', footprints.append, qos_profile_sensor_data)

    def spin_for(seconds, done=lambda: False):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not done():
            executor.spin_once(timeout_sec=0.02)

    width = height = 6
    labels = [0] * (width * height * 3)
    depths = [7.0] * (width * height)
    for u, v in [(1, 1), (2, 1), (2, 3), (4, 4)]:
        labels[3 * (v * width + u)] = 11
    depths[7], depths[8] = 0.0, 4.0
    for index in (28, 29, 34):
        depths[index] = 17.0
    info = CameraInfo(width=width, height=height)
    info.k = [100.0, 0.0, 2.5, 0.0, 100.0, 2.5, 0.0, 0.0, 1.0]

    def publish_frame(depth_offset_s=0.0):
        stamp = node.get_clock().now()
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = 'world'
        odom.pose.pose.position.z = 10.0
        odom.pose.pose.orientation.w = 1.0
        publishers['odom'].publish(odom)
        depth = Image(
            width=width, height=height, step=4 * width, encoding='32FC1',
            data=struct.pack('<36f', *depths))
        depth.header.stamp = (stamp + Duration(seconds=depth_offset_s)).to_msg()
        publishers['depth'].publish(depth)
        spin_for(0.09)
        image = Image(width=width, height=height, step=3 * width, encoding='bgr8', data=labels)
        image.header.stamp = stamp.to_msg()
        publishers['labels'].publish(image)
        return stamp.nanoseconds

    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/nadir_projection'
    remaps = [arg for topic, (name, _) in topics.items() for arg in ('-r', f'{topic}:={prefix}/{name}')]
    log = tmp_path / 'projection.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', *remaps,
             '-r', f'/agc/obstacle_footprints:={prefix}/footprints',
             '-r', f'/agc/obstacles:={prefix}/obstacles',
             '-r', f'/agc/air/nadir/self_projection_diagnostics:={prefix}/diagnostics'],
            stdout=output, stderr=subprocess.STDOUT)
        try:
            spin_for(6.0, done=lambda: all(p.get_subscription_count() for p in publishers.values()))
            assert all(p.get_subscription_count() for p in publishers.values()), log.read_text()
            for _ in range(5):
                info.header.stamp = node.get_clock().now().to_msg()
                publishers['info'].publish(info)
                spin_for(0.05)
            publish_frame()
            spin_for(2.0, done=lambda: bool(footprints))
            assert footprints, log.read_text()
            original = footprints[-1].self_occlusion_points
            assert len(original) == 1

            subscription = node.create_subscription(
                String, f'{prefix}/diagnostics',
                lambda msg: diagnostics.append(json.loads(msg.data)), qos_profile_sensor_data)
            spin_for(2.0, done=lambda: subscription.get_publisher_count() > 0)
            assert subscription.get_publisher_count() > 0
            spin_for(0.15)
            stamp = publish_frame()
            spin_for(2.0, done=lambda: len(footprints) >= 2 and bool(diagnostics))
            assert diagnostics, log.read_text()
            frame = diagnostics[-1]
            assert frame['label_stamp_ns'] == frame['depth_stamp_ns'] == stamp
            assert frame['label_pixels'] == 4
            assert frame['stages']['invalid_depth'] == 1
            assert frame['stages']['depth_edge'] == 1
            assert frame['stages']['below_height'] == 1
            assert frame['stages']['published'] == 1
            assert footprints[-1].self_occlusion_points == original
            assert next(row for row in frame['pixels'] if row[2] == 'depth_edge')[3] is not None

            publish_frame(depth_offset_s=0.02)
            spin_for(2.0, done=lambda: len(footprints) >= 3 and len(diagnostics) >= 2)
            assert diagnostics[-1]['stages']['depth_stamp_mismatch'] == 4
            assert not footprints[-1].self_occlusion_points
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
