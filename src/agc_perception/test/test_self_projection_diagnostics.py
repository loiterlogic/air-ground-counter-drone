# Synthetic RGBD frame: floor, a low obstacle, and a target return.
import os
from pathlib import Path
import struct
import subprocess
import time

from agc_msgs.msg import ObstacleFootprintArray, TargetTrack, TargetTrackArray
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


def test_depth_frame_does_not_need_semantics(tmp_path):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('nadir_depth_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_nadir_depth_{os.getpid()}'
    specs = {
        '/agc/air/nadir/depth': ('depth', Image),
        '/agc/air/nadir/camera_info': ('info', CameraInfo),
        '/agc/air/odom': ('odom', Odometry),
        '/agc/ground/odom': ('ground', Odometry),
        '/agc/targets': ('targets', TargetTrackArray),
    }
    publishers = {name: node.create_publisher(kind, f'{prefix}/{name}', 10)
                  for name, kind in specs.values()}
    frames = []
    node.create_subscription(ObstacleFootprintArray, f'{prefix}/footprints', frames.append,
                             qos_profile_sensor_data)
    remaps = [arg for topic, (name, _) in specs.items() for arg in ('-r', f'{topic}:={prefix}/{name}')]
    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/nadir_projection'
    log = tmp_path / 'nadir.log'

    def spin(seconds, done=lambda: False):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not done():
            executor.spin_once(timeout_sec=0.01)

    with log.open('w') as output:
        proc = subprocess.Popen([str(binary), '--ros-args', *remaps,
                                 '-r', f'/agc/obstacle_footprints:={prefix}/footprints',
                                 '-r', f'/agc/obstacles:={prefix}/obstacles',
                                 '-p', 'depth_noise_base_m:=0.0', '-p', 'depth_noise_ratio:=0.0'],
                                stdout=output, stderr=subprocess.STDOUT)
        try:
            ready = lambda: all(p.get_subscription_count() for p in publishers.values())
            spin(6.0, ready)
            assert ready(), log.read_text()
            n = 64
            info = CameraInfo(width=n, height=n)
            info.k = [55., 0., 31.5, 0., 55., 31.5, 0., 0., 1.]
            stamp = node.get_clock().now().to_msg()
            air = Odometry()
            air.header.stamp, air.header.frame_id = stamp, 'world'
            air.pose.pose.orientation.w = 1.0
            air.pose.pose.position.z = 4.0
            car = Odometry(header=air.header)
            car.pose.pose.orientation.w = 1.0
            target = TargetTrack(header=air.header, target_id='target_uav', confidence=1.0)
            target.pose.pose.position.z = 2.0
            publishers['info'].publish(info)
            publishers['odom'].publish(air)
            publishers['ground'].publish(car)
            publishers['targets'].publish(TargetTrackArray(header=air.header, tracks=[target]))
            spin(0.08)
            floor = 4.242
            depths = [floor] * (n * n)
            for row in range(8, 20):
                for col in range(8, 20):
                    depths[row * n + col] -= 0.3
            for row in range(30, 34):
                for col in range(30, 34):
                    depths[row * n + col] -= 2.0
            img = Image(header=air.header, width=n, height=n, step=4*n, encoding='32FC1',
                        data=struct.pack(f'<{n*n}f', *depths))
            for _ in range(8):
                publishers['info'].publish(info)
                publishers['odom'].publish(air)
                publishers['ground'].publish(car)
                publishers['targets'].publish(TargetTrackArray(header=air.header, tracks=[target]))
                spin(0.05)
                publishers['depth'].publish(img)
                spin(0.3, lambda: bool(frames))
                if frames:
                    break
            assert frames, log.read_text()
            frame = frames[-1]
            assert frame.source == 'nadir_depth'
            assert len(frame.points) == len(frame.point_class)
            assert any(cls == 5 for cls in frame.point_class)
            assert any(cls == 4 and p.z > 1.5 for p, cls in zip(frame.points, frame.point_class))
            obstacles = [p for p, cls in zip(frame.points, frame.point_class) if cls < 4]
            assert obstacles and all(0.28 < p.z < 0.32 for p in obstacles)
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
