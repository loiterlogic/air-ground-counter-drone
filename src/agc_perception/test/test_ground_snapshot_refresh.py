# Verify fresh self evidence against the same public risk map.

import os
from pathlib import Path
import subprocess
import time

from agc_msgs.msg import GroundMapSnapshot, ObstacleFootprintArray
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile


def test_refresh_between_map_ticks_and_revoke_on_external_observation(tmp_path):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('map_snapshot_refresh_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_map_snapshot_{os.getpid()}'
    flight = node.create_publisher(Odometry, f'{prefix}/flight', 10)
    ground = node.create_publisher(Odometry, f'{prefix}/ground', 20)
    footprints = node.create_publisher(ObstacleFootprintArray, f'{prefix}/footprints', 10)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps, snapshots = [], []
    node.create_subscription(OccupancyGrid, f'{prefix}/map', maps.append, latched)
    node.create_subscription(GroundMapSnapshot, f'{prefix}/map/ground_snapshot',
                             snapshots.append, latched)

    def wait_until(predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), log.read_text()

    def observe(points, external=()):
        stamp = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'world'
        odom.pose.pose.position.x = odom.pose.pose.position.y = 0.25
        odom.pose.pose.orientation.w = 1.0
        ground.publish(odom)
        odom.pose.pose.position.z = 6.0
        flight.publish(odom)
        frame = ObstacleFootprintArray(header=odom.header, points=list(external),
                                       self_occlusion_points=points)
        for _ in range(4):
            executor.spin_once(timeout_sec=0.01)
        footprints.publish(frame)
        return stamp

    map_file = tmp_path / 'map.yaml'
    map_file.write_text('resolution: 0.5\nsize_x: 4.0\nsize_y: 4.0\n'
                        'origin_x: -2.0\norigin_y: -2.0\n')
    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/map_adapter'
    log = tmp_path / 'map_adapter.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-r', f'/agc/map/valid:={prefix}/valid',
             '-p', f'map_file:={map_file}', '-p', f'map_topic:={prefix}/map',
             '-p', f'odom_topic:={prefix}/flight', '-p', f'self_filter_odom_topic:={prefix}/ground',
             '-p', f'footprint_topic:={prefix}/footprints', '-p', 'carve_enabled:=false'],
            stdout=output, stderr=subprocess.STDOUT)
        try:
            wait_until(lambda: all(p.get_subscription_count() for p in (flight, ground, footprints)))
            wait_until(lambda: bool(maps))
            observe([])
            wait_until(lambda: len(maps) >= 2)
            public_map = maps[-1]
            center = 4 * public_map.info.width + 4
            assert public_map.data[center] == -1

            self_points = [Point(x=x, y=y, z=0.15) for x in (0.125, 0.375)
                           for y in (0.125, 0.375)]
            stamp = observe(self_points)
            wait_until(lambda: any(s.observation_stamp == stamp for s in snapshots))
            refreshed = next(s for s in snapshots if s.observation_stamp == stamp)
            assert refreshed.map == public_map
            # 误差带（默认 0.3536）会把车体边缘外的未知粗格一并纳入候选，故不再断言
            # 「恰好 1 格」；只断言车心格在候选里且它的四个子格全被标记。
            coarse = list(refreshed.coarse_indices)
            assert center in coarse, coarse
            assert list(refreshed.self_masks)[coarse.index(center)] == 15

            # A new external observation in the risk band invalidates the private proof.
            stamp = observe(self_points, [Point(x=0.625, y=0.125, z=0.15)])
            wait_until(lambda: any(s.map == public_map and s.observation_stamp == stamp and
                                   center not in list(s.coarse_indices) for s in snapshots))
            assert maps[-1] == public_map
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()


def test_self_points_outside_body_are_not_self_evidence(tmp_path):
    """车体外的自车落点不得算作自车观测（ADR-0063）。

    车顶像素在斜视下投到地面时会偏出车体（车高×水平距/相机高）。把它登记成自车格会让
    该格当帧被 carve 跳过，冻成一格假 unknown：实测 20261122-custom-0-221920-3946 因此
    把安全层锁在 STOP_EMERGENCY 839 拍（d_iso=0.111 < d_emergency=1.0）。
    """
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('map_snapshot_self_body_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_map_snapshot_self_body_{os.getpid()}'
    flight = node.create_publisher(Odometry, f'{prefix}/flight', 10)
    ground = node.create_publisher(Odometry, f'{prefix}/ground', 20)
    footprints = node.create_publisher(ObstacleFootprintArray, f'{prefix}/footprints', 10)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    snapshots = []
    node.create_subscription(GroundMapSnapshot, f'{prefix}/map/ground_snapshot',
                             snapshots.append, latched)

    def wait_until(predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), log.read_text()

    def observe(points):
        stamp = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'world'
        odom.pose.pose.position.x = odom.pose.pose.position.y = 0.25
        odom.pose.pose.orientation.w = 1.0
        ground.publish(odom)
        odom.pose.pose.position.z = 6.0
        flight.publish(odom)
        frame = ObstacleFootprintArray(header=odom.header, points=[],
                                       self_occlusion_points=list(points))
        for _ in range(4):
            executor.spin_once(timeout_sec=0.01)
        footprints.publish(frame)
        return stamp

    map_file = tmp_path / 'map.yaml'
    map_file.write_text('resolution: 0.5\nsize_x: 4.0\nsize_y: 4.0\n'
                        'origin_x: -2.0\norigin_y: -2.0\n')
    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/map_adapter'
    log = tmp_path / 'map_adapter.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-r', f'/agc/map/valid:={prefix}/valid',
             '-p', f'map_file:={map_file}', '-p', f'map_topic:={prefix}/map',
             '-p', f'odom_topic:={prefix}/flight', '-p', f'self_filter_odom_topic:={prefix}/ground',
             '-p', f'footprint_topic:={prefix}/footprints', '-p', 'carve_enabled:=false',
             # 本用例只判「车体外的自车落点」；误差带会额外归属带内未知格，
             # 那由 `test_self_filter.cpp` 的 MarginBand 用例覆盖，这里显式关闭。
             '-p', 'self_filter_margin_m:=0.0'],
            stdout=output, stderr=subprocess.STDOUT)
        try:
            wait_until(lambda: all(p.get_subscription_count() for p in (flight, ground, footprints)))
            # 车心 (0.25,0.25)：粗格 (4,4) 的四个子格全在车体内；下面两点落在 (5,4) 外侧，出车体。
            outside = [Point(x=0.875, y=y, z=0.15) for y in (0.125, 0.375)]
            before = len(snapshots)
            observe(outside)
            wait_until(lambda: any((4 * 8 + 4) in list(s.coarse_indices) for s in snapshots[before:]))
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()


def test_lidar_source_rejects_bad_cloud_and_expires(tmp_path):
    from array import array
    import struct

    from agc_msgs.msg import MapSourceStatus
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Header

    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('map_lidar_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_map_lidar_{os.getpid()}'
    odom = node.create_publisher(Odometry, f'{prefix}/odom', 20)
    cloud = node.create_publisher(PointCloud2, f'{prefix}/cloud', 10)
    statuses = []
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(MapSourceStatus, f'{prefix}/map/source_status', statuses.append, qos)
    map_file = tmp_path / 'map.yaml'
    map_file.write_text('resolution: 0.5\nsize_x: 8.0\nsize_y: 8.0\norigin_x: -4.0\norigin_y: -4.0\n')
    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/map_adapter'
    log = tmp_path / 'lidar.log'

    def spin(seconds, predicate):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert predicate(), log.read_text()

    with log.open('w') as output:
        proc = subprocess.Popen([str(binary), '--ros-args',
                                 '-r', f'/agc/map/valid:={prefix}/valid',
                                 '-p', f'map_file:={map_file}', '-p', f'map_topic:={prefix}/map',
                                 '-p', f'lidar_topic:={prefix}/cloud',
                                 '-p', f'self_filter_odom_topic:={prefix}/odom'],
                                stdout=output, stderr=subprocess.STDOUT)
        try:
            spin(4, lambda: bool(statuses) and odom.get_subscription_count()
                 and cloud.get_subscription_count())
            assert statuses[-1].mode == MapSourceStatus.INVALID
            pose = Odometry(header=Header(frame_id='world'))
            pose.pose.pose.orientation.w = 1.0
            pose.pose.pose.position.z = 0.143
            packet = PointCloud2(header=Header(frame_id='wrong'), height=1, width=2,
                                 fields=[PointField(name=k, offset=i*4, datatype=PointField.FLOAT32,
                                                    count=1) for i, k in enumerate('xyz')],
                                 point_step=12, row_step=24,
                                 data=array('B', struct.pack('<6f', 1.0, 0.0, -0.32, 2.5, 0.0, -0.623)))
            for _ in range(26):
                stamp = node.get_clock().now().to_msg()
                pose.header.stamp = packet.header.stamp = stamp
                odom.publish(pose)
                executor.spin_once(timeout_sec=0.01)
                cloud.publish(packet)
                executor.spin_once(timeout_sec=0.02)
            assert all(s.mode == MapSourceStatus.INVALID for s in statuses)
            packet.header.frame_id = 'agc_car/car/lidar_link/lidar3d'
            deadline = time.monotonic() + 4.0
            while statuses[-1].mode != MapSourceStatus.LIDAR_ONLY and time.monotonic() < deadline:
                stamp = node.get_clock().now().to_msg()
                pose.header.stamp = packet.header.stamp = stamp
                odom.publish(pose)
                executor.spin_once(timeout_sec=0.01)
                cloud.publish(packet)
                executor.spin_once(timeout_sec=0.04)
            assert statuses[-1].mode == MapSourceStatus.LIDAR_ONLY, log.read_text()
            assert statuses[-1].lidar_valid and not statuses[-1].cam_valid
            spin(2, lambda: statuses[-1].mode == MapSourceStatus.INVALID)
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
