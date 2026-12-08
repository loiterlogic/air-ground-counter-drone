# Verify fresh self evidence against the same public risk map.

import os
from pathlib import Path
import subprocess
import time

from agc_control.qos_profiles import sensor_stream_qos, state_latched_qos
from agc_msgs.msg import GroundNavigationMap, MapEvidenceSnapshot, ObstacleFootprintArray
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf_fixtures import PosePublisher


def test_refresh_between_map_ticks_and_revoke_on_external_observation(tmp_path):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('map_snapshot_refresh_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_map_snapshot_{os.getpid()}'
    camera_frame = 'observer/nadir_camera'
    flight = PosePublisher(node, f'{prefix}/flight', 'observer/base_link', 10,
                           camera_frame=camera_frame)
    ground = PosePublisher(node, f'{prefix}/ground', 'car/base_link', 20)
    footprints = node.create_publisher(
        ObstacleFootprintArray, f'{prefix}/footprints', state_latched_qos())
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps, snapshots = [], []
    node.create_subscription(OccupancyGrid, f'{prefix}/map', maps.append, latched)
    node.create_subscription(GroundNavigationMap, f'{prefix}/map/navigation',
                             lambda msg: snapshots.append(msg.risk), latched)

    def wait_until(predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), log.read_text()

    def observe(points, external=()):
        stamp = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'agc_world'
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
    ground_costmap = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/ground_costmap'
    with log.open('w') as output:
        converter = subprocess.Popen(
            [str(ground_costmap), '--ros-args', '-p', f'map_topic:={prefix}/map',
             '-p', f'geometry_snapshot_topic:={prefix}/geometry'],
            stdout=output, stderr=subprocess.STDOUT)
        proc = subprocess.Popen(
            [str(binary), '--ros-args',
             '-p', f'map_file:={map_file}', '-p', f'geometry_snapshot_topic:={prefix}/geometry',
             '-p', f'self_filter_odom_topic:={prefix}/ground',
             '-p', f'footprint_topic:={prefix}/footprints', '-p', 'carve_enabled:=false',
             '-p', f'camera_frame:={camera_frame}', '-p', 'obstacle_sources:=[nadir_projection]'],
            stdout=output, stderr=subprocess.STDOUT)
        try:
            wait_until(lambda: bool(snapshots) and all(
                p.get_subscription_count() for p in (ground, footprints)))
            wait_until(lambda: bool(maps))
            observe([])
            wait_until(lambda: len(maps) >= 2)
            public_map = maps[-1]
            assert public_map.header.frame_id == 'agc_world'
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
            converter.terminate()
            converter.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()


def test_self_points_outside_body_are_not_self_evidence(tmp_path):
    """车体外的自车落点不得算作自车观测（ADR-0063）。

    车顶像素在斜视下投到地面时会偏出车体（车高×水平距/相机高）。把它登记成自车格会让
    该格当帧被 carve 跳过，冻成一格假 unknown：实测 20261122-custom-0-221920-3946 因此
    把安全层锁在 STOP_EMERGENCY 839 拍（d_iso=0.111 < d_emergency=1.0）。
    """
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock

    context = rclpy.Context()
    rclpy.init(context=context)
    prefix = f'/test_map_snapshot_self_body_{os.getpid()}'
    tf_args = ['-r', f'/tf:={prefix}/tf', '-r', f'/tf_static:={prefix}/tf_static']
    node = rclpy.create_node('map_snapshot_self_body_test', context=context,
                             cli_args=['--ros-args', *tf_args])
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    camera_frame = f'{prefix[1:]}/nadir_camera'
    flight = PosePublisher(node, f'{prefix}/flight', 'drone/base_link', sensor_stream_qos(),
                           camera_frame=camera_frame)
    ground = PosePublisher(node, f'{prefix}/ground', 'car/base_link', sensor_stream_qos())
    clock = node.create_publisher(Clock, f'{prefix}/clock', state_latched_qos())
    footprints = node.create_publisher(
        ObstacleFootprintArray, f'{prefix}/footprints', state_latched_qos())
    evidence, snapshots = [], []
    latched = state_latched_qos(depth=10)
    node.create_subscription(MapEvidenceSnapshot, f'{prefix}/geometry', evidence.append, latched)
    node.create_subscription(GroundNavigationMap, f'{prefix}/map/navigation',
                             lambda msg: snapshots.append(msg.risk), latched)

    def wait_until(predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), log.read_text()

    def at(ms):
        stamp = Time(nanoseconds=ms * 1_000_000).to_msg()
        clock.publish(Clock(clock=stamp))
        wait_until(lambda: evidence[-1].geometry.header.stamp == stamp)
        return stamp

    def publish_poses(stamp):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'agc_world'
        odom.pose.pose.position.x = odom.pose.pose.position.y = 0.25
        odom.pose.pose.orientation.w = 1.0
        flight_odom = Odometry(header=odom.header)
        flight_odom.pose.pose.position.x = flight_odom.pose.pose.position.y = 0.25
        flight_odom.pose.pose.position.z = 6.0
        flight_odom.pose.pose.orientation.w = 1.0
        ground.publish(odom)
        flight.transform(flight_odom)
        return odom.header

    map_file = tmp_path / 'map.yaml'
    map_file.write_text('resolution: 0.5\nsize_x: 4.0\nsize_y: 4.0\n'
                        'origin_x: -2.0\norigin_y: -2.0\n')
    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/map_adapter'
    log = tmp_path / 'map_adapter.log'
    ground_costmap = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/ground_costmap'
    with log.open('w') as output:
        converter = subprocess.Popen(
            [str(ground_costmap), '--ros-args', '-p', f'map_topic:={prefix}/map',
             '-p', f'geometry_snapshot_topic:={prefix}/geometry'],
            stdout=output, stderr=subprocess.STDOUT)
        proc = subprocess.Popen(
            [str(binary), '--ros-args', *tf_args,
             '-r', f'/clock:={prefix}/clock', '-p', 'use_sim_time:=true',
             '-r', f'/agc/scenario/reset_epoch:={prefix}/epoch',
             '-p', 'rate_hz:=10.0', '-p', f'camera_frame:={camera_frame}',
             '-p', f'map_file:={map_file}', '-p', f'geometry_snapshot_topic:={prefix}/geometry',
             '-p', f'self_filter_odom_topic:={prefix}/ground',
             '-p', f'footprint_topic:={prefix}/footprints', '-p', 'carve_enabled:=false',
             # 本用例只判「车体外的自车落点」；误差带会额外归属带内未知格，
             # 那由 `test_self_filter.cpp` 的 MarginBand 用例覆盖，这里显式关闭。
             '-p', 'self_filter_margin_m:=0.0'],
            stdout=output, stderr=subprocess.STDOUT)
        try:
            wait_until(lambda: bool(snapshots) and bool(evidence) and all(
                p.get_subscription_count() for p in (clock, ground, footprints,
                    flight.tf.pub_tf, flight.static_tf.pub_tf)))

            def observe(ms, points):
                stamp = at(ms)
                header = publish_poses(stamp)
                footprints.publish(ObstacleFootprintArray(
                    header=header, points=[], self_occlusion_points=points))
                # With the clock paused, only the footprint callback can publish a refresh.
                wait_until(lambda: evidence[-1].self_occlusion_refresh)
                return stamp

            # Initialize the fine grid and confirm that the adapter consumed the warm-up odom.
            warmup = observe(1000, [])
            at(1100)
            wait_until(lambda: any(s.odom_stamp == warmup for s in snapshots))

            # 车心 (0.25,0.25)：粗格 (4,4) 的四个子格全在车体内；下面两点落在 (5,4) 外侧，出车体。
            outside = [Point(x=0.875, y=y, z=0.15) for y in (0.125, 0.375)]
            before = len(snapshots)
            stamp = observe(1200, outside)
            at(1300)
            wait_until(lambda: any(s.odom_stamp == stamp and (4 * 8 + 4) in s.coarse_indices
                                   and (4 * 8 + 5) not in s.coarse_indices
                                   for s in snapshots[before:]))
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            converter.terminate()
            converter.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()


def test_map_sources_validate_and_recover(tmp_path):
    from array import array
    import struct

    from agc_msgs.msg import MapSourceStatus
    from rclpy.duration import Duration
    from sensor_msgs.msg import CameraInfo, PointCloud2, PointField
    from std_msgs.msg import Header

    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('map_lidar_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_map_lidar_{os.getpid()}'
    odom = PosePublisher(node, f'{prefix}/odom', 'car/base_link', 20)
    cloud = node.create_publisher(PointCloud2, f'{prefix}/cloud', 10)
    flight = PosePublisher(node, f'{prefix}/flight', 'drone/base_link', 10)
    camera = node.create_publisher(CameraInfo, f'{prefix}/camera', 10)
    footprints = node.create_publisher(
        ObstacleFootprintArray, f'{prefix}/footprints', state_latched_qos())
    statuses = []
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(MapEvidenceSnapshot, f'{prefix}/geometry',
                             lambda msg: statuses.append(msg.sources), qos)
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

                                 '-p', f'map_file:={map_file}', '-p', f'geometry_snapshot_topic:={prefix}/geometry',
                                 '-p', f'lidar_topic:={prefix}/cloud',
                                 '-p', f'cam_info_topic:={prefix}/camera',
                                 '-p', f'footprint_topic:={prefix}/footprints',
                                 '-p', 'rate_hz:=10.0', '-p', 'carve_enabled:=false',
                                 '-p', f'self_filter_odom_topic:={prefix}/odom'],
                                stdout=output, stderr=subprocess.STDOUT)
        try:
            spin(4, lambda: bool(statuses) and all(p.get_subscription_count()
                 for p in (odom, cloud, camera, footprints)))
            assert statuses[-1].mode == MapSourceStatus.INVALID
            pose = Odometry(header=Header(frame_id='agc_world'))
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
            # 收到新激光后应立即触发发布，消除 10 Hz 反相锁定导致的 ~100 ms 假陈旧。
            assert 0.0 <= statuses[-1].lidar_age_s < 0.08, statuses[-1].lidar_age_s

            camera.publish(CameraInfo(width=100, height=100,
                                      k=[100., 0., 50., 0., 100., 50., 0., 0., 1.]))
            air_pose = Odometry(header=Header(frame_id='agc_world'))
            air_pose.pose.pose.orientation.w = 1.0
            air_pose.pose.pose.position.z = 6.0
            exposure_delay = Duration(seconds=0.6)

            def feed_sources(seconds, with_camera=True):
                first = len(statuses)
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    next_frame = time.monotonic() + 0.1
                    now = node.get_clock().now()
                    pose.header.stamp = packet.header.stamp = now.to_msg()
                    odom.publish(pose)
                    if with_camera:
                        air_pose.header.stamp = (now - exposure_delay).to_msg()
                        flight.publish(air_pose)
                    executor.spin_once(timeout_sec=0.02)
                    cloud.publish(packet)
                    if with_camera:
                        footprints.publish(ObstacleFootprintArray(header=air_pose.header,
                                                                  source='nadir_depth'))
                    while time.monotonic() < next_frame:
                        executor.spin_once(timeout_sec=0.01)
                return statuses[first:]

            def assert_recovery():
                recovering = feed_sources(0.7)
                assert any(s.cam_valid and s.lidar_valid for s in recovering), log.read_text()
                assert all(s.mode != MapSourceStatus.FULL for s in recovering)
                recovered = feed_sources(0.7)
                assert any(s.mode == MapSourceStatus.FULL for s in recovered), log.read_text()

            # The exposure stays more than 0.5 s old and within the 1.0 s freshness limit.
            assert_recovery()
            lidar_only = feed_sources(0.8, with_camera=False)
            assert statuses[-1].mode == MapSourceStatus.LIDAR_ONLY, log.read_text()
            assert statuses[-1].lidar_valid and not statuses[-1].cam_valid
            # 收到新激光后应立即触发发布，消除 10 Hz 反相锁定导致的 ~100 ms 假陈旧；
            # 检查本段所有 LIDAR_ONLY 样本中的最小年龄（排除循环结束后周期心跳的 100 ms 尾样本）。
            lidar_ages = [s.lidar_age_s for s in lidar_only if s.mode == MapSourceStatus.LIDAR_ONLY]
            assert lidar_ages and 0.0 <= min(lidar_ages) < 0.08, lidar_ages
            assert_recovery()
            spin(2, lambda: statuses[-1].mode == MapSourceStatus.INVALID)
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()


def test_lidar_free_evidence_recovers_after_source_timeout_until_ray_expires(tmp_path):
    from array import array
    import math
    import struct

    from agc_msgs.msg import MapSourceStatus
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Header, Int32

    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('map_lidar_free_hold_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_lidar_free_{os.getpid()}'
    clock = node.create_publisher(Clock, f'{prefix}/clock', 1)
    epoch = node.create_publisher(Int32, f'{prefix}/epoch', state_latched_qos())
    odom = PosePublisher(node, f'{prefix}/odom', 'car/base_link', 20, lidar_z=0.57)
    cloud = node.create_publisher(PointCloud2, f'{prefix}/cloud', 10)
    maps, evidences, statuses = [], [], []
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(MapEvidenceSnapshot, f'{prefix}/geometry',
                             lambda msg: maps.append(msg.geometry), qos)
    node.create_subscription(OccupancyGrid, f'{prefix}/evidence', evidences.append, qos)
    node.create_subscription(MapEvidenceSnapshot, f'{prefix}/geometry',
                             lambda msg: statuses.append(msg.sources), qos)
    map_file = tmp_path / 'map.yaml'
    map_file.write_text('resolution: 0.5\nsize_x: 8.0\nsize_y: 8.0\norigin_x: -4.0\norigin_y: -4.0\n')
    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/map_adapter'
    log = tmp_path / 'lidar_free.log'

    def spin(seconds, predicate):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert predicate(), log.read_text()

    def fine_cell(grid, wx, wy):
        ix = int((wx - grid.info.origin.position.x) / grid.info.resolution)
        iy = int((wy - grid.info.origin.position.y) / grid.info.resolution)
        return grid.data[iy * grid.info.width + ix]

    with log.open('w') as output:
        proc = subprocess.Popen([str(binary), '--ros-args',

                                 '-r', f'/clock:={prefix}/clock', '-p', 'use_sim_time:=true',
                                 '-r', f'/agc/scenario/reset_epoch:={prefix}/epoch',
                                 '-p', f'map_file:={map_file}', '-p', f'geometry_snapshot_topic:={prefix}/geometry',
                                 '-p', f'evidence_map_topic:={prefix}/evidence',
                                 '-p', f'lidar_topic:={prefix}/cloud',
                                 '-p', 'rate_hz:=10.0', '-p', 'carve_enabled:=false',
                                 '-p', 'lidar_max_points:=15840',
                                 '-p', f'self_filter_odom_topic:={prefix}/odom'],
                                stdout=output, stderr=subprocess.STDOUT)
        try:
            spin(4, lambda: bool(statuses) and all(
                p.get_subscription_count() for p in (clock, odom, cloud, epoch)))
            pose = Odometry(header=Header(frame_id='agc_world'))
            pose.pose.pose.orientation.w = 1.0
            pose.pose.pose.position.z = 0.143
            sensor_height = pose.pose.pose.position.z + 0.57
            fields = [PointField(name=k, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                      for i, k in enumerate('xyz')]
            # Ground return at x=2.5 m clears (2.1, 0.0) in the fine grid; second packet clears -x.
            pkt_east = PointCloud2(header=Header(frame_id='agc_car/car/lidar_link/lidar3d'),
                                   height=1, width=1, fields=fields, point_step=12, row_step=12,
                                   data=array('B', struct.pack('<3f', 2.5, 0.0, -sensor_height)))
            pkt_west = PointCloud2(header=Header(frame_id='agc_car/car/lidar_link/lidar3d'),
                                   height=1, width=1, fields=fields, point_step=12, row_step=12,
                                   data=array('B', struct.pack('<3f', -2.5, 0.0, -sensor_height)))

            def at(ms):
                stamp = Time(nanoseconds=ms * 1_000_000).to_msg()
                clock.publish(Clock(clock=stamp))
                spin(2, lambda: statuses[-1].header.stamp == stamp)
                return stamp

            def drain_wall(seconds=0.15):
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.01)

            def observe(ms, packet):
                stamp = at(ms)
                pose.header.stamp = packet.header.stamp = stamp
                # Ensure the matching transform reaches the filter before the cloud.
                odom.publish(pose)
                drain_wall(0.06)
                cloud.publish(packet)
                drain_wall()
                stamp = at(ms + 100)
                assert statuses[-1].mode == MapSourceStatus.LIDAR_ONLY, log.read_text()
                assert abs(statuses[-1].lidar_age_s - 0.1) < 1e-9, log.read_text()
                return stamp

            def expect_east(stamp, value):
                spin(2, lambda: bool(evidences) and evidences[-1].header.stamp == stamp and
                     fine_cell(evidences[-1], 2.1, 0.0) == value)

            for ms in (1000, 1200):
                stamp = observe(ms, pkt_east)
            expect_east(stamp, 0)
            for ms in range(1600, 3601, 400):
                stamp = observe(ms, pkt_west)
            expect_east(stamp, 0)

            # A paused clock must not run periodic map publication or age evidence.
            drain_wall()
            stalled_count = len(statuses)
            drain_wall(0.45)  # > 4 periods at the configured 10 Hz
            assert len(statuses) == stalled_count, log.read_text()
            expect_east(stamp, 0)

            stamp = at(4300)
            assert statuses[-1].mode == MapSourceStatus.INVALID, log.read_text()
            expect_east(stamp, -1)
            stamp = at(6024)
            assert statuses[-1].mode == MapSourceStatus.INVALID, log.read_text()
            assert abs(statuses[-1].lidar_age_s - 2.424) < 1e-9, log.read_text()
            # The first fresh scan sees only west. It must restore the still-unexpired east ray.
            expect_east(observe(6200, pkt_west), 0)

            # The east ray was last seen at 1.2 s. Restoring it did not restart its 15 s lifetime.
            stamp = at(16300)
            assert statuses[-1].mode == MapSourceStatus.INVALID, log.read_text()
            expect_east(stamp, -1)
            stamp = observe(16400, pkt_west)
            expect_east(stamp, -1)
            assert fine_cell(evidences[-1], -2.1, 0.0) == 0, log.read_text()

            # A ROS time rewind invalidates immediately and clears accumulated evidence.
            at(800)
            assert statuses[-1].mode == MapSourceStatus.INVALID, log.read_text()
            stamp = at(900)
            spin(2, lambda: bool(maps) and bool(maps[-1].data) and maps[-1].header.stamp == stamp and
                 all(cell == -1 for cell in maps[-1].data))
            stamp = observe(1000, pkt_east)
            spin(2, lambda: bool(evidences) and evidences[-1].header.stamp == stamp and
                 fine_cell(evidences[-1], -2.1, 0.0) == -1)

            # At the stalled start, the 43° ground ray observes a near-field cell
            # outside the vehicle envelope. A full-sized frame may contain invalid returns.
            ground_x = sensor_height / math.tan(math.radians(43))
            invalid_return = struct.pack('<3f', math.inf, math.inf, math.inf)
            near_cloud = PointCloud2(
                header=Header(frame_id=pkt_east.header.frame_id),
                height=44, width=360, fields=fields, point_step=12, row_step=4320,
                data=array('B', struct.pack('<3f', ground_x, 0.0, -sensor_height)
                           + invalid_return * (360 * 44 - 1)))
            stamp = observe(1200, near_cloud)
            spin(2, lambda: evidences[-1].header.stamp == stamp and
                 fine_cell(evidences[-1], 0.69, 0.0) == 0)
            assert fine_cell(evidences[-1], 0.89, 0.0) == -1

            # Same-clock epoch reset: delayed input at/before the reset floor
            # cannot revive old evidence, even if TF for it is delivered again.
            epoch.publish(Int32(data=1))
            spin(2, lambda: statuses[-1].mode == MapSourceStatus.INVALID)
            odom.publish(pose)
            cloud.publish(near_cloud)
            drain_wall()
            at(1400)
            assert statuses[-1].mode == MapSourceStatus.INVALID, log.read_text()
            expect_east(observe(1500, near_cloud), -1)
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()


def test_depth_uses_measured_support_for_obstacles_and_ground(tmp_path):
    from agc_msgs.msg import PerceptionCellMeta
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import Header

    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('map_depth_support_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_depth_support_{os.getpid()}'
    odom = PosePublisher(node, f'{prefix}/odom', 'drone/base_link', 10)
    info = node.create_publisher(CameraInfo, f'{prefix}/info', 10)
    footprints = node.create_publisher(
        ObstacleFootprintArray, f'{prefix}/footprints', state_latched_qos())
    evidence, meta = [], []
    node.create_subscription(OccupancyGrid, f'{prefix}/evidence', evidence.append, 10)
    node.create_subscription(PerceptionCellMeta, f'{prefix}/meta', meta.append, 10)
    map_file = tmp_path / 'map.yaml'
    map_file.write_text('resolution: 0.5\nsize_x: 8.0\nsize_y: 8.0\norigin_x: -4.0\norigin_y: -4.0\n')
    binary = Path(get_package_prefix('agc_perception')) / 'lib/agc_perception/map_adapter'
    log = tmp_path / 'map_depth_support.log'

    pose = Odometry(header=Header(frame_id='agc_world'))
    pose.pose.pose.position.z = 6.0
    pose.pose.pose.orientation.w = 1.0
    intrinsics = CameraInfo(width=64, height=64)
    intrinsics.k = [40., 0., 31.5, 0., 40., 31.5, 0., 0., 1.]
    # One instance ID deliberately covers two separate supports on either side of a gap.
    sides = [Point(x=x, y=y, z=1.0) for x in (-1.125, -0.875, 0.875, 1.125)
             for y in (-0.375, -0.125, 0.125, 0.375)]
    gap = (0.125, 0.125)
    behind = (-1.125, 1.125)
    occupied = (-1.125, 0.125)
    weak = (0.125, -1.125)
    ambiguous = (0.125, -1.625)

    def spin_until(predicate):
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not predicate():
            executor.spin_once(timeout_sec=0.01)
        assert predicate(), log.read_text()

    def feed(include_ground):
        unclear = [Point(x=x + dx, y=y, z=0.3) for x, y in (weak, ambiguous)
                   for dx in ((0.0,) if (x, y) == weak else (-0.025, 0.025))]
        ground = [Point(x=x + dx, y=y, z=0.0) for x, y in (gap, behind, occupied, weak, ambiguous)
                  for dx in (-0.025, 0.025)] if include_ground else []
        variances = [0.] * len(sides) + [1.] * len(unclear) + [0.] * len(ground)
        frame = ObstacleFootprintArray(source='nadir_depth', points=sides + unclear + ground,
                                      point_class=[1] * (len(sides) + len(unclear)) + [5] * len(ground),
                                      point_instance_id=['shared'] * len(sides) + [''] * (len(unclear) + len(ground)),
                                      point_cov_xx=variances, point_cov_yy=variances,
                                      point_cov_xy=[0.] * len(variances))
        for _ in range(12):
            pose.header.stamp = node.get_clock().now().to_msg()
            odom.publish(pose)
            info.publish(intrinsics)
            executor.spin_once(timeout_sec=0.01)
            frame.header = pose.header
            footprints.publish(frame)
            deadline = time.monotonic() + 0.08
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)

    def cell(where):
        x, y = where
        return int((y + 4.0) / 0.25) * 32 + int((x + 4.0) / 0.25)

    with log.open('w') as output:
        proc = subprocess.Popen([str(binary), '--ros-args',

                                 '-p', f'map_file:={map_file}', '-p', f'geometry_snapshot_topic:={prefix}/geometry',
                                 '-p', f'evidence_map_topic:={prefix}/evidence',
                                 '-p', f'cell_meta_topic:={prefix}/meta',
                                 '-p', f'cam_info_topic:={prefix}/info',
                                 '-p', f'footprint_topic:={prefix}/footprints', '-p', 'rate_hz:=10.0'],
                                stdout=output, stderr=subprocess.STDOUT)
        try:
            spin_until(lambda: all(p.get_subscription_count() for p in (info, footprints)))
            feed(False)
            spin_until(lambda: bool(evidence and meta) and evidence[-1].data[cell(occupied)] == 100)
            assert evidence[-1].data[cell(gap)] == evidence[-1].data[cell(behind)] == -1
            assert meta[-1].fully_visible[cell(behind)] == 0

            feed(True)
            spin_until(lambda: meta[-1].fully_visible[cell(behind)] == 1 and
                       all(evidence[-1].data[cell(p)] == 0 for p in (gap, behind, weak)))
            assert evidence[-1].data[cell(occupied)] == 100
            assert evidence[-1].data[cell(ambiguous)] == -1
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
