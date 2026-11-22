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
            assert list(refreshed.coarse_indices) == [center]
            assert list(refreshed.self_masks) == [15]

            # A new external observation in the risk band invalidates the private proof.
            stamp = observe(self_points, [Point(x=0.625, y=0.125, z=0.15)])
            wait_until(lambda: any(s.map == public_map and s.observation_stamp == stamp and
                                   not s.coarse_indices for s in snapshots))
            assert maps[-1] == public_map
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
