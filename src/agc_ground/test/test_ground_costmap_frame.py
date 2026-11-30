import os
from pathlib import Path
import subprocess
import time

from agc_msgs.msg import GroundNavigationMap, MapEvidenceSnapshot, MapSourceStatus
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


def test_foreign_evidence_revokes_world_map_without_publishing_foreign_payload(tmp_path):
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('ground_costmap_frame_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    prefix = f'/test_ground_costmap_frame_{os.getpid()}'
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(MapEvidenceSnapshot, f'{prefix}/evidence', latched)
    maps, navigation, validity, sources = [], [], [], []
    node.create_subscription(OccupancyGrid, f'{prefix}/map', maps.append, latched)
    node.create_subscription(GroundNavigationMap, f'{prefix}/map/navigation', navigation.append,
                             latched)
    node.create_subscription(Bool, f'{prefix}/map/valid', validity.append, latched)
    node.create_subscription(MapSourceStatus, f'{prefix}/map/source_status', sources.append,
                             latched)
    binary = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/ground_costmap'
    log = tmp_path / 'ground_costmap.log'

    def wait_until(predicate):
        deadline = time.monotonic() + 5
        while not predicate() and time.monotonic() < deadline and proc.poll() is None:
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), log.read_text()

    def evidence(stamp, epoch, geometry_frame, source_frame):
        msg = MapEvidenceSnapshot(schema_version=MapEvidenceSnapshot.VERSION, epoch_id=epoch,
                                  valid=True, resolution_m=0.5)
        msg.geometry.header.stamp.sec = msg.sources.header.stamp.sec = stamp
        msg.geometry.header.frame_id = geometry_frame
        msg.sources.header.frame_id = source_frame
        msg.geometry.info.width = msg.geometry.info.height = 1
        msg.geometry.info.resolution = 0.5
        msg.geometry.info.origin.orientation.w = 1.0
        msg.geometry.data = [0]
        msg.sources.mode = MapSourceStatus.FULL
        msg.sources.cam_valid = msg.sources.lidar_valid = True
        return msg

    with log.open('w') as output:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-p', f'map_topic:={prefix}/map',
             '-p', f'geometry_snapshot_topic:={prefix}/evidence'],
            stdout=output, stderr=subprocess.STDOUT)
        try:
            wait_until(lambda: pub.get_subscription_count() != 0)
            world = evidence(10, 7, 'agc_world', 'agc_world')
            pub.publish(world)
            wait_until(lambda: maps and navigation and validity and sources)
            assert validity[-1].data and navigation[-1].valid
            assert navigation[-1].risk.map == maps[-1]
            assert sources[-1] == world.sources

            # Reject both internally consistent foreign geometry and a foreign source header.
            for index, (geometry_frame, source_frame) in enumerate(
                    [('world', 'world'), ('agc_world', 'world'), ('', '')], start=1):
                before = (len(navigation), len(validity), len(sources))
                pub.publish(evidence(10 + index, 99, geometry_frame, source_frame))
                wait_until(lambda: all(len(messages) > count for messages, count in
                                       zip((navigation, validity, sources), before)))
                invalid = navigation[-1]
                assert not validity[-1].data and not invalid.valid
                assert invalid.epoch_id == world.epoch_id
                assert invalid.risk.map.header == world.geometry.header
                assert not invalid.risk.map.data
                assert invalid.sources == sources[-1]
                assert invalid.sources == MapSourceStatus(header=world.geometry.header)

                # A refresh of the previously accepted world map must re-establish validity.
                # Its unchanged geometry can be republished only after the cache is reset.
                before = (len(maps), len(navigation), len(validity), len(sources))
                world.self_occlusion_refresh = True
                pub.publish(world)
                wait_until(lambda: all(len(messages) > count for messages, count in
                                       zip((maps, navigation, validity, sources), before)))
                assert validity[-1].data and navigation[-1].valid
                assert sources[-1] == world.sources
            assert len(maps) == 4 and all(grid.header == world.geometry.header for grid in maps)
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
