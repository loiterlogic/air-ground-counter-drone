#!/usr/bin/env python3
"""Publish the fixed edges of the simulation's TF tree."""

from math import cos, isfinite, sin
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster
import yaml


def transform(parent, child, pose):
    if len(pose) != 6 or not all(isfinite(value) for value in pose):
        raise ValueError(f'invalid sensor pose for {child}')
    x, y, z, roll, pitch, yaw = pose
    cr, cp, cy = (cos(angle / 2) for angle in (roll, pitch, yaw))
    sr, sp, sy = (sin(angle / 2) for angle in (roll, pitch, yaw))
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation.x = float(x)
    msg.transform.translation.y = float(y)
    msg.transform.translation.z = float(z)
    msg.transform.rotation.x = sr * cp * cy - cr * sp * sy
    msg.transform.rotation.y = cr * sp * cy + sr * cp * sy
    msg.transform.rotation.z = cr * cp * sy - sr * sp * cy
    msg.transform.rotation.w = cr * cp * cy + sr * sp * sy
    return msg


def main():
    rclpy.init()
    node = Node('sensor_transforms')
    try:
        share = Path(get_package_share_directory('agc_sim'))
        mounts = yaml.safe_load((share / 'config/sensor_extrinsics.yaml').read_text())
        identity = (0.0,) * 6
        lidar, nadir = mounts['car_lidar'], mounts['drone_nadir']
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform([
            transform('agc_world', 'map', identity),
            transform('map', 'car/odom', identity),
            transform(lidar['body_frame'], lidar['mount_frame'], lidar['pose']),
            transform(lidar['mount_frame'], lidar['cloud_frame'], identity),
            transform(nadir['body_frame'], nadir['camera_frame'], nadir['pose']),
        ])
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
