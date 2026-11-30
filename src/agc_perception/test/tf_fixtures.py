from math import sqrt

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class PosePublisher:
    def __init__(self, node, topic, child, qos, lidar_z=0.48, camera_frame='drone/nadir_camera'):
        self.child = child
        self.odom = node.create_publisher(Odometry, topic, qos)
        self.tf = TransformBroadcaster(node)
        self.static_tf = StaticTransformBroadcaster(node)
        mount = TransformStamped()
        mount.header.frame_id = child
        if child == 'car/base_link':
            mount.child_frame_id = 'agc_car/car/lidar_link/lidar3d'
            mount.transform.translation.z = lidar_z
            mount.transform.rotation.w = 1.0
        else:
            mount.child_frame_id = camera_frame
            mount.transform.translation.z = -0.242
            mount.transform.rotation.y = mount.transform.rotation.w = sqrt(0.5)
        self.static_tf.sendTransform(mount)

    def transform(self, msg):
        transform = TransformStamped(header=msg.header, child_frame_id=self.child)
        p = msg.pose.pose.position
        transform.transform.translation.x = p.x
        transform.transform.translation.y = p.y
        transform.transform.translation.z = p.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.tf.sendTransform(transform)

    def publish(self, msg):
        self.odom.publish(msg)
        self.transform(msg)

    def get_subscription_count(self):
        return self.odom.get_subscription_count()
