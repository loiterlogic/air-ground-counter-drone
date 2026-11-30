#!/usr/bin/env python3
"""Publish runtime health for the fault domains enabled by the top-level launch."""

from agc_msgs.msg import (
    AgcTaskState, AirControlPermit, GroundSafetyStatus, MapSourceStatus, TargetTrackArray,
)
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from agc_task.system_health import air_health, ground_health, map_health, stream_health, task_health


class SystemErrorMonitor(Node):
    def __init__(self):
        super().__init__('system_error_monitor')
        self._sources = {}
        self._samples = {}
        self._latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(DiagnosticArray, '/agc/system/diagnostics', self._latched)
        if self.declare_parameter('target_perception', False).value:
            self._watch('perception/target_stream', TargetTrackArray, '/agc/targets', 1.0,
                        sensor=True)
        if self.declare_parameter('ground', False).value:
            self._watch('task/state', AgcTaskState, '/agc/task/state', 3.0, task_health)
            self._watch('perception/map_sources', MapSourceStatus, '/agc/map/source_status', 3.0,
                        map_health)
            self._watch('ground/safety', GroundSafetyStatus, '/agc/ground/safety_status', 1.0,
                        ground_health)
        if self.declare_parameter('own_air', False).value:
            self._watch('air/control', AirControlPermit, '/agc/air/control_permit', 3.0, air_health)
            self._watch('air/px4_link', Odometry, '/agc/air/odom', 1.0, sensor=True)
        if self.declare_parameter('target_px4', False).value:
            self._watch('target/px4_link', VehicleOdometry, '/px4_1/fmu/out/vehicle_odometry',
                        1.0, sensor=True)
        self._jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True), post_callback=self._on_jump)
        self.create_timer(1.0, self._publish)

    def _watch(self, name, message_type, topic, max_age, assess=None, *, sensor=False):
        def on_sample(msg):
            if (isinstance(msg, AirControlPermit) and msg.schema_version == AirControlPermit.VERSION
                    and msg.mode == AirControlPermit.CLAIM):
                return
            now = self.get_clock().now().nanoseconds
            header = getattr(msg, 'header', None)
            stamp = now if header is None else header.stamp.sec * 10**9 + header.stamp.nanosec
            if stamp > now:
                return
            assessment = assess(msg) if assess else (DiagnosticStatus.OK, 'receiving')
            self._samples[name] = (stamp, assessment)

        qos = qos_profile_sensor_data if sensor else self._latched
        subscription = self.create_subscription(message_type, topic, on_sample, qos)
        self._sources[name] = (subscription, topic, int(max_age * 10**9))

    def _on_jump(self, _jump):
        self._samples.clear()

    def _publish(self):
        now = self.get_clock().now()
        statuses = []
        for name, (subscription, topic, max_age) in self._sources.items():
            stamp, assessment = self._samples.get(name, (None, None))
            level, message = stream_health(stamp, now.nanoseconds, max_age,
                                           subscription.get_publisher_count(), assessment)
            values = [KeyValue(key='topic', value=topic)]
            if stamp is not None:
                values.append(KeyValue(key='age_s', value=f'{(now.nanoseconds - stamp) / 10**9:.3f}'))
            statuses.append(DiagnosticStatus(name=f'AGC/{name}', level=level, message=message,
                                             hardware_id='agc_sim', values=values))
        report = DiagnosticArray(status=statuses)
        report.header.stamp = now.to_msg()
        self._pub.publish(report)


def main():
    rclpy.init()
    node = SystemErrorMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
