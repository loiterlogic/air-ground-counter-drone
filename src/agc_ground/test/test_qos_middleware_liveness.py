"""Live middleware QoS monitoring and upstream-liveness verification.

Exercises real production binaries and Python `QosEventMonitor`:
1. `ground_drive_relay` immediately zeroes `/model/agc_car/cmd_vel` when the upstream
   `/agc/ground/cmd_vel` publisher disconnects—even while `/clock` is completely frozen
   (proving middleware matched/liveliness detection works independently of sim-time watchdog).
2. `ground_drive_relay` emits explicit `[QOS_INCOMPATIBLE]` `policy=RELIABILITY` error log
   when an upstream publisher offers `BEST_EFFORT` on `/agc/ground/cmd_vel`.
3. Python `QosEventMonitor` catches incompatible QoS in live DDS and raises `has_blocking_anomaly`.
"""

from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from agc_control.qos_profiles import (
    QosEventMonitor,
    control_cmd_qos,
    sensor_stream_qos,
)
from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


def _clock_msg(sim_ms: int) -> Clock:
    msg = Clock()
    msg.clock.sec = sim_ms // 1000
    msg.clock.nanosec = (sim_ms % 1000) * 1_000_000
    return msg


def _stop_proc(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5.0)


def _spin_until(exe: SingleThreadedExecutor, pred, timeout_s: float = 5.0, tick=None) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if tick is not None:
            tick()
        exe.spin_once(timeout_sec=0.02)
        if pred():
            return True
        time.sleep(0.01)
    return pred()


def test_ground_drive_relay_stops_immediately_on_upstream_disconnect_while_clock_frozen(tmp_path):
    binary = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/ground_drive_relay'
    domain = 170 + (os.getpid() % 20)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node('test_relay_liveness', context=ctx)
    exe = SingleThreadedExecutor(context=ctx)
    exe.add_node(node)

    clock_pub = node.create_publisher(Clock, '/clock', 10)
    cmd_pub = node.create_publisher(TwistStamped, '/agc/ground/cmd_vel', control_cmd_qos())
    out_cmds: list[Twist] = []
    node.create_subscription(Twist, '/model/agc_car/cmd_vel', out_cmds.append, control_cmd_qos())

    log = tmp_path / 'relay_liveness.log'
    with log.open('w', encoding='utf-8') as fh:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-p', 'use_sim_time:=true', '-p', 'watchdog_s:=5.0'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(tmp_path)),
            stdout=fh, stderr=subprocess.STDOUT,
        )
        try:
            sim_ms = [2000]

            def send_drive():
                sim_ms[0] += 50
                clk = _clock_msg(sim_ms[0])
                clock_pub.publish(clk)
                cmd = TwistStamped()
                cmd.header.frame_id = 'car/base_link'
                cmd.header.stamp = clk.clock
                cmd.twist.linear.x = 0.6
                cmd_pub.publish(cmd)

            assert _spin_until(
                exe, lambda: any(abs(c.linear.x - 0.6) < 1e-3 for c in out_cmds),
                timeout_s=5.0, tick=send_drive,
            ), f'relay never forwarded initial cmd; log={log.read_text()}'

            # Keep /clock completely frozen from here on (sim watchdog_s=5.0 cannot expire),
            # destroy upstream publisher → middleware disconnect hook must immediately zero velocity.
            out_cmds.clear()
            node.destroy_publisher(cmd_pub)
            cmd_pub = None

            assert _spin_until(
                exe, lambda: any(abs(c.linear.x) < 1e-6 for c in out_cmds),
                timeout_s=3.0,
            ), f'relay did not immediately stop on upstream disconnect; log={log.read_text()}'
        finally:
            _stop_proc(proc)
            exe.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=ctx)


def test_ground_drive_relay_logs_qos_incompatible_error(tmp_path):
    binary = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/ground_drive_relay'
    domain = 190 + (os.getpid() % 20)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node('test_relay_qos_mismatch', context=ctx)
    exe = SingleThreadedExecutor(context=ctx)
    exe.add_node(node)

    # Deliberately offer BEST_EFFORT to RELIABLE subscriber on /agc/ground/cmd_vel
    bad_pub = node.create_publisher(TwistStamped, '/agc/ground/cmd_vel', sensor_stream_qos())
    _ = bad_pub

    log = tmp_path / 'relay_qos_mismatch.log'
    with log.open('w', encoding='utf-8') as fh:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-p', 'use_sim_time:=false'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(tmp_path)),
            stdout=fh, stderr=subprocess.STDOUT,
        )
        try:
            assert _spin_until(
                exe,
                lambda: '[QOS_INCOMPATIBLE]' in log.read_text(encoding='utf-8', errors='replace')
                and 'policy=RELIABILITY' in log.read_text(encoding='utf-8', errors='replace'),
                timeout_s=5.0,
            ), f'expected [QOS_INCOMPATIBLE] policy=RELIABILITY in log:\n{log.read_text()}'
        finally:
            _stop_proc(proc)
            exe.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=ctx)


def test_python_qos_event_monitor_detects_incompatible_qos():
    domain = 210 + (os.getpid() % 20)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node('test_py_qos_monitor', context=ctx)
    exe = SingleThreadedExecutor(context=ctx)
    exe.add_node(node)
    try:
        monitor = QosEventMonitor(node)
        topic = f'/test_py_qos_incompat_{os.getpid()}'
        pub = node.create_publisher(
            String, topic, sensor_stream_qos(),
            event_callbacks=monitor.pub_callbacks(topic),
        )
        sub = node.create_subscription(
            String, topic, lambda _m: None, control_cmd_qos(),
            event_callbacks=monitor.sub_callbacks(topic),
        )
        _ = (pub, sub)
        assert _spin_until(exe, lambda: monitor.has_blocking_anomaly, timeout_s=3.0)
        assert monitor.incompatible_qos_count > 0
        assert any(ev.policy_name == 'RELIABILITY' for ev in monitor.recent_anomalies())
    finally:
        exe.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=ctx)
