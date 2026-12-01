"""End-to-end simulation-clock resilience tests for ground_drive_relay and ground_safety_filter.

Verifies:
1. A lockstep pause leaves simulation-time checks intact; backward /clock jumps discard
   old state and allow fresh post-reset commands.
2. Realtime loss of clock, odom or command progress publishes zero within 0.5 seconds
   and requires fresh input to drive again.
"""

from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import rclpy
from agc_control.qos_profiles import control_cmd_qos, state_latched_qos
from agc_msgs.msg import (
    AgcTaskState, GroundGoalStatus, GroundMapSnapshot, GroundNavigationMap,
    GroundOdomState, GroundSafetyStatus, MapSourceStatus,
)
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Int32


def _clock_msg(sim_ms: int) -> Clock:
    msg = Clock()
    msg.clock.sec = int(sim_ms // 1000)
    msg.clock.nanosec = int((sim_ms % 1000) * 1_000_000)
    return msg


def _stop_proc(proc: subprocess.Popen) -> None:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def test_ground_drive_relay_survives_pause_and_backward_clock_jump(tmp_path):
    binary = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/ground_drive_relay'
    domain = 130 + (os.getpid() % 30)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node('test_relay_clock_resilience', context=ctx)
    exe = SingleThreadedExecutor(context=ctx)
    exe.add_node(node)

    clock_pub = node.create_publisher(Clock, '/clock', 10)
    cmd_pub = node.create_publisher(TwistStamped, '/agc/ground/cmd_vel', 10)
    out_cmds: list[Twist] = []
    node.create_subscription(Twist, '/model/agc_car/cmd_vel', out_cmds.append, 10)

    log = tmp_path / 'relay.log'
    with log.open('w', encoding='utf-8') as fh:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-p', 'use_sim_time:=true', '-p', 'watchdog_s:=0.3'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
            stdout=fh, stderr=subprocess.STDOUT,
        )
        try:
            def step_clock(sim_ms: int, spins: int = 4):
                clock_pub.publish(_clock_msg(sim_ms))
                for _ in range(spins):
                    exe.spin_once(timeout_sec=0.01)

            def send_cmd(sim_ms: int, vx: float):
                msg = TwistStamped()
                msg.header.stamp = _clock_msg(sim_ms).clock
                msg.header.frame_id = 'car/base_link'
                msg.twist.linear.x = vx
                cmd_pub.publish(msg)

            # Wait for discovery and sync sim time at 10.0s.
            deadline = time.monotonic() + 6.0
            sim_ms = 10_000
            while time.monotonic() < deadline:
                sim_ms += 50
                step_clock(sim_ms, spins=2)
                send_cmd(sim_ms, 0.8)
                if out_cmds and abs(out_cmds[-1].linear.x - 0.8) < 1e-3:
                    break
            assert out_cmds and abs(out_cmds[-1].linear.x - 0.8) < 1e-3, log.read_text()

            # Simulate a 0.6s wall-clock pause (> 0.3s watchdog_s) with only 0.05s sim advance.
            time.sleep(0.6)
            before_resume = len(out_cmds)
            for delta in (50, 100):
                step_clock(sim_ms + delta, spins=4)
            assert len(out_cmds) > before_resume, log.read_text()
            assert abs(out_cmds[-1].linear.x - 0.8) < 1e-3, (
                f'spurious zero after pause: {out_cmds[-1].linear.x}')

            # The relay must immediately forward the execution-port stop, even with no new clock.
            before_zero = len(out_cmds)
            send_cmd(sim_ms + 100, 0.0)
            until = time.monotonic() + 0.5
            while len(out_cmds) == before_zero and time.monotonic() < until:
                exe.spin_once(timeout_sec=0.01)
            assert len(out_cmds) > before_zero and out_cmds[-1].linear.x == 0.0

            # Simulate world reset: backward /clock jump from >10s back to 0.5s.
            # Timer must not hang, stale pre-reset command must zero, and new 0.55s command
            # must NOT be rejected as replay by stale max_stamp_.
            step_clock(500, spins=4)
            after_jump = len(out_cmds)
            for t_ms in (550, 600, 650):
                step_clock(t_ms, spins=4)
            assert len(out_cmds) > after_jump, 'relay timer hung after backward clock jump'
            assert abs(out_cmds[-1].linear.x) < 1e-6, (
                f'stale pre-reset command leaked after jump: {out_cmds[-1].linear.x}')

            deadline = time.monotonic() + 3.0
            t_ms = 700
            while time.monotonic() < deadline:
                t_ms += 50
                step_clock(t_ms, spins=3)
                send_cmd(t_ms, 0.6)
                if out_cmds and abs(out_cmds[-1].linear.x - 0.6) < 1e-3:
                    break
            assert abs(out_cmds[-1].linear.x - 0.6) < 1e-3, (
                f'post-reset command rejected or timer stalled; last={out_cmds[-1].linear.x}\n'
                + log.read_text())
        finally:
            _stop_proc(proc)
            exe.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=ctx)


@pytest.mark.parametrize('fault', [None, 'clock', 'odom', 'command', 'old_epoch'])
def test_ground_safety_filter_clock_and_input_liveness(tmp_path, fault):
    binary = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/ground_safety_filter'
    domain = 160 + (os.getpid() % 30)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node('test_safety_clock_resilience', context=ctx)
    exe = SingleThreadedExecutor(context=ctx)
    exe.add_node(node)

    latched = state_latched_qos()
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    cmd_pub = node.create_publisher(TwistStamped, '/agc/ground/cmd_vel_raw', control_cmd_qos())
    map_pub = node.create_publisher(GroundNavigationMap, '/agc/map/navigation', latched)
    goal_info_pub = node.create_publisher(GroundGoalStatus, '/agc/ground/goal_info', latched)
    odom_pub = node.create_publisher(GroundOdomState, '/agc/ground/odom_state', control_cmd_qos())
    epoch_pub = node.create_publisher(Int32, '/agc/scenario/reset_epoch', latched)
    epoch_pub.publish(Int32(data=1))
    state_pub = node.create_publisher(AgcTaskState, '/agc/task/state', latched)

    statuses: list[dict] = []
    outputs: list[tuple[float, float]] = []
    node.create_subscription(
        TwistStamped, '/agc/ground/cmd_vel',
        lambda m: outputs.append((m.twist.linear.x, m.twist.angular.z)), control_cmd_qos())
    node.create_subscription(
        GroundSafetyStatus, '/agc/ground/safety_status',
        lambda m: statuses.append({'state': m.state, 'reason': m.reason}), latched)

    def publish_all(sim_ms: int, vx: float = 0.5, map_valid: bool = True, omit=(), *,
                    epoch: int = 1, odom_epoch: int | None = None, odom_x: float = 0.0):
        stamp = _clock_msg(sim_ms).clock
        clock_pub.publish(_clock_msg(sim_ms))

        grid = OccupancyGrid()
        grid.header.stamp = stamp
        grid.header.frame_id = 'agc_world'
        grid.info.width = 20
        grid.info.height = 20
        grid.info.resolution = 0.5
        grid.info.origin.position.x = -5.0
        grid.info.origin.position.y = -5.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 400

        src = MapSourceStatus()
        src.header.stamp = stamp
        src.header.frame_id = 'agc_world'
        src.mode = MapSourceStatus.FULL
        src.cam_valid = True
        src.lidar_valid = True
        src.cam_age_s = 0.0
        src.lidar_age_s = 0.0
        map_pub.publish(GroundNavigationMap(
            schema_version=GroundNavigationMap.VERSION, epoch_id=epoch, valid=map_valid,
            risk=GroundMapSnapshot(map=grid), sources=src,
            camera_max_age_s=1.0, lidar_max_age_s=0.5))
        goal = GroundGoalStatus(schema_version=GroundGoalStatus.VERSION, epoch_id=epoch, valid=True)
        goal.header.stamp = stamp
        goal_info_pub.publish(goal)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'agc_world'
        odom.child_frame_id = 'car/base_link'
        odom.pose.pose.position.x = odom_x
        odom.pose.pose.orientation.w = 1.0
        if 'odom' not in omit:
            odom_pub.publish(GroundOdomState(
                schema_version=GroundOdomState.VERSION, valid=True, odom=odom,
                epoch_id=epoch if odom_epoch is None else odom_epoch))

        st = AgcTaskState()
        st.header.stamp = stamp
        st.state = AgcTaskState.GROUND_APPROACH
        state_pub.publish(st)

        cmd = TwistStamped()
        cmd.header.stamp = stamp
        cmd.header.frame_id = 'car/base_link'
        cmd.twist.linear.x = vx
        if 'command' not in omit:
            cmd_pub.publish(cmd)

    log = tmp_path / 'safety.log'
    trace = tmp_path / 'safety-trace.jsonl'
    step_mode = 'lockstep_sync' if fault in (None, 'old_epoch') else 'realtime'
    with log.open('w', encoding='utf-8') as fh:
        proc = subprocess.Popen(
            [str(binary), '--ros-args', '-p', 'use_sim_time:=true',
             '-p', 't_cmd_timeout:=0.4', '-p', 'rate_hz:=20.0', '-p', f'trace_path:={trace}',
             '-p', f'step_mode:={step_mode}'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
            stdout=fh, stderr=subprocess.STDOUT,
        )
        try:
            sim_ms = 10_000
            deadline = time.monotonic() + 6.0
            while time.monotonic() < deadline:
                sim_ms += 50
                publish_all(sim_ms, 0.5)
                for _ in range(3):
                    exe.spin_once(timeout_sec=0.01)
                if outputs and outputs[-1][0] > 0 and statuses and statuses[-1]['state'] == 'PASS':
                    break
            assert statuses and statuses[-1].get('state') == 'PASS', (
                f'never reached PASS: {statuses[-3:]}\n' + log.read_text())

            if fault == 'old_epoch':
                epoch_pub.publish(Int32(data=2))
                # Settle the epoch callback without advancing the lockstep timer.
                for _ in range(6):
                    exe.spin_once(timeout_sec=0.01)
                after_reset = len(outputs)
                for _ in range(12):
                    sim_ms += 50
                    publish_all(sim_ms, epoch=2, odom_epoch=1)
                    for _ in range(3):
                        exe.spin_once(timeout_sec=0.01)
                assert outputs[after_reset:], log.read_text()
                assert all(v == (0.0, 0.0) for v in outputs[after_reset:]), log.read_text()

                for _ in range(20):
                    sim_ms += 50
                    publish_all(sim_ms, epoch=2)
                    for _ in range(3):
                        exe.spin_once(timeout_sec=0.01)
                    if outputs[-1][0] > 0.0 and statuses[-1]['state'] == 'PASS':
                        break
                assert outputs[-1][0] > 0.0 and statuses[-1]['state'] == 'PASS', log.read_text()

                # A late pose outside the map cannot replace the still-fresh current pose.
                after_recovery = len(outputs)
                for _ in range(4):
                    sim_ms += 50
                    publish_all(sim_ms, epoch=2, odom_epoch=1, odom_x=100.0)
                    for _ in range(3):
                        exe.spin_once(timeout_sec=0.01)
                assert outputs[after_recovery:], log.read_text()
                assert all(v > 0.0 for v, _ in outputs[after_recovery:]), log.read_text()
                return

            if fault is not None:
                assert outputs and outputs[-1][0] > 0, log.read_text()
                reason = f'{fault}_progress_timeout'
                n_out, n_status = len(outputs), len(statuses)
                start = time.monotonic()
                while time.monotonic() - start < 0.5:
                    if fault != 'clock':
                        sim_ms += 10
                        publish_all(sim_ms, omit=(fault,))
                    exe.spin_once(timeout_sec=0.012)
                    if (any(status['reason'] == reason for status in statuses[n_status:])
                            and (0.0, 0.0) in outputs[n_out:]):
                        break
                elapsed = time.monotonic() - start
                assert any(status['reason'] == reason for status in statuses[n_status:]), (
                    elapsed, statuses[n_status:], log.read_text())
                assert (0.0, 0.0) in outputs[n_out:], (elapsed, outputs[n_out:])
                assert elapsed <= 0.5, elapsed

                # A running ROS timer must not add a second stream of fault-zero commands.
                if fault == 'odom':
                    during_fault = len(outputs)
                    start = time.monotonic()
                    next_tick = start
                    while time.monotonic() - start < 1.0:
                        if time.monotonic() >= next_tick:
                            sim_ms += 10
                            publish_all(sim_ms, omit=('odom',))
                            next_tick += 0.01
                        exe.spin_once(timeout_sec=0.001)
                    stopped = outputs[during_fault:]
                    assert 14 <= len(stopped) <= 25, (len(stopped), log.read_text())
                    assert all(v == (0.0, 0.0) for v in stopped)

                # Clock alone must not replay the prior nonzero command (including clock resume).
                after_stop = len(outputs)
                for _ in range(8):
                    sim_ms += 50
                    clock_pub.publish(_clock_msg(sim_ms))
                    exe.spin_once(timeout_sec=0.015)
                assert outputs[after_stop:] and all(v == (0.0, 0.0) for v in outputs[after_stop:])
                for _ in range(40):
                    sim_ms += 50
                    publish_all(sim_ms)
                    for _ in range(6):
                        exe.spin_once(timeout_sec=0.006)
                    if outputs[-1][0] > 0.0:
                        break
                assert outputs[-1][0] > 0.0, (statuses[-8:], log.read_text())
                return

            # Pause wall clock for 0.7s (> t_cmd_timeout=0.4s) with only 0.05s sim time advance.
            time.sleep(0.7)
            before_pause_tick = len(statuses)
            clock_pub.publish(_clock_msg(sim_ms + 50))
            for _ in range(6):
                exe.spin_once(timeout_sec=0.01)
            clock_pub.publish(_clock_msg(sim_ms + 100))
            for _ in range(6):
                exe.spin_once(timeout_sec=0.01)
            assert len(statuses) > before_pause_tick, log.read_text()
            assert statuses[-1].get('state') == 'PASS', (
                f'spurious timeout after pause: {statuses[-1]}')

            # Backward /clock jump (world reset -> 1.0s): timer must keep ticking and recover PASS.
            clock_pub.publish(_clock_msg(1_000))
            for _ in range(4):
                exe.spin_once(timeout_sec=0.01)
            after_jump = len(statuses)
            t_ms = 1_000
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                t_ms += 50
                publish_all(t_ms, 0.4)
                for _ in range(3):
                    exe.spin_once(timeout_sec=0.01)
                if len(statuses) > after_jump and statuses[-1].get('state') == 'PASS':
                    break
            assert len(statuses) > after_jump and statuses[-1].get('state') == 'PASS', (
                f'failed to recover PASS after backward jump: {statuses[-3:]}\n' + log.read_text())

            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and statuses[-1]['state'] != 'MAP_INVALID':
                t_ms += 50
                publish_all(t_ms, map_valid=False)
                for _ in range(3):
                    exe.spin_once(timeout_sec=0.01)
            assert statuses[-1]['state'] == 'MAP_INVALID', statuses[-3:]
        finally:
            _stop_proc(proc)
            exe.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=ctx)
    replay = subprocess.run(
        [str(binary.with_name('safety_replay')), str(trace)],
        capture_output=True, text=True, timeout=10)
    assert replay.returncode == 0, replay.stdout + replay.stderr
