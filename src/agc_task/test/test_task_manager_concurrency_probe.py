"""P0-4 / #1-1 并发压测探针：对 `task_manager` 施加高频跨回调组并发读写。

目标（对齐 AGENTS.md DoD-1 红→绿闭环）：
- 常规构建与 `asan-ubsan` 下：验证高频并发输入 + start/abort 事务不崩溃、不泄漏、正常退出；
- `tsan` 下：在 Phase 1 `#1-1` 重构前稳定复现 `task_manager` 的 `MultiThreadedExecutor`
  无锁共享成员数据竞争（报红），待 `#1-1` 切换为单线程 Actor 或严格锁隔离后转绿验收。
"""

from __future__ import annotations

import os
import signal
import subprocess
import time

import pytest
import rclpy
from agc_msgs.msg import AgcTaskState, GroundOdomState, TargetTrack, TargetTrackArray
from agc_msgs.srv import ResetScene
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger


def test_task_manager_concurrent_callbacks_and_transactions_clean(tmp_path):
    executable = os.getenv('TASK_MANAGER_EXECUTABLE')
    if not executable:
        pytest.skip('run through the agc_task CMake test target')

    domain = 75 + (os.getpid() % 20)
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('task_manager_concurrency_probe', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)

    from agc_control.qos_profiles import control_cmd_qos, state_latched_qos
    latched = state_latched_qos()
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    odom_pub = node.create_publisher(GroundOdomState, '/agc/ground/odom_state', control_cmd_qos())
    cmd_pub = node.create_publisher(TwistStamped, '/agc/ground/cmd_vel', control_cmd_qos())
    probe_target_topic = '/agc/test/probe_targets'
    target_pub = node.create_publisher(TargetTrackArray, probe_target_topic, control_cmd_qos())
    air_active_pub = node.create_publisher(String, '/agc/air/active_controller', latched)
    epoch_pub = node.create_publisher(Int32, '/agc/scenario/reset_epoch', latched)

    states: list[AgcTaskState] = []
    node.create_subscription(AgcTaskState, '/agc/task/state', states.append, latched)

    epoch_counter = [0]

    def on_reset(req, resp):
        epoch_counter[0] += 1
        epoch_pub.publish(Int32(data=epoch_counter[0]))
        resp.request_id = req.request_id
        resp.success = True
        resp.committed_epoch = epoch_counter[0]
        resp.committed_at.sec, resp.committed_at.nanosec = divmod(sim_ns, 1_000_000_000)
        resp.message = 'probe_reset_ok'
        return resp

    node.create_service(ResetScene, '/agc/scenario/reset_transaction', on_reset)
    start_cli = node.create_client(Trigger, '/agc/task/start')
    abort_cli = node.create_client(Trigger, '/agc/task/abort')

    log_path = tmp_path / 'task_manager_tsan_probe.log'
    with log_path.open('w', encoding='utf-8') as out_fh:
        proc = subprocess.Popen(
            [
                executable, '--ros-args',
                '-p', 'use_sim_time:=true',
                '-p', 'air_present:=false',
                '-p', 'scenario_ready_topic:=""',
                '-p', 'target_topic:=' + probe_target_topic,
            ],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
            stdout=out_fh,
            stderr=subprocess.STDOUT,
        )
        try:
            sim_ns = 10_000_000_000
            step_idx = 0

            def pump_once():
                nonlocal sim_ns, step_idx
                step_idx += 1
                sim_ns += 20_000_000  # +20 ms 仿真步进
                sec = sim_ns // 1_000_000_000
                nsec = sim_ns % 1_000_000_000

                clk = Clock()
                clk.clock.sec = int(sec)
                clk.clock.nanosec = int(nsec)
                clock_pub.publish(clk)
                od = Odometry(child_frame_id='car/base_link')
                od.header.frame_id = 'agc_world'
                od.header.stamp = clk.clock
                od.pose.pose.position.x = 1.0 + 0.01 * (step_idx % 50)
                od.pose.pose.position.y = -2.0 + 0.01 * (step_idx % 50)
                odom_pub.publish(GroundOdomState(schema_version=GroundOdomState.VERSION,
                                                 epoch_id=epoch_counter[0], valid=True, odom=od))

                cmd = TwistStamped()
                cmd.header.stamp = clk.clock
                cmd.twist.linear.x = 0.5
                cmd_pub.publish(cmd)

                arr = TargetTrackArray()
                arr.header.stamp = clk.clock
                tr = TargetTrack()
                tr.header.stamp = clk.clock
                tr.target_id = 'tgt_%d' % (step_idx % 4)
                tr.pose.pose.position.x = 10.0 + 0.02 * (step_idx % 30)
                tr.pose.pose.position.y = 4.0
                tr.confidence = 0.95
                arr.tracks.append(tr)
                target_pub.publish(arr)

                if step_idx % 5 == 0:
                    air_active_pub.publish(String(data='tracker_%d' % (step_idx % 2)))
                executor.spin_once(timeout_sec=0.01)

            # 1. 等待服务与 /clock 就绪
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline and not (
                start_cli.service_is_ready() and abort_cli.service_is_ready() and states
            ):
                assert proc.poll() is None, log_path.read_text(encoding='utf-8', errors='replace')
                pump_once()

            assert start_cli.service_is_ready() and abort_cli.service_is_ready(), (
                log_path.read_text(encoding='utf-8', errors='replace')
            )

            # 2. 连续两轮 start → 并发高频推流 → abort 事务压测
            for _cycle in range(2):
                fut_start = start_cli.call_async(Trigger.Request())
                t_end = time.monotonic() + 5.0
                while time.monotonic() < t_end and not fut_start.done():
                    assert proc.poll() is None, log_path.read_text(encoding='utf-8', errors='replace')
                    pump_once()
                assert fut_start.done(), log_path.read_text(encoding='utf-8', errors='replace')
                assert fut_start.result().success, fut_start.result().message

                # ACTIVE 态下持续高速并发写订阅字段 + 触发 FSM/pilot/goal/state 定时器读
                burst_end = time.monotonic() + 0.8
                while time.monotonic() < burst_end:
                    assert proc.poll() is None, log_path.read_text(encoding='utf-8', errors='replace')
                    pump_once()

                fut_abort = abort_cli.call_async(Trigger.Request())
                t_end = time.monotonic() + 4.0
                while time.monotonic() < t_end and not fut_abort.done():
                    assert proc.poll() is None, log_path.read_text(encoding='utf-8', errors='replace')
                    pump_once()
                assert fut_abort.done(), log_path.read_text(encoding='utf-8', errors='replace')
                assert fut_abort.result().success, fut_abort.result().message
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                rc = proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                rc = proc.wait(timeout=2.0)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)

    log_text = log_path.read_text(encoding='utf-8', errors='replace')
    assert 'ThreadSanitizer: data race' not in log_text, log_text
    assert 'AddressSanitizer:' not in log_text, log_text
    assert 'runtime error:' not in log_text, log_text
    assert rc in (0, -signal.SIGINT), f'task_manager exited abnormally (rc={rc}):\n{log_text}'
