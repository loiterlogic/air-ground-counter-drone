"""端到端测试 `/agc/task/run_mission` Action 编排、分阶段反馈、即时取消与 Trigger 兼容。"""

from __future__ import annotations

import os
import signal
import subprocess
import time

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from agc_msgs.action import RunMission
from agc_msgs.msg import AgcTaskState, GroundOdomState, TargetTrack, TargetTrackArray
from agc_msgs.srv import ResetScene
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger


class _MissionHarness:
    def __init__(self, executable: str, tmp_path, *, air_present: bool = True):
        self.domain = 80 + (os.getpid() % 18)
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain)
        self.node = rclpy.create_node('run_mission_action_test', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

        from agc_control.qos_profiles import control_cmd_qos, sensor_stream_qos, state_latched_qos
        latched = state_latched_qos()
        self.clock_pub = self.node.create_publisher(Clock, '/clock', 10)
        self.odom_pub = self.node.create_publisher(
            GroundOdomState, '/agc/ground/odom_state', control_cmd_qos())
        self.cmd_pub = self.node.create_publisher(TwistStamped, '/agc/ground/cmd_vel', control_cmd_qos())
        self.air_odom_pub = self.node.create_publisher(
            Odometry, '/agc/air/odom', sensor_stream_qos())
        self.air_active_pub = self.node.create_publisher(String, '/agc/air/active_controller', latched)
        self.hover_ready_pub = self.node.create_publisher(Int32, '/agc/air/hover_ready_epoch', latched)
        self.air_controller = 'takeoff_controller'
        self.hover_epoch_offset = 0
        self.target_pub = self.node.create_publisher(
            TargetTrackArray, '/agc/test/action_targets', control_cmd_qos())
        self.epoch_pub = self.node.create_publisher(Int32, '/agc/scenario/reset_epoch', latched)

        self.states: list[AgcTaskState] = []
        self.node.create_subscription(AgcTaskState, '/agc/task/state', self.states.append, latched)

        self.epoch = 0
        self.phase_reset_calls = 0
        self.release_calls = 0

        def on_reset(req, resp):
            self.epoch += 1
            self.epoch_pub.publish(Int32(data=self.epoch))
            resp.request_id = req.request_id
            resp.success = True
            resp.committed_epoch = self.epoch
            resp.committed_at.sec, resp.committed_at.nanosec = divmod(self.sim_ns, 1_000_000_000)
            resp.message = 'reset_ok'
            return resp

        def on_phase_reset(_req, resp):
            self.phase_reset_calls += 1
            resp.success = True
            resp.message = 'phase_ok'
            return resp

        def on_release(_req, resp):
            self.release_calls += 1
            resp.success = True
            resp.message = 'release_ok'
            return resp

        self.node.create_service(ResetScene, '/agc/scenario/reset_transaction', on_reset)
        self.node.create_service(Trigger, '/agc/air/reset_phase', on_phase_reset)
        self.node.create_service(Trigger, '/agc/air/release_control', on_release)

        self.start_cli = self.node.create_client(Trigger, '/agc/task/start')
        self.abort_cli = self.node.create_client(Trigger, '/agc/task/abort')
        self.action_cli = ActionClient(self.node, RunMission, '/agc/task/run_mission')

        self.air_z = 0.0
        self.publish_target = False
        self.sim_ns = 10_000_000_000

        self.log_path = tmp_path / 'task_manager_action.log'
        self._log_fh = self.log_path.open('w', encoding='utf-8')
        self.proc = subprocess.Popen(
            [
                executable, '--ros-args',
                '-p', 'use_sim_time:=true',
                '-p', f'air_present:={"true" if air_present else "false"}',
                '-p', 'scenario_ready_topic:=""',
                '-p', 'target_topic:=/agc/test/action_targets',
                '-p', 'd_track_m:=3.0',
                '-p', 't_dwell_s:=0.4',
                '-p', 'fsm_hz:=20.0',
                '-p', 'air_hover_climb_m:=2.3',
                '-p', 'air_hover_timeout_s:=30.0',
            ],
            env=dict(os.environ, ROS_DOMAIN_ID=str(self.domain)),
            stdout=self._log_fh,
            stderr=subprocess.STDOUT,
        )

    def pump(self, *, dt_ns: int = 25_000_000):
        self.sim_ns += dt_ns
        clk = Clock()
        clk.clock.sec = int(self.sim_ns // 1_000_000_000)
        clk.clock.nanosec = int(self.sim_ns % 1_000_000_000)
        self.clock_pub.publish(clk)
        od = Odometry(child_frame_id='car/base_link')
        od.header.frame_id = 'agc_world'
        od.header.stamp = clk.clock
        od.pose.pose.position.x = 0.0
        od.pose.pose.position.y = 0.0
        self.odom_pub.publish(GroundOdomState(schema_version=GroundOdomState.VERSION,
                                              epoch_id=self.epoch, valid=True, odom=od))

        cmd = TwistStamped()
        cmd.header.stamp = clk.clock
        self.cmd_pub.publish(cmd)

        air = Odometry()
        air.header.stamp = clk.clock
        air.pose.pose.position.z = float(self.air_z)
        self.air_odom_pub.publish(air)
        self.air_active_pub.publish(String(data=self.air_controller))
        self.hover_ready_pub.publish(Int32(data=self.epoch + self.hover_epoch_offset))

        if self.publish_target:
            arr = TargetTrackArray()
            arr.header.stamp = clk.clock
            tr = TargetTrack()
            tr.header.stamp = clk.clock
            tr.target_id = 'target_uav'
            tr.pose.pose.position.x = 1.0
            tr.pose.pose.position.y = 0.0
            tr.confidence = 0.95
            arr.tracks.append(tr)
            self.target_pub.publish(arr)

        self.executor.spin_once(timeout_sec=0.01)

    def wait_ready(self, timeout_s: float = 8.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            assert self.proc.poll() is None, self.log_text()
            if (self.start_cli.service_is_ready()
                    and self.abort_cli.service_is_ready()
                    and self.action_cli.server_is_ready()
                    and self.states):
                return
            self.pump()
        raise AssertionError('task_manager 未在时限内就绪:\n' + self.log_text())

    def log_text(self) -> str:
        self._log_fh.flush()
        return self.log_path.read_text(encoding='utf-8', errors='replace')

    def close(self) -> tuple[int, str]:
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
        try:
            rc = self.proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            rc = self.proc.wait(timeout=2.0)
        self._log_fh.close()
        self.action_cli.destroy()
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        return rc, self.log_path.read_text(encoding='utf-8', errors='replace')


def test_run_mission_staged_feedback_cancel_and_complete(tmp_path):
    executable = os.getenv('TASK_MANAGER_EXECUTABLE')
    if not executable:
        pytest.skip('run through the agc_task CMake test target')

    h = _MissionHarness(executable, tmp_path, air_present=True)
    try:
        h.wait_ready()

        # 1) 在 WAITING_AIR_HOVER 阶段立即取消：不得置 INFRA_FAILURE，且 <1s 返回 CANCELED
        fb_phases_1: list[int] = []
        send_fut = h.action_cli.send_goal_async(
            RunMission.Goal(start_only=False),
            feedback_callback=lambda msg: fb_phases_1.append(msg.feedback.phase),
        )
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not send_fut.done():
            h.pump()
        assert send_fut.done(), h.log_text()
        gh1 = send_fut.result()
        assert gh1.accepted

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and RunMission.Feedback.PHASE_WAITING_AIR_HOVER not in fb_phases_1:
            h.pump()
        assert RunMission.Feedback.PHASE_WAITING_AIR_HOVER in fb_phases_1, fb_phases_1

        # 并发重入：此时再发一个目标必须立即被拒绝
        dup_fut = h.action_cli.send_goal_async(RunMission.Goal(start_only=False))
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not dup_fut.done():
            h.pump()
        assert dup_fut.done() and not dup_fut.result().accepted

        # 即时取消
        t_cancel = time.monotonic()
        cancel_fut = gh1.cancel_goal_async()
        res_fut = gh1.get_result_async()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not (cancel_fut.done() and res_fut.done()):
            h.pump()
        assert cancel_fut.done() and res_fut.done(), h.log_text()
        assert time.monotonic() - t_cancel < 1.5
        wrapped1 = res_fut.result()
        assert wrapped1.status == GoalStatus.STATUS_CANCELED
        assert wrapped1.result.final_state == AgcTaskState.IDLE

        # 2) 完整执行第二回合：爬升达标 → release_control → AIR_SEARCH → TRACKING_SUCCESS
        fb_phases_2: list[int] = []
        h.air_z = 2.6
        h.air_controller = 'takeoff_controller'
        h.hover_epoch_offset = -1
        h.publish_target = True
        send_fut2 = h.action_cli.send_goal_async(
            RunMission.Goal(start_only=False),
            feedback_callback=lambda msg: fb_phases_2.append(msg.feedback.phase),
        )
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not send_fut2.done():
            h.pump()
        assert send_fut2.done(), h.log_text()
        gh2 = send_fut2.result()
        assert gh2.accepted
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline and RunMission.Feedback.PHASE_WAITING_AIR_HOVER not in fb_phases_2:
            h.pump()
        assert RunMission.Feedback.PHASE_WAITING_AIR_HOVER in fb_phases_2, h.log_text()
        assert h.release_calls == 0, 'sufficient altitude with prior-epoch hover cannot release'
        h.hover_epoch_offset = 0

        res_fut2 = gh2.get_result_async()
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline and not res_fut2.done():
            h.pump()
        assert res_fut2.done(), h.log_text()
        wrapped2 = res_fut2.result()
        assert wrapped2.status == GoalStatus.STATUS_SUCCEEDED
        assert wrapped2.result.success is True
        assert wrapped2.result.final_state == AgcTaskState.TRACKING_SUCCESS
        assert RunMission.Feedback.PHASE_ACTIVE in fb_phases_2
        assert h.release_calls >= 1

        # 3) 验证 /agc/task/abort 可即时取消进行中的 /agc/task/start（不阻塞 30s）
        h.air_z = -1.0
        h.publish_target = False
        for _ in range(10):
            h.pump()
        h.air_z = 1.6  # would pass climb threshold if the airborne drop lowered the ground datum
        start_fut = h.start_cli.call_async(Trigger.Request())
        # 等待事务进入 WAITING_AIR_HOVER（已执行过 phase_reset）
        prev_phase_calls = h.phase_reset_calls
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and h.phase_reset_calls == prev_phase_calls:
            h.pump()
        assert h.phase_reset_calls > prev_phase_calls
        previously_released = h.release_calls
        wait_hover_until = time.monotonic() + 0.3
        while time.monotonic() < wait_hover_until:
            h.pump(dt_ns=1_000_000)
        assert h.release_calls == previously_released
        assert not start_fut.done()

        t_abort = time.monotonic()
        abort_fut = h.abort_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not (abort_fut.done() and start_fut.done()):
            h.pump()
        assert abort_fut.done() and start_fut.done(), h.log_text()
        assert time.monotonic() - t_abort < 1.5
        assert abort_fut.result().success is True
        assert start_fut.result().success is False
        assert 'cancelled_by_abort' in start_fut.result().message

        # 4) 验证 ACTIVE 阶段取消 Action：进入 ABORTED 且返回 STATUS_CANCELED
        h.air_z = 2.6
        h.publish_target = False
        # 让上一回合目标观测彻底超龄（> target_max_age_s=0.5s），确保新回合停留在 AIR_SEARCH
        for _ in range(25):
            h.pump()
        send_fut3 = h.action_cli.send_goal_async(RunMission.Goal(start_only=False))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not send_fut3.done():
            h.pump()
        assert send_fut3.done(), h.log_text()
        gh3 = send_fut3.result()
        assert gh3.accepted

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not (
                h.states and h.states[-1].state == AgcTaskState.AIR_SEARCH):
            h.pump()
        assert h.states and h.states[-1].state == AgcTaskState.AIR_SEARCH

        cancel_fut3 = gh3.cancel_goal_async()
        res_fut3 = gh3.get_result_async()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not (cancel_fut3.done() and res_fut3.done()):
            h.pump()
        assert cancel_fut3.done() and res_fut3.done(), h.log_text()
        wrapped3 = res_fut3.result()
        assert wrapped3.status == GoalStatus.STATUS_CANCELED
        assert wrapped3.result.final_state == AgcTaskState.ABORTED

        # 5) 验证 start_only=True：进入 AIR_SEARCH 后立即 SUCCEEDED
        send_fut4 = h.action_cli.send_goal_async(RunMission.Goal(start_only=True))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not send_fut4.done():
            h.pump()
        assert send_fut4.done(), h.log_text()
        gh4 = send_fut4.result()
        assert gh4.accepted

        res_fut4 = gh4.get_result_async()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not res_fut4.done():
            h.pump()
        assert res_fut4.done(), h.log_text()
        wrapped4 = res_fut4.result()
        assert wrapped4.status == GoalStatus.STATUS_SUCCEEDED
        assert wrapped4.result.success is True
        assert wrapped4.result.final_state == AgcTaskState.AIR_SEARCH

        # 清理活跃态
        abort_fut4 = h.abort_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not abort_fut4.done():
            h.pump()
        assert abort_fut4.done() and abort_fut4.result().success
    finally:
        rc, log_text = h.close()

    assert 'ThreadSanitizer: data race' not in log_text, log_text
    assert 'AddressSanitizer:' not in log_text, log_text
    assert 'runtime error:' not in log_text, log_text
    assert rc in (0, -signal.SIGINT), f'task_manager exited abnormally (rc={rc}):\n{log_text}'
