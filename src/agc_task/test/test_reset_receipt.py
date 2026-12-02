"""Exercise duplicate reset requests against the real scenario_reset service."""

import os
import signal
import subprocess
import time

import pytest
import rclpy
from agc_msgs.msg import SceneResetCommit
from agc_msgs.srv import ResetScene
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Bool, Int32
from std_srvs.srv import Trigger


@pytest.mark.parametrize('target_px4_controlled', [False, True])
def test_reset_receipt_retransmits_without_writing_poses(tmp_path, target_px4_controlled):
    executable = os.getenv('SCENARIO_RESET_EXECUTABLE')
    if not executable:
        pytest.skip('run through the agc_task CMake test target')

    from agc_control.qos_profiles import control_cmd_qos, state_latched_qos

    domain = 100 + os.getpid() % 25
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('reset_receipt_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    poses = {name: Pose() for name in ('agc_car', 'target_uav')}
    publishers = {name: node.create_publisher(PoseStamped, f'/agc/gt/{name}', control_cmd_qos())
                  for name in poses}
    writes = []
    epochs = []
    commits = []
    ready = []
    node.create_subscription(Int32, '/agc/scenario/reset_epoch',
                             lambda msg: epochs.append(msg.data), state_latched_qos())
    node.create_subscription(Bool, '/agc/scenario/ready',
                             lambda msg: ready.append(msg.data), state_latched_qos())
    node.create_subscription(SceneResetCommit, '/agc/scenario/reset_commit', commits.append,
                             state_latched_qos())

    def set_pose(request, response):
        writes.append(request.entity.name)
        poses[request.entity.name] = request.pose
        response.success = True
        return response

    node.create_service(SetEntityPose, '/world/agc_world/set_pose', set_pose)
    client = node.create_client(ResetScene, '/agc/scenario/reset_transaction')
    legacy = node.create_client(Trigger, '/agc/scenario/reset')

    log = tmp_path / 'scenario_reset.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [executable, '--ros-args', '-p', 'startup_reset_period_ms:=100',
             '-p', 'stop_exec_max_s:=0.0', '-p', 'readback_max_age_s:=2.0',
             '-p', f'target_px4_controlled:={str(target_px4_controlled).lower()}',
             '-p', 'target_hover_tolerance_m:=0.4', '-p', 'spawn_clearance_min_m:=11.7'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), stdout=output, stderr=subprocess.STDOUT)

        def spin_until(condition):
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline and not condition() and proc.poll() is None:
                for name, publisher in publishers.items():
                    msg = PoseStamped(pose=poses[name])
                    msg.header.frame_id = 'agc_world'
                    msg.header.stamp = node.get_clock().now().to_msg()
                    publisher.publish(msg)
                executor.spin_once(timeout_sec=0.02)
            assert condition(), log.read_text()

        try:
            spin_until(lambda: ready == [True] and epochs == [1] and client.service_is_ready()
                       and legacy.service_is_ready())
            subsequent_writes = ['agc_car'] if target_px4_controlled else ['agc_car', 'target_uav']
            if target_px4_controlled:
                # Replay the 0.36 m horizontal hover drift seen in the second GUI run.
                poses['target_uav'].position.x += 0.36
                poses['target_uav'].position.z = 13.0
            request = ResetScene.Request(request_id='reset-first')
            first = client.call_async(request)
            repeat = client.call_async(request)
            spin_until(lambda: first.done() and repeat.done() and epochs == [1, 2]
                       and len(commits) == 2)
            receipt = first.result()
            assert receipt.success and receipt.request_id == request.request_id
            assert receipt.committed_epoch == 2 and receipt.committed_at.sec > 0
            assert commits[-1].schema_version == SceneResetCommit.VERSION
            assert commits[-1].epoch_id == receipt.committed_epoch
            assert commits[-1].committed_at == receipt.committed_at
            assert repeat.result() == receipt
            assert writes == ['agc_car', 'target_uav'] + subsequent_writes
            if target_px4_controlled:
                assert poses['target_uav'].position.z == 13.0

                spawn_x = poses['target_uav'].position.x
                observed = []
                node.create_subscription(PoseStamped, '/agc/gt/target_uav',
                                         observed.append, control_cmd_qos())
                # A hover can be within tolerance but reduce the actual car/target clearance.
                poses['target_uav'].position.x = spawn_x - 0.72
                spin_until(lambda: observed and observed[-1].pose.position.x == spawn_x - 0.72)
                close = legacy.call_async(Trigger.Request())
                spin_until(close.done)
                assert not close.result().success
                assert 'car_target_clearance' in close.result().message

                # A later episode cannot teleport a PX4 target that has flown away.
                poses['target_uav'].position.x = spawn_x + 2.0
                spin_until(lambda: observed and observed[-1].pose.position.x == spawn_x + 2.0)
                rejected = legacy.call_async(Trigger.Request())
                spin_until(rejected.done)
                assert not rejected.result().success
                assert 'target_not_at_spawn' in rejected.result().message
                assert writes == ['agc_car', 'target_uav'] + subsequent_writes
                assert epochs == [1, 2]
                poses['target_uav'].position.x = spawn_x
                spin_until(lambda: observed[-1].pose.position.x == spawn_x)

            # The compatible service performs a fresh reset; older receipts remain associated
            # with their own commit, even after another reset has advanced the epoch.
            other = legacy.call_async(Trigger.Request())
            spin_until(lambda: other.done() and epochs == [1, 2, 3] and len(commits) == 3)
            assert other.result().success
            repeat = client.call_async(request)
            spin_until(repeat.done)
            assert repeat.result() == receipt
            assert writes == ['agc_car', 'target_uav'] + subsequent_writes * 2
            assert epochs == [1, 2, 3]
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
