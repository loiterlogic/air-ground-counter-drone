"""Exercise logger generation isolation with synthetic ROS messages, no simulator."""

import json
import os
import signal
import subprocess
import time

import pytest
import rclpy
import yaml
from agc_msgs.msg import AgcTaskState
from agc_control.qos_profiles import state_latched_qos
from agc_sim.render_fidelity import resolve_fidelity_preset
from rclpy.context import Context
from rclpy.duration import Duration
from std_msgs.msg import Int32, String


@pytest.mark.parametrize('case', ('single', 'second_episode', 'second_reset', 'second_window', 'existing_summary'))
def test_logger_generation_and_immutable_summary(case, tmp_path):
    executable = os.getenv('RUN_LOGGER_EXECUTABLE')
    if not executable:
        pytest.skip('set RUN_LOGGER_EXECUTABLE to the built run_logger target')
    domain = 100 + os.getpid() % 110
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('logger_generation_test', context=context)
    episode = node.create_publisher(Int32, '/agc/task/episode', state_latched_qos())
    reset = node.create_publisher(Int32, '/agc/scenario/reset_epoch', state_latched_qos())
    states = node.create_publisher(AgcTaskState, '/agc/task/state', state_latched_qos())
    gate = node.create_publisher(String, '/agc/perception/target_gate_diag', state_latched_qos())
    gate_evidence = {'schema_version': 1, 'epoch_id': 2, 'enabled': True, 'mode': 'geometry'}
    fidelity = resolve_fidelity_preset('accept_gui', nadir_update_rate_hz='7.123456789012345')
    config = tmp_path / 'logger.yaml'
    config.write_text(yaml.safe_dump({'run_logger': {'ros__parameters': {
        'git_root': str(tmp_path), 'experiments_root': str(tmp_path),
        'campaign': 'mission-eval', 'run_id_override': 'test-episode',
        **{f'fidelity.{key}': value for key, value in fidelity.items()},
    }}}))
    run = tmp_path / 'mission-eval' / 'test-episode'
    summary = run / 'metrics' / 'summary.json'
    log = tmp_path / 'logger.log'
    with log.open('w') as output:
        proc = subprocess.Popen(
            [executable, '--ros-args', '--params-file', str(config)],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain), AGC_EPISODE_RUN='owned-token'),
            stdout=output, stderr=subprocess.STDOUT,
        )
        try:
            def wait_for(predicate):
                deadline = time.monotonic() + 5.0
                while not predicate() and time.monotonic() < deadline and proc.poll() is None:
                    time.sleep(0.01)
                assert predicate(), log.read_text()

            def send_state(state, name):
                states.publish(AgcTaskState(state=state, state_name=name, reason_code='test'))
                assert states.wait_for_all_acked(Duration(seconds=2)), log.read_text()
                # Let the callback consume the depth-one message before sending another state.
                time.sleep(0.10)

            wait_for(lambda: all(pub.get_subscription_count() == 1
                                 for pub in (episode, states, reset, gate)))
            reset.publish(Int32(data=1))  # ordinary startup reset before binding the mission
            assert reset.wait_for_all_acked(Duration(seconds=2))
            reset.publish(Int32(data=2))
            episode.publish(Int32(data=2))
            identity = run / 'config' / 'episode_id.txt'
            wait_for(lambda: identity.exists() and identity.read_text().strip() == '2')
            for payload in (json.dumps(gate_evidence),
                            json.dumps({**gate_evidence, 'epoch_id': 1}),
                            '{"schema_version":1,"epoch_id":2,"enabled":true'):
                gate.publish(String(data=payload))
                assert gate.wait_for_all_acked(Duration(seconds=2))
                time.sleep(0.10)  # Deliver each payload separately with depth-one QoS.
            send_state(AgcTaskState.AIR_SEARCH, 'AIR_SEARCH')
            send_state(AgcTaskState.TRACKING_SUCCESS, 'TRACKING_SUCCESS')
            if case in ('second_episode', 'second_reset'):
                source = episode if case == 'second_episode' else reset
                source.publish(Int32(data=3))
                assert source.wait_for_all_acked(Duration(seconds=2))
                time.sleep(0.10)
            elif case == 'second_window':
                send_state(AgcTaskState.AIR_SEARCH, 'AIR_SEARCH')
            elif case == 'existing_summary':
                summary.write_text('original immutable bytes')
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            node.destroy_node()
            rclpy.shutdown(context=context)

    assert proc.returncode == 0, log.read_text()
    assert identity.read_text().strip() == '2'
    if case in ('second_episode', 'second_reset', 'second_window'):
        assert not summary.exists()
        assert 'refusing a mixed summary' in log.read_text()
    elif case == 'existing_summary':
        assert summary.read_text() == 'original immutable bytes'
    else:
        data = json.loads(summary.read_text())
        assert data['fidelity'] == fidelity
        assert data['launch_instance_id'] == 'owned-token'
        assert data['episode_id'] == 2
        assert data['target_gate'] == gate_evidence
        assert data['terminal_state_latched'] and data['terminal_state'] == 'TRACKING_SUCCESS'
        assert not summary.with_suffix('.json.tmp').exists()
