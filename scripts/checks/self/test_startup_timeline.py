"""Focused startup evidence tests: no launch, no DDS participant, no simulated world."""
from inspect import signature
from io import BytesIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))
import startup_timeline as st


def open_timeline(tmp_path, backend='full', entities='all'):
    timeline = st.StartupTimeline(tmp_path, tmp_path / 'launch.log', backend, entities)
    timeline.begin('bringup', 90)
    timeline.mark('launch_spawned')
    return timeline


def test_order_is_dependency_order_not_fabricated_receipt_order(tmp_path):
    timeline = open_timeline(tmp_path)
    timeline.clock(3.0)
    timeline.clock(3.0)
    assert timeline.doc['bringup']['milestones'][1]['status'] == 'not_observed'
    timeline.clock(3.1)
    timeline._level('scenario', True)
    timeline.map_valid(False)
    assert timeline.doc['bringup']['milestones'][-1]['status'] == 'not_observed'
    timeline.map_valid(True)
    timeline.mark('entities_ready')
    timeline.mark('px4_target_fmu_ready')
    timeline.mark('px4_own_fmu_ready')
    timeline.end('bringup', 'passed')
    timeline.begin('observation', 10)
    timeline.clock(9.0)
    timeline.end('observation', 'passed')
    doc = json.loads(Path(timeline.save()).read_text())
    assert doc['schema'] == 'startup-timeline-v1'
    marks = doc['bringup']['milestones']
    assert tuple(m['name'] for m in marks) == st.BRINGUP
    assert marks[0]['sim_s'] is None
    assert marks[1]['sim_s'] == 3.1
    assert marks[4]['elapsed_wall_s'] <= marks[3]['elapsed_wall_s']
    assert marks[5]['elapsed_wall_s'] <= marks[2]['elapsed_wall_s']
    assert doc['start_transaction']['outcome'] == 'not_run'
    assert doc['observation']['sim_end_s'] == 9.0 and doc['failure'] is None
    assert not (tmp_path / 'terminal_explanation.txt').exists()


def test_phase_log_joins_request_and_stops_at_first_unpassed_phase(tmp_path, monkeypatch):
    counter = iter(range(100, 1000, 10))
    monkeypatch.setattr(st, 'time', SimpleNamespace(monotonic_ns=lambda: next(counter), time=lambda: 1.0))
    timeline = open_timeline(tmp_path, 'lightweight')
    timeline.end('bringup', 'passed')
    timeline.begin('start_transaction', 6)
    timeline.request(6)
    t0 = timeline.request_mono_ns
    text = '[task_manager-1] [INFO] [task_manager]: startup_phase={} wall_unix_ns=2000000000 mono_ns={} sim_ns=1230000000\n'
    timeline.log.write_text(text.format('ACTIVE', t0 - 1) + text.format('WAIT_SCENARIO_READY', t0 + 1)
                            + text.format('RESETTING', t0 + 2) + text.format('ACTIVE', t0 + 15))
    timeline.end('start_transaction', 'failed', 'reset_indeterminate')
    timeline.before_teardown()
    doc = json.loads(Path(timeline.save()).read_text())
    marks = {m['name']: m for m in doc['start_transaction']['milestones']}
    assert marks['WAIT_SCENARIO_READY']['sim_s'] == pytest.approx(1.23)
    assert marks['ACTIVE']['status'] == 'not_observed'
    assert marks['WAITING_AIR_HOVER']['status'] == 'not_applicable'
    assert doc['failure']['first_unpassed_milestone'] == 'RESETTING'
    assert doc['failure']['timeout_wall_s'] >= 6
    assert 'reset_indeterminate' in (tmp_path / 'terminal_explanation.txt').read_text()


def test_launch_failure_appends_bounded_relevant_logs_without_graph_queries(tmp_path):
    timeline = open_timeline(tmp_path)
    timeline.clock(1.0)
    timeline.clock(2.0)
    timeline.mark('entities_ready')
    timeline.log.write_text(''.join(f'[python3-1] [startup_gate] px4_own_gate: sample {i:02d}\n'
                                    for i in range(35)) + '[python3-2] unrelated renderer noise\n')
    timeline.end('bringup', 'failed', 'readiness timeout', {'air_odom_fresh': False})
    timeline.before_teardown()
    explanation = tmp_path / 'terminal_explanation.txt'
    explanation.write_text('existing terminal explanation\n')
    doc = json.loads(Path(timeline.save()).read_text())
    assert doc['failure']['first_unpassed_milestone'] == 'px4_own_fmu_ready'
    assert doc['failure']['elapsed_wall_s'] >= 0
    assert doc['failure']['timeout_wall_s'] == 90
    text = explanation.read_text()
    assert text.startswith('existing terminal explanation\n')
    assert text.count('px4_own_gate: sample') == 30
    assert 'sample 04' not in text and 'sample 34' in text
    assert 'unrelated renderer noise' not in text


def test_unexpected_child_before_teardown_is_not_confused_with_shutdown(tmp_path):
    timeline = open_timeline(tmp_path)
    timeline.log.write_text('[ERROR] [python3-1]: process has died [pid 1, exit code 1, cmd example]\n')
    timeline.end('bringup', 'passed')
    timeline.before_teardown()
    with timeline.log.open('a') as stream:
        stream.write('[ERROR] [px4-2]: process has died [pid 2, exit code -9, cmd example]\n')
    doc = json.loads(Path(timeline.save()).read_text())
    assert doc['bringup']['outcome'] == 'passed'
    assert doc['failure']['segment'] == 'bringup'
    assert 'python3' in doc['failure']['reason']
    assert 'exit code -9' not in (tmp_path / 'terminal_explanation.txt').read_text()


def test_air_component_load_failure_keeps_specific_startup_reason(tmp_path):
    timeline = open_timeline(tmp_path)
    marker = ('air component load failed: /agc_air_container/_container/load_node: '
              'px4_adapter: response timed out after 15s (execution unknown; not retried)')
    timeline.log.write_text(f'[ERROR] [agc_air.component_loader]: {marker}\n')
    timeline.end('bringup', 'failed', 'launch exited (code=0)')
    timeline.before_teardown()
    with timeline.log.open('a') as stream:
        stream.write('[ERROR] [lifecycle_manager-1]: process has died [pid 9, exit code -6, cmd example]\n')
    doc = json.loads(Path(timeline.save()).read_text())
    assert doc['failure']['segment'] == 'bringup'
    assert doc['failure']['reason'] == marker
    assert 'child_exit' not in doc['failure']


def test_missing_or_unwritable_evidence_degrades(tmp_path, monkeypatch):
    monkeypatch.setenv(st.PATH_ENV, str(tmp_path / 'export' / 'startup.json'))
    timeline = open_timeline(tmp_path, entities='target')
    timeline.end('bringup', 'failed', 'launch failed')
    (tmp_path / 'terminal_explanation.txt').mkdir()
    assert Path(timeline.safe('save', timeline.save)) == tmp_path / 'export' / 'startup.json'
    assert timeline.errors[0]['component'] == 'terminal_explanation'
    doc = timeline.doc
    assert doc['bringup']['milestones'][3]['status'] == 'not_applicable'
    assert all(m['status'] == 'not_applicable' for m in doc['start_transaction']['milestones'])
    timeline.path = tmp_path
    assert timeline.safe('save', timeline.save) is None
    assert timeline.errors[-1]['component'] == 'save'


def test_observation_subscriptions_use_live_px4_and_latched_booleans(tmp_path):
    pytest.importorskip('rclpy')
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
    timeline = open_timeline(tmp_path)
    subscriptions, destroyed = {}, []

    def create(msg_type, topic, callback, qos):
        assert len(signature(callback).parameters) == 1  # rclpy treats a second parameter as MessageInfo.
        subscriptions[topic] = (msg_type.__name__, callback, qos)
        return topic

    node = SimpleNamespace(create_subscription=create, destroy_subscription=destroyed.append)
    timeline.attach(node)
    assert not timeline.errors
    for topic in ('/agc/sim/entities_ready', '/agc/scenario/ready'):
        name, callback, qos = subscriptions[topic]
        assert name == 'Bool'
        assert qos.reliability == ReliabilityPolicy.RELIABLE
        assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
        callback(SimpleNamespace(data=True))
    for topic in ('/fmu/out/vehicle_odometry', '/px4_1/fmu/out/vehicle_odometry'):
        name, callback, qos = subscriptions[topic]
        assert name == 'VehicleOdometry'
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
        assert qos.durability == DurabilityPolicy.VOLATILE
        callback(None)
    timeline.detach(node)
    assert set(destroyed) == set(subscriptions)


def test_stale_sweep_signals_only_same_owner_and_namespace(monkeypatch):
    pytest.importorskip('rclpy')
    sys.path.insert(0, str(ROOT / 'scripts' / 'tools'))
    import episode_runner as runner
    base = f'AGC_EPISODE_OWNER={runner.ROOT}'.encode()
    env = {10: base, 11: base + b'\0AGC_WORKER_ID=1', 12: b'AGC_EPISODE_OWNER=/other/checkout',
           13: base, 14: b'ROS_DOMAIN_ID=0', 15: base}
    sent, closed = [], []

    def fake_open(path, *_args):
        pid = int(path.split('/')[2])
        return BytesIO(env[pid] if path.endswith('/environ') else b'/repo/install/agc_sim/node\x00')

    def fake_readlink(path):
        return 'net:[2]' if path == '/proc/13/ns/net' else 'net:[1]'

    monkeypatch.setattr(runner, 'open', fake_open, raising=False)
    monkeypatch.setattr(runner.lifecycle, 'process_scope',
                        lambda pid: 'agc-w1-other.scope' if int(pid) == 15 else None)
    monkeypatch.setattr(runner.os, 'listdir', lambda _: list(map(str, env)))
    monkeypatch.setattr(runner.os, 'readlink', fake_readlink)
    monkeypatch.setattr(runner.os, 'pidfd_open', lambda pid: 100 + pid)
    monkeypatch.setattr(runner.os, 'close', closed.append)
    monkeypatch.setattr(runner.signal, 'pidfd_send_signal', lambda fd, sig: sent.append((fd, sig)))
    assert [pid for pid, _ in runner.sweep_stale_processes()] == [10]
    assert [pid for pid, _ in runner.sweep_stale_processes(worker_id=1)] == [11]
    assert [fd for fd, _ in sent] == [110, 111]
    assert set(closed) == {110, 111, 112, 113, 114, 115}
