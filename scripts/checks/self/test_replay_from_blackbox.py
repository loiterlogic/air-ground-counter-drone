"""Offline tier contract. Test MCAPs below are synthetic, not evidence from a simulator run."""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / 'scripts/tools/replay_from_blackbox.py'
sys.path.insert(0, str(SCRIPT.parent))
import replay_from_blackbox as cli
from blackbox_replay_perception import topic_config
from blackbox_replay_planner import path_diff


def run(run_dir, module, *extra):
    result = subprocess.run([sys.executable, str(SCRIPT), str(run_dir), '--module', module,
                             *map(str, extra)], capture_output=True, text=True, timeout=65)
    return result.returncode, json.loads(result.stdout)


@pytest.fixture(scope='module')
def build(tmp_path_factory):
    if not shutil.which('c++'):
        pytest.skip('C++ compiler unavailable')
    directory = tmp_path_factory.mktemp('core-replay')

    def compile_cpp(name, src, package):
        dest = directory / name
        subprocess.run(['c++', '-std=c++17', '-O1', '-DAGC_GROUND_STATIC_REPLAY_GEOMETRY',
                        '-I' + str(ROOT / f'src/{package}/include'), str(src), '-o', str(dest)], check=True)
        return dest
    return compile_cpp, directory


def test_missing_trace_never_uses_bag(tmp_path):
    rc, report = run(tmp_path, 'safety', '--bag', '/definitely-not-a-bag')
    assert rc == 2 and report['status'] == 'missing_input'
    assert 'trace_path' in report['diagnostic']


def test_safety_golden_checks_digest(build, tmp_path):
    compile_cpp, _ = build
    binary = compile_cpp('safety_replay', ROOT / 'src/agc_ground/test/safety_replay.cpp', 'agc_ground')
    trace = ROOT / 'src/agc_ground/test/golden/normal_avoidance.jsonl'
    rc, report = run(tmp_path, 'safety', '--trace', trace, '--replay-bin', binary,
                     '--expect-digest', '448fba67e497261a')
    assert rc == 0 and report['digest_matches'] and '完全一致：8 拍' in report['diff']
    rc, report = run(tmp_path, 'safety', '--trace', trace, '--replay-bin', binary,
                     '--expect-digest', '0' * 16)
    assert rc == 1 and not report['digest_matches']


def test_task_replays_real_pure_calls_and_rejects_truncation(build, tmp_path):
    compile_cpp, directory = build
    writer = directory / 'write_trace.cpp'
    writer.write_text(r'''
#include "agc_task/core_replay_trace.hpp"
using namespace agc_task;
int main(int, char ** argv)
{
  StartTxConfig config;
  config.require_scenario_ready = false;
  StartTransaction tx(config);
  core_replay::CoreTrace trace(argv[1], config);
  StartTxSnapshot snap;
  snap.reset_service_ready = true;
  auto fx = tx.begin(snap);
  trace.start_event("start_begin", snap, fx);
  const auto token = fx.request_token;
  snap.mono_s += 0.25;
  const ResetCommit commit{1, 1000000000};
  trace.start_service(token, ServiceCallStatus::Ok, snap,
    tx.on_service_result(token, ServiceCallStatus::Ok, snap, commit), commit);
  const std::string why = "quoted\n\t  \"UTF-8\" 已取消";
  trace.start_cancel(why, tx.cancel(why));
  TaskFsm fsm;
  fsm.force_state(task_state::AIR_SEARCH);
  trace.task_force(task_state::AIR_SEARCH);
  TaskFsmInputs in;
  in.fresh = true;
  trace.task_step(in, fsm.step(in));
  fsm.force_state(task_state::TARGET_ACQUIRED);
  trace.task_force(task_state::TARGET_ACQUIRED);
  in.have_cmd = true;
  in.cmd_age_s = 0.1;
  trace.task_step(in, fsm.step(in));
}
''')
    generate = compile_cpp('trace_writer', writer, 'agc_task')
    replay = compile_cpp('task_core_replay', ROOT / 'src/agc_task/test/task_core_replay.cpp', 'agc_task')
    trace = tmp_path / 'core_replay.trace'
    subprocess.run([generate, trace], check=True)
    for module, samples in [('task', 2), ('startup', 3)]:
        result = subprocess.run([replay, trace, module], capture_output=True, text=True)
        assert result.returncode == 0, result.stderr
        assert f'samples={samples} mismatches=0' in result.stdout
    lines = trace.read_text().splitlines()
    i = next(i for i, row in enumerate(lines) if 'task_step' in row)
    lines[i] = lines[i].replace(' => 1 ', ' => 0 ')
    trace.write_text('\n'.join(lines) + '\n')
    result = subprocess.run([replay, trace, 'task'], capture_output=True, text=True)
    assert result.returncode == 1 and 'DIFF' in result.stdout
    trace.write_text('\n'.join(lines[:-1]) + '\n')
    result = subprocess.run([replay, trace, 'task'], capture_output=True, text=True)
    assert result.returncode == 2 and 'MISSING_INPUT' in result.stderr


def make_bag(path, messages):
    rb = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    writer = rb.SequentialWriter()
    writer.open(rb.StorageOptions(uri=str(path), storage_id='mcap'), rb.ConverterOptions('cdr', 'cdr'))
    for i, (topic, msg) in enumerate({t: m for t, _, m in messages}.items()):
        pkg = type(msg).__module__.split('.')[0]
        writer.create_topic(rb.TopicMetadata(i + 1, topic, f'{pkg}/msg/{type(msg).__name__}', 'cdr'))
    for topic, ns, msg in messages:
        writer.write(topic, serialize_message(msg), ns)
    writer.close()


def test_planner_extracts_navigation_snapshot_from_mcap(build, tmp_path):
    pytest.importorskip('rosbag2_py')
    from agc_msgs.msg import GroundNavigationMap
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    compile_cpp, _ = build
    binary = compile_cpp('planner_replay', ROOT / 'src/agc_ground/test/planner_replay.cpp', 'agc_ground')
    nav = GroundNavigationMap(schema_version=GroundNavigationMap.VERSION, valid=True)
    grid = nav.risk.map
    grid.header.frame_id, grid.header.stamp.sec = 'agc_world', 10
    grid.info.width, grid.info.height, grid.info.resolution = 48, 40, 0.25
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (48 * 40)
    odom, goal, future = Odometry(), PoseStamped(), PoseStamped()
    for msg in (odom, goal, future):
        msg.header.frame_id = 'agc_world'
        msg.header.stamp.sec = 10
    odom.pose.pose.position.x = odom.pose.pose.position.y = 3.0
    odom.pose.pose.orientation.w = 1.0
    goal.pose.position.x, goal.pose.position.y = 7.0, 3.0
    future.pose.position.x, future.pose.position.y = 8.5, 8.0
    c0, c1, c2 = Clock(), Clock(), Clock()
    for c, ns in [(c0, 0), (c1, 40_000_000), (c2, 80_000_000)]:
        c.clock.sec, c.clock.nanosec = 10, ns
    msgs = [('/clock', 10_000_000_000, c0), ('/agc/map/navigation', 10_001_000_000, nav),
            ('/agc/ground/odom', 10_002_000_000, odom), ('/agc/ground/goal', 10_003_000_000, goal),
            ('/clock', 10_040_000_000, c1), ('/clock', 10_080_000_000, c2),
            ('/agc/ground/goal', 10_081_000_000, future)]
    bag = tmp_path / 'bags' / 'bag'
    bag.parent.mkdir()
    make_bag(bag, msgs)
    (bag / 'metadata.yaml').unlink()  # L2 can locate a unique unindexed bare recording directory
    rc, report = run(tmp_path, 'planner', '--sim-time', '10.04', '--replay-bin', binary)
    assert rc == 0, report
    assert report['selected']['grid']['topic'] == '/agc/map/navigation'
    assert report['selected']['goal']['record_ns'] == 10_003_000_000
    assert abs(report['planner']['poses'][-1][0] - 7.0) < 0.15
    assert report['planner']['validation']['valid']
    assert report['baseline']['status'] == 'missing_online_path'
    # A syntactically valid historical frame is not translated to the current contract.
    grid.header.frame_id = 'world'
    old = tmp_path / 'old'
    make_bag(old, msgs)
    rc, report = run(tmp_path, 'planner', '--bag', old, '--sim-time', '10.04', '--replay-bin', binary)
    assert rc == 2 and '坐标帧' in report['diagnostic']


def test_planner_diff_and_capture_allowlist():
    assert path_diff([[1, 2, 3]], [[2, 2, 3], [1, 1, 1]])['max_xy_m'] == 1.0
    for module in ('map_adapter', 'nadir_projection'):
        inputs, outputs = topic_config(module, {})
        assert set(inputs).isdisjoint(outputs)
        assert not any(topic.startswith('/replay/') for topic in inputs + outputs)
        assert all('cmd_vel' not in topic and 'fmu' not in topic for topic in inputs)
    with pytest.raises(cli.MissingInput):
        topic_config('nadir_projection', {'depth_topic': '/clock'})


@pytest.mark.skipif(not os.getenv('AGC_REPLAY_ROS_SMOKE'), reason='opt-in isolated ROS smoke')
def test_task_manager_trace_drives_startup_core(tmp_path, monkeypatch):
    # Exercise production's service dispatch and capture with the existing synthetic clock harness.
    import importlib.util
    pytest.importorskip('rclpy')
    task = cli.executable('agc_task', 'task_manager', None)
    replay = cli.executable('agc_task', 'task_core_replay', None)
    path = ROOT / 'src/agc_task/test/test_start_clock.py'
    spec = importlib.util.spec_from_file_location('start_clock_harness', path)
    harness = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(harness)
    monkeypatch.setenv('TASK_MANAGER_EXECUTABLE', task)
    trace = tmp_path / 'core_replay.trace'
    popen = subprocess.Popen

    def observed_popen(cmd, *args, **kwargs):
        return popen([*cmd, '-p', f'core_replay_trace_path:={trace}'], *args, **kwargs)

    with monkeypatch.context() as patch:
        from types import SimpleNamespace
        patch.setattr(harness, 'subprocess', SimpleNamespace(
            Popen=observed_popen, STDOUT=subprocess.STDOUT, TimeoutExpired=subprocess.TimeoutExpired))
        harness.test_start_waits_for_transaction_clock(True, False, False, tmp_path)
    assert 'start_service' in trace.read_text()
    result = subprocess.run([replay, trace, 'startup'], capture_output=True, text=True)
    assert result.returncode == 0 and 'mismatches=0' in result.stdout, result.stderr


@pytest.mark.parametrize('module', ['task', 'startup', 'map_adapter', 'nadir_projection'])
def test_retired_replay_modules_do_not_run(tmp_path, module):
    with pytest.raises(SystemExit, match='2'):
        cli.main([str(tmp_path), '--module', module])


def test_manual_perception_capture_preflight(tmp_path):
    blackbox = ROOT / 'scripts/lib/blackbox.py'
    result = subprocess.run([sys.executable, str(blackbox), str(tmp_path), '--module', 'map_adapter',
                             '--perception-window-s', '15'], capture_output=True, text=True)
    assert result.returncode == 2
    report = json.loads(result.stdout)
    assert report['status'] == 'capture_unavailable' and 'params_applied.yaml' in report['diagnostic']
    assert not (tmp_path / 'perception_capture').exists()
