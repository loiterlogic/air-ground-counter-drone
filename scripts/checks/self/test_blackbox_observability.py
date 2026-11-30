"""Focused blackbox tests; real format fixtures require a sourced ROS Jazzy overlay."""
from io import StringIO
import csv
import json
from pathlib import Path
import struct
import subprocess
import zlib
import sys
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))

import blackbox
import blackbox_analysis as a
import blackbox_decode as d
import blackbox_gz_stats as g

NS_PER_MS = 1_000_000
NS_PER_S = 1_000_000_000
WALL = 1_796_000_000_000_000_000


def stamp(ms):
    sec, ns = divmod(round(ms * NS_PER_MS), NS_PER_S)
    return NS(sec=sec, nanosec=ns)


def msg(topic, sim_ms, wall_ms=None, **kwargs):
    return d.DecodedMessage(topic, '', b'', round(sim_ms * NS_PER_MS),
                            WALL + round(wall_ms * NS_PER_MS) if wall_ms is not None else None, NS(**kwargs))


def header(ms):
    return NS(stamp=stamp(ms))


def twist(x=0.5, z=0.1):
    return NS(linear=NS(x=x), angular=NS(z=z))


def json_msg(topic, sim_ms, wall_ms=None, **kwargs):
    return msg(topic, sim_ms, wall_ms, data=json.dumps(kwargs))


def clock(ms):
    return msg(a.CLOCK, ms, clock=stamp(ms))


def test_record_topics_stay_low_bandwidth():
    assert {'/model/agc_car/cmd_vel', '/agc/ground/planner_status', '/agc/scenario/ready',
            '/agc/scenario/reset_epoch', '/agc/task/episode'} <= set(blackbox.select_topics())
    assert '/agc/map/navigation' not in blackbox.select_topics()
    assert {'/agc/map/navigation', '/agc/ground/goal', '/agc/ground/goal_info'} <= set(
        blackbox.select_topics(include_grids=True))
    assert not (set(blackbox.EXCLUDED_RAW_IMAGE_TOPICS) & set(blackbox.select_topics(include_grids=True)))


def test_hop_clocks_use_causal_predecessor_and_reset_boundary():
    rows = [clock(1000), msg(a.OBSTACLES, 1000, 1, header=header(995)),
            msg(a.OBSTACLES, 1000, 2, header=header(997)),
            msg(a.MAP, 1000, 8, header=header(1000), cam_valid=True, cam_age_s=0.005),
            json_msg(a.PLANNER, 1000, 20, planning_map_stamp_ns=NS_PER_S, planning_time_ms=8, plan_wall_ms=10),
            msg(a.PATH, 1000, 19, header=header(1000)),
            msg(a.RAW_CMD, 1000, 35, header=header(998)),
            msg(a.SAFE_CMD, 1000, 45, header=header(1000), twist=twist()),
            msg(a.RELAY, 1000, 48, **vars(twist(0.0))),
            msg(a.RELAY, 1000, 49, **vars(twist())),  # even equal velocities do not identify the relay trigger
            msg(a.SAFE_CMD, 1000, 49.1, header=header(1000), twist=twist(0, 0)),
            msg(a.RELAY, 1000, 49.2, **vars(twist(0, 0))),  # even a matching zero is ambiguous
            msg(a.OWN_PX4, 1000, 50), msg(a.OWN_PX4, 1000, 54),
            msg(a.AIR_ODOM, 1000, 53, header=header(999)),  # source 54 arrived first but was published later
            msg(a.AIR_SETPOINT, 1000, 56), msg(a.RESET, 1000, data=5),
            msg(a.RESET, 1000, data=6), msg(a.AIR_ODOM, 1000, 60, header=header(999)),
            msg(a.AIR_SETPOINT, 1000, 60),
            msg(a.SAFETY, 1000, None, schema_version=1, map_age_s=0.01, cmd_age_s=0.02,
                body_age_s=-1.0, budget_ms=21.0, code=9, reason='budget 21.000000 ms > 20.000000 ms')]
    report = a.analyze_latency(rows, command_source='rl')
    wall = report['wall_clock']['hops']
    assert set(wall) == {'px4_to_adapter', 'safety_to_relay'}
    assert wall['px4_to_adapter']['count'] == 1
    assert wall['px4_to_adapter']['p50_ms'] == 3
    assert wall['px4_to_adapter']['approximate']
    assert wall['safety_to_relay']['status'] == 'unavailable'
    assert 'trigger identity' in wall['safety_to_relay']['reason']
    sim = report['sim_time_age']
    assert sim[a.OBSTACLES]['p50_ms'] == 4
    assert sim[f'{a.SAFETY}.map_age_s']['p50_ms'] == 10
    assert sim[f'{a.SAFETY}.body_age_s']['status'] == 'unavailable'
    assert report['wall_clock']['top10_over_budget'][0]['budget_ms'] == 20
    assert report['wall_clock']['top10_over_budget'][0]['value_ms'] == 21
    assert report['wall_clock']['node_diagnostics']['planner_wall_ms']['p50_ms'] == 10


def test_top10_quantiles_and_publish_time_never_falls_back():
    rows = [clock(1500), msg(a.RAW_CMD, 1500, header=header(1499)),
            msg(a.SAFE_CMD, 1501, header=header(1500)),
            msg(a.OWN_PX4, 1501), msg(a.AIR_ODOM, 1502, header=header(1498))]
    rows.extend(json_msg(a.NADIR, 1504, val + 100, frame_status='published', frame_wall_ms=val, budget_ms=5)
                for val in range(1, 21))
    output = StringIO()
    report = a.analyze_latency(rows, csv_file=output)
    wall = report['wall_clock']
    assert wall['hops']['px4_to_adapter']['status'] == 'unavailable'
    assert 'no trustworthy MCAP publish_time' in wall['hops']['px4_to_adapter']['reason']
    assert report['sim_time_age'][a.AIR_ODOM]['p50_ms'] == 2
    assert report['sim_time_age'][a.RAW_CMD]['p50_ms'] == 1
    assert wall['node_diagnostics']['nadir_frame_wall_ms']['p95_ms'] == 19.05
    assert wall['node_diagnostics']['nadir_frame_wall_ms']['p99_ms'] == 19.81
    assert [pt['value_ms'] for pt in wall['top10_over_budget']] == list(range(20, 10, -1))
    output.seek(0)
    assert list(csv.DictReader(output))[-1]['sim_time_s'] == '1.5'


def test_drift_both_roles_and_reset_thresholds():
    rows = []
    for index, own_offset in enumerate((0, 2, 4, 53, 125, 125, 125)):
        sim_ms = 1000 + index * 100
        rows += [clock(sim_ms), msg(a.OWN_PX4, sim_ms, timestamp=(sim_ms - own_offset) * 1000,
                                    reset_counter=254 if index < 5 else 0),
                 msg(next(topic for topic, role in a.PX4_TOPICS.items() if role == 'target'), sim_ms,
                     timestamp=(sim_ms - 2 * index) * 1000, reset_counter=10)]
    result = a.audit_px4_drift(rows)
    own, target = (result['vehicles'][role] for role in ('own', 'target'))
    assert result['status'] == 'available'
    assert own['matched_samples'] == target['matched_samples'] == 7
    assert [entry.get('severity', entry['kind']) for entry in own['events']] == [
        'warning', 'reanchor_threshold_crossed', 'reset_counter_change']
    assert own['events'][-1]['before'] == 254 and own['events'][-1]['after'] == 0
    assert own['events'][1]['sim_interval_s'] == [1.3, 1.4]
    assert target['drift_slope_ms_per_sim_s'] == pytest.approx(20)
    assert target['max_residual_ms'] == pytest.approx(0)
    assert target['events'] == []
    unknown = a.audit_px4_drift([msg(a.OWN_PX4, 100, timestamp=1000)])
    assert unknown['vehicles']['own']['reset_counter_status'] == 'unavailable'
    assert unknown['vehicles']['target']['status'] == 'unavailable'


def test_latency_cli_writes_unavailable_and_rtf_windows(tmp_path):
    metrics = tmp_path / 'metrics'
    metrics.mkdir()
    (metrics / g.CSV_NAME).write_text('real_time_s,rtf,paused\n2,0.5,False\n4,0,True\n12,1,False\n')
    cli = ROOT / 'scripts/lib/blackbox.py'
    output = subprocess.run([sys.executable, str(cli), 'hop-latency', str(tmp_path)],
                            check=True, capture_output=True, text=True)
    assert json.loads(output.stdout)['status'] == 'unavailable'
    report = json.loads((metrics / 'latency_breakdown.json').read_text())
    assert report['timing_context']['rtf_mean'] == 0.75
    assert report['timing_context']['flagged_windows'][0]['clock_quantization_ms'] == 4.0
    assert len(report['timing_context']['flagged_windows']) == 1
    lockstep = a.write_latency_breakdown(tmp_path, step_mode='lockstep_sync')
    assert len(lockstep['timing_context']['flagged_windows']) == 2
    layout = ET.parse(blackbox.PLOTJUGGLER_LAYOUT_PATH)
    tab = layout.find('.//Tab[@tab_name="Latency and Physics (Sim Time Axis)"]')
    assert set(a.PLOT_FIELDS) | set(g.FIELDS) >= {'sim_time_s', 'rtf', 'px4_to_adapter'}
    assert {'rtf', 'px4_to_adapter'} <= {row.get('name') for row in tab.iter('curve')}


def test_gazebo_samples_are_throttled_and_sidecar_failure_does_not_raise(tmp_path, monkeypatch):
    stats_pb = pytest.importorskip('gz.msgs10.world_stats_pb2')
    pytest.importorskip('gz.transport13')
    recorder = g.GazeboStatsRecorder({'GZ_PARTITION': 't2_csv_test'})
    recorder.start()
    assert recorder.node is not None, recorder.error
    message = stats_pb.WorldStatistics(real_time_factor=0.5, iterations=250)
    message.sim_time.sec, message.sim_time.nsec = 1, 4_000_000
    message.real_time.sec = 2
    assert g._world_stats_row(message) == {'sim_time_s': 1.004, 'real_time_s': 2, 'rtf': 0.5,
                                          'paused': False, 'iterations': 250}
    moments = iter([1.0, 1.2, 1.5, 1.6])
    monkeypatch.setattr(g.time, 'monotonic', lambda: next(moments))
    for _ in range(4):
        recorder._sample(message)
    monkeypatch.undo()
    report = recorder.export(tmp_path / 'metrics')
    assert report['status'] == 'available' and report['sample_count'] == 2
    assert {p.name for p in (tmp_path / 'metrics').iterdir()} == {g.CSV_NAME}
    assert len(Path(report['csv_path']).read_text().splitlines()) == 3
    assert g.relocate_gz_stats(report, tmp_path / 'other')['available']
    recorder = g.GazeboStatsRecorder({})
    recorder.stop()
    assert recorder.export(tmp_path / 'no-metrics')['status'] == 'unavailable'
    assert not (tmp_path / 'no-metrics').exists()


@pytest.mark.parametrize('preset', ['fastwrite', 'zstd_fast'])
def test_jazzy_sequential_decoder_reads_real_mcap_wall_send_time(tmp_path, preset):
    rb = pytest.importorskip('rosbag2_py')
    from rosgraph_msgs.msg import Clock
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Int32

    bag = tmp_path / preset
    writer = rb.SequentialWriter()
    writer.open(rb.StorageOptions(uri=str(bag), storage_id='mcap', storage_preset_profile=preset),
                rb.ConverterOptions('cdr', 'cdr'))
    writer.create_topic(rb.TopicMetadata(0, '/clock', 'rosgraph_msgs/msg/Clock', 'cdr'))
    writer.create_topic(rb.TopicMetadata(0, '/data', 'std_msgs/msg/Int32', 'cdr'))
    writer.write('/clock', serialize_message(Clock()), 0, WALL)
    writer.write('/data', serialize_message(Int32(data=7)), 10, WALL + 1)
    writer.write('/data', serialize_message(Int32(data=8)), WALL + 2, WALL + 2)
    writer.write('/data', serialize_message(Int32(data=9)), 10, 0)  # nonmonotonic log; keep file order
    writer.close()
    if preset == 'zstd_fast':
        assert b'zstd' in next(bag.glob('*.mcap')).read_bytes()
    decoded = list(d.iter_decoded_messages(bag, ['/data']))
    assert [(m.msg.data, m.log_time_ns, m.publish_time_ns) for m in decoded] == [
        (7, 10, WALL + 1), (8, WALL + 2, None), (9, 10, None)]
    raw = list(d.iter_raw_messages(next(bag.glob('*.mcap')), ['/data'], start_ns=10, end_ns=10,
                                   include_publish_time=False))
    assert len(raw) == 2
    assert all(r.type_name == 'std_msgs/msg/Int32' and r.publish_time_ns is None for r in raw)
    if preset == 'fastwrite':
        contents = next(bag.glob('*.mcap')).read_bytes()
        offset = len(d._MAGIC)
        ends = []
        while offset < len(contents):
            opcode, length = struct.unpack_from('<BQ', contents, offset)
            offset += 9 + length
            if opcode == 5:
                ends.append(offset)
            if opcode == 15:
                break
        assert len(ends) == 4
        tail = tmp_path / 'truncated.mcap'
        tail.write_bytes(contents[:ends[-1] - 1])
        assert [row.msg.data for row in d.iter_decoded_messages(tail, ['/data'])] == [7, 8]
    result = blackbox.compute_timeline_alignment(bag, {})
    assert result['ros_clock_source'] == 'mcap_clock_topic'
    assert result['px4_dynamic_drift']['vehicles']['own']['status'] == 'unavailable'


def _record(opcode, body):
    return struct.pack('<BQ', opcode, len(body)) + body


def _mcap_string(text):
    data = text.encode()
    return struct.pack('<I', len(data)) + data


def _unindexed_mcap():
    header = _record(1, _mcap_string('ros2') + _mcap_string('test'))
    schema = _record(3, struct.pack('<H', 1) + _mcap_string('std_msgs/msg/Int32')
                     + _mcap_string('ros2msg') + struct.pack('<I', 10) + b'int32 data')
    channel = _record(4, struct.pack('<HH', 1, 1) + _mcap_string('/data')
                      + _mcap_string('cdr') + struct.pack('<I', 0))
    message = _record(5, struct.pack('<HIQQ', 1, 0, 10, WALL) + b'CDR')
    return d._MAGIC + header + schema + channel, message


def test_fastwrite_recovers_only_complete_final_segment_prefix(tmp_path):
    head, message = _unindexed_mcap()
    data_end = _record(15, struct.pack('<I', 0))
    footer = _record(2, struct.pack('<QQI', 0, 0, 0)) + d._MAGIC
    path = tmp_path / 'bag_0.mcap'
    contents = head + message * 2 + data_end + footer
    for cut, expected in ((len(contents), 2), (len(head + message), 1),
                          (len(head + message) + 4, 1), (len(head + message * 2) - 1, 1),
                          (len(contents) - 3, 2)):
        path.write_bytes(contents[:cut])
        rows = list(d.iter_raw_messages(path, ['/data']))
        assert [(r.topic, r.type_name, r.data, r.publish_time_ns) for r in rows] == [
            ('/data', 'std_msgs/msg/Int32', b'CDR', WALL)] * expected
    path.write_bytes(head + message + message[:-1])
    (tmp_path / 'bag_1.mcap').write_bytes(contents)
    with pytest.raises(d.DecodeUnavailable, match='incomplete non-final'):
        list(d.iter_raw_messages(tmp_path))


@pytest.mark.parametrize('damage', ['chunk_crc', 'chunk_inner', 'summary_crc', 'data_crc', 'record', 'length'])
def test_mcap_integrity_is_not_treated_as_tail_truncation(tmp_path, damage):
    head, message = _unindexed_mcap()
    data = head + message
    summary = b''
    footer_body = struct.pack('<QQI', 0, 0, 0)
    expected = 'CRC'
    if damage.startswith('chunk'):
        inner = message[:-1] if damage == 'chunk_inner' else message
        checksum = zlib.crc32(inner) ^ (damage == 'chunk_crc')
        data += _record(6, struct.pack('<QQQI', 10, 10, len(inner), checksum)
                        + _mcap_string('') + struct.pack('<Q', len(inner)) + inner)
        if damage == 'chunk_inner':
            expected = 'truncated record inside chunk'
    elif damage == 'record':
        data += _record(5, b'too short')
        expected = 'unpack'
    elif damage == 'length':
        data += struct.pack('<BQ', 5, 4096) + b'short'
        expected = 'incomplete non-final or finalized'
    data_end = _record(15, struct.pack('<I', zlib.crc32(data) ^ 1 if damage == 'data_crc' else 0))
    if damage == 'summary_crc':
        summary = _record(11, b'')
        footer_body = struct.pack('<QQI', len(data + data_end), 0, 1)
    path = tmp_path / 'damaged.mcap'
    path.write_bytes(data + data_end + summary + _record(2, footer_body) + d._MAGIC)
    with pytest.raises(d.DecodeUnavailable, match=expected):
        list(d.iter_raw_messages(path, include_publish_time=False))


def test_real_bag_manifest_and_latency_outputs(tmp_path):
    rb = pytest.importorskip('rosbag2_py')
    px4 = pytest.importorskip('px4_msgs.msg')
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from rclpy.serialization import serialize_message

    class_names = {a.CLOCK: 'rosgraph_msgs/msg/Clock', a.RAW_CMD: 'geometry_msgs/msg/TwistStamped',
                   a.SAFE_CMD: 'geometry_msgs/msg/TwistStamped', a.AIR_ODOM: 'nav_msgs/msg/Odometry',
                   **{topic: 'px4_msgs/msg/VehicleOdometry' for topic in a.PX4_TOPICS}}
    bag = tmp_path / 'bags' / 'episode'
    bag.parent.mkdir()
    writer = rb.SequentialWriter()
    writer.open(rb.StorageOptions(uri=str(bag), storage_id='mcap', storage_preset_profile='zstd_fast'),
                rb.ConverterOptions('cdr', 'cdr'))
    for i, (topic, name) in enumerate(class_names.items()):
        writer.create_topic(rb.TopicMetadata(i, topic, name, 'cdr'))
    for i in range(4):
        clock_msg = Clock()
        clock_msg.clock.sec, clock_msg.clock.nanosec = 1, i * 100_000_000
        log_ns = NS_PER_S + i * 100_000_000
        wall_ns = WALL + i * 250_000_000
        writer.write(a.CLOCK, serialize_message(clock_msg), log_ns, wall_ns)
        for topic, role in a.PX4_TOPICS.items():
            offset_ns = 125_000_000 if i >= 2 and role == 'target' else 0
            odom = px4.VehicleOdometry(timestamp=(log_ns - offset_ns) // 1000, reset_counter=int(i >= 2))
            writer.write(topic, serialize_message(odom), log_ns, wall_ns + 1)
        cmd = TwistStamped()
        cmd.header.stamp = clock_msg.clock
        writer.write(a.RAW_CMD, serialize_message(cmd), log_ns, wall_ns + NS_PER_MS)
        writer.write(a.SAFE_CMD, serialize_message(cmd), log_ns, wall_ns + 8 * NS_PER_MS)
        adapted = Odometry()
        adapted.header.stamp = clock_msg.clock
        writer.write(a.AIR_ODOM, serialize_message(adapted), log_ns, wall_ns + 7 * NS_PER_MS)
    writer.close()
    blackbox.write_blackbox_manifest(tmp_path, bag_report={'bag_dir': str(bag), 'mcap_files': ['episode_0.mcap'],
                                                          'step_mode': 'lockstep_sync'}, ulog_report={})
    manifest = json.loads((tmp_path / 'blackbox_manifest.json').read_text())
    drift = manifest['plotjuggler']['timeline_alignment']['px4_dynamic_drift']['vehicles']
    assert drift['own']['matched_samples'] == drift['target']['matched_samples'] == 4
    assert any(ev.get('severity') == 'reanchor_threshold_crossed' for ev in drift['target']['events'])
    assert any(ev['kind'] == 'reset_counter_change' for ev in drift['own']['events'])
    report = a.write_latency_breakdown(tmp_path, wall_budgets_ms={'px4_to_adapter': 6})
    assert report['wall_clock']['hops']['px4_to_adapter']['p99_ms'] == pytest.approx(6.999999)
    assert report['timing_context']['clock_quantization_ms'] == 4
    assert report['timing_context']['rtf_status'] == 'unavailable'
    assert len(report['wall_clock']['top10_over_budget']) == 4
