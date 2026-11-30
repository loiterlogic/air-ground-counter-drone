"""Offline contracts for startup evidence, RSS alerts and opt-in perf windows."""

import json
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'tools'))

import perf_baseline as pb  # noqa: E402

pp = pb.pp
TARGET = 'agc_perception_container'


def _proc(tmp_path, pid, ppid, cmd, rss=None, hwm=None):
    p = tmp_path / str(pid)
    p.mkdir()
    (p / 'cmdline').write_bytes(cmd.replace(' ', '\x00').encode() + b'\x00')
    fields = ['S', str(ppid)] + ['0'] * 17 + ['17']
    (p / 'stat').write_text(f'{pid} (ros) ' + ' '.join(fields))
    (p / 'status').write_text(('' if rss is None else f'VmRSS:\t{rss} kB\n') +
                             ('' if hwm is None else f'VmHWM:\t{hwm} kB\n'))


def test_proc_peaks_are_not_summed_from_instantaneous_high_water_marks(tmp_path):
    _proc(tmp_path, 10, 1, 'run_demo.sh')
    _proc(tmp_path, 11, 10, 'ros2 launch agc_task main.launch.py')
    _proc(tmp_path, 20, 11, '/opt/ros/lib/rclcpp_components/component_container_mt --ros-args -r __node:=agc_perception_container',
          rss=512, hwm=3072)
    _proc(tmp_path, 21, 11, '/x/ground_safety_filter', rss=1024, hwm=2048)
    _proc(tmp_path, 25, 1, '/x/task_manager', rss=100_000)
    assert pp.classify_process('/x/task_manager --ros-args') == 'task_manager'
    snap = pp.ProcessProfiler(proc_root=tmp_path, root_pid=10).sample()
    assert snap['totals'] == {'count': 2, 'rss_count': 2, 'cpu_pct': 0.0, 'rss_mb': 1.5}
    targets = {row['key']: row for row in snap['processes']}
    assert targets[TARGET]['rss_hwm_mb_max'] == 3
    assert targets['ground_safety_filter']['rss_hwm_mb_max'] == 2
    assert targets['task_manager']['pids'] == []


def test_base_perf_order_and_rss_alert(monkeypatch, tmp_path):
    _proc(tmp_path, 21, 1, '/x/ground_safety_filter', rss=4096, hwm=10240)
    original = pp.ProcessProfiler
    monkeypatch.setattr(pp, 'ProcessProfiler', lambda **kwargs: original(proc_root=tmp_path, **kwargs))
    calls = []
    clock = [100.0]
    monkeypatch.setattr(pb.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(pb.time, 'sleep', lambda seconds: clock.__setitem__(0, clock[0] + seconds))
    monkeypatch.setattr(pp, 'probe_gz_stats', lambda **_: calls.append('normal') or {'real_time_factor': 1.5})
    monkeypatch.setattr(pp, 'capture_perf_hotspots', lambda pids, **_: calls.append(('perf', pids['ground_safety_filter'])))
    result = pb.sample_live_window(duration_s=.2, interval_s=.1, use_ros=False, rss_warn_mb=3,
                                   perf_profile_s=1, perf_out_dir=tmp_path)
    assert calls[:-1] and set(calls[:-1]) == {'normal'}
    assert calls[-1] == ('perf', [21])
    assert result['rtf_mean'] == 1.5
    assert result['total_rss_peak_mb'] == 4
    assert result['rss_peak']['alert'] == 'WARN'


def test_startup_reader_distinguishes_failed_and_passed_segments(tmp_path):
    path = tmp_path / 'startup_timeline.json'
    assert pb.read_startup_metrics(path)['status'] == 'unavailable'
    timeline = {'schema': 'startup-timeline-v1', 'bringup': {'outcome': 'passed', 'elapsed_wall_s': 4.25},
                'start_transaction': {'outcome': 'failed', 'elapsed_wall_s': 42},
                'failure': {'segment': 'start_transaction'}}
    path.write_text(json.dumps(timeline))
    row = pb.read_startup_metrics(path)
    assert row['status'] == 'partial'
    assert row['runtime_ready_wall_s'] == 4.25 and row['task_start_wall_s'] is None
    assert row['failure'] == {'segment': 'start_transaction'}
    timeline['start_transaction'] = {'outcome': 'passed', 'elapsed_wall_s': float('nan')}
    path.write_text(json.dumps(timeline))
    assert pb.read_startup_metrics(path)['task_start_wall_s'] is None


def test_warmup_requires_this_runs_task_ready_marker(tmp_path):
    path = tmp_path / 'owned.log'
    proc = SimpleNamespace(poll=lambda: None)
    path.write_text('[00:05] [boot stage=readiness state=ready elapsed_s=5]\n')
    assert not pb._wait_for_task_ready(proc, path, timeout_s=.001)
    path.write_bytes(b'x' * 65530 + b'[boot stage=task state=ready elapsed_s=6]\n')
    assert pb._wait_for_task_ready(proc, path, timeout_s=.1)
    assert not pb._wait_for_task_ready(SimpleNamespace(poll=lambda: 1), path, timeout_s=.1)


def test_run_entry_uses_unique_timeline_and_reads_after_cleanup(monkeypatch, tmp_path):
    paths = []

    def start(_argv, *, env, **_kwargs):
        assert env['AGC_SINGLE_ISOLATION'] == 'off'
        path = Path(env['AGC_STARTUP_TIMELINE_PATH'])
        assert path.is_absolute() and not path.exists()
        paths.append(path)
        return SimpleNamespace(pid=101, poll=lambda: None)

    def stop(_proc):
        path = paths[-1]
        path.parent.mkdir(parents=True)
        path.write_text(json.dumps({'schema': 'startup-timeline-v1', 'bringup': {
            'outcome': 'passed', 'elapsed_wall_s': 1.25}, 'start_transaction': {
            'outcome': 'passed', 'elapsed_wall_s': 3.5}}))

    monkeypatch.setattr(pb.subprocess, 'Popen', start)
    monkeypatch.setattr(pb, '_stop_process_group', stop)
    monkeypatch.setattr(pb, '_wait_for_task_ready', lambda *_args, **_kwargs: False)
    for _ in range(2):
        entry = pb.run_entry('s08', 'headless', 'all_sensors', sample_s=.1, warmup_timeout_s=.1,
                             gui_render_backend='auto', out_dir=tmp_path)
        assert entry['status'] == 'warmup_timeout'
        assert entry['startup']['task_start_wall_s'] == 3.5
    assert paths[0] != paths[1]


@pytest.mark.parametrize('endian,flag', [('<', b'\x00\x01'), ('>', b'\x00\x00')])
def test_image_cdr_header_and_rates_without_pixel_deserialization(endian, flag):
    meter = pp.NadirFrameMeter()
    frame_id = b'cam_a\x00'
    padding = b'\x00' * (-len(frame_id) % 4)

    def img(stamp):
        return (flag + b'\x00\x00' + struct.pack(endian + 'iII', 0, stamp, len(frame_id)) +
                frame_id + padding + struct.pack(endian + 'II', 384, 768))

    meter.record(img(100_000_000), 200.0)
    meter.record(img(200_000_000), 200.05)
    report = meter.snapshot()
    assert report['resolutions'] == [{'width': 768, 'height': 384}]
    assert report['observed_sim_hz'] == 10.0 and report['observed_wall_hz'] == 20.0
    meter.record(img(100_000_000), 200.1)
    assert meter.snapshot()['observed_sim_hz'] is None
    meter.record(b'invalid CDR', 200.2)
    assert meter.snapshot()['undecoded_count'] == 1


def test_dry_run_experiment_flags(monkeypatch, tmp_path):
    monkeypatch.setattr(pp, 'run_preflight_checks', lambda *_args, **_kwargs: {'ok': True, 'checks': []})
    assert pb.main(['--dry-run', '--scenarios', 's08', '--modes', 'headless', '--out-dir', str(tmp_path),
                    '--rss-warn-mb', '4096', '--sim-rtf', '2', '--nadir-resolution', '768',
                    '--nadir-update-rate-hz', '9', '--air-odom-window-s', '1.5']) == 0
    doc = json.loads((tmp_path / 'baseline.json').read_text())
    assert 'trace_lttng_preflight' not in doc
    assert doc['rss_warn_mb'] == 4096
    entry = doc['entries'][0]
    assert entry['experiment_requested']['sim_rtf'] == 2
    assert entry['argv'][-8:] == ['--nadir-resolution', '768', '--nadir-update-rate-hz', '9.0',
                                 '--sim-rtf', '2.0', '--air-odom-window-s', '1.5']


def test_dry_run_unthrottled_requires_lockstep(monkeypatch, tmp_path):
    monkeypatch.setattr(pp, 'run_preflight_checks', lambda *_args, **_kwargs: {'ok': True, 'checks': []})
    assert pb.main(['--dry-run', '--scenarios', 's08', '--modes', 'headless', '--out-dir', str(tmp_path),
                    '--step-mode', 'lockstep_sync', '--sim-rtf', '0']) == 0
    entry, = json.loads((tmp_path / 'baseline.json').read_text())['entries']
    assert entry['experiment_requested'] == {'step_mode': 'lockstep_sync', 'sim_rtf': 0}
    assert entry['argv'][-4:] == ['--sim-rtf', '0.0', '--step-mode', 'lockstep_sync']


@pytest.mark.parametrize('args', [['--trace-lttng-s'], ['--trace-lttng-s', '15'], ['--sample-s', '-1'],
                                  ['--sim-rtf', '0'], ['--step-mode', 'realtime', '--sim-rtf', '0'],
                                  ['--attach', '--sim-rtf', '2'],
                                  ['--perf-profile-s', '1', '--perf-targets', '../../escape']])
def test_invalid_cli_rejected_before_probes(args):
    with pytest.raises(SystemExit, match='2'):
        pb.main(args)
