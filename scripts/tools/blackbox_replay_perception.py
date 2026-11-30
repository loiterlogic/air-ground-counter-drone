"""Manually capture a bounded perception window; never play or spawn a perception node."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys

import yaml

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from replay_from_blackbox import MissingInput, executable, parameters

CLOCK = '/clock'
NADIR = 'nadir_projection'
MAP = 'map_adapter'
FRAME = 'agc_world'


def topic_config(module, params):
    def pick(param, default):
        return params.get(param, default)
    if module == NADIR:
        inputs = [pick('depth_topic', '/agc/air/nadir/depth'),
                  pick('camera_info_topic', '/agc/air/nadir/camera_info'),
                  pick('odom_topic', '/agc/air/odom'), '/agc/ground/odom', '/agc/targets']
        outputs = [pick('obstacles_topic', '/agc/obstacles'),
                   pick('footprint_topic', '/agc/obstacle_footprints')]
    else:
        inputs = [pick('footprint_topic', '/agc/obstacle_footprints'),
                  pick('cam_info_topic', '/agc/air/nadir/camera_info'), '/tf', '/tf_static',
                  '/agc/scenario/reset_epoch', pick('lidar_topic', '/agc/car_lidar/points')]
        if params.get('self_filter_enabled', True):
            inputs.append(pick('self_filter_odom_topic', '/agc/ground/odom'))
        outputs = [pick('geometry_snapshot_topic', '/agc/perception/map_snapshot'),
                   pick('evidence_map_topic', '/agc/map/evidence'),
                   pick('cell_meta_topic', '/agc/map/cell_meta')]
    all_topics = inputs + outputs
    if (not all(isinstance(t, str) and re.fullmatch(r'/[A-Za-z0-9_]+(/[A-Za-z0-9_]+)*', t)
                and not t.startswith('/replay/') and t != CLOCK for t in all_topics)
            or len(all_topics) != len(set(all_topics))):
        raise MissingInput('感知参数话题必须是互异的绝对话题名，且不能占用 /clock 或 /replay/*')
    if params:
        standard_inputs, standard_outputs = topic_config(module, {})
        if not set(inputs) <= set(standard_inputs) or outputs != standard_outputs:
            raise MissingInput('非项目标准感知主题不在专项 allowlist 中')
    return [CLOCK, *inputs], outputs


def prep(args):
    source, params = parameters(args.run, args.module)
    if params.get('world_frame', FRAME) != FRAME:
        raise MissingInput(f'旧 world_frame={params["world_frame"]!r}；不自动重命名为 {FRAME}')
    inputs, outputs = topic_config(args.module, params)
    return source, params, inputs, outputs


def record_cmd(ros, out, topics):
    return [ros, 'bag', 'record', '-s', 'mcap', '-o', str(out), '--disable-keyboard-controls',
            '--use-sim-time', '--topics', *topics]


def signal_stop(proc, sig=signal.SIGINT):
    if proc.poll() is None:
        os.killpg(proc.pid, sig)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=5)
    return proc.returncode


def capture(args):
    source, params, inputs, outputs = prep(args)
    out = args.out.resolve() if args.out else args.run / 'perception_capture' / args.module
    ros = executable('ros2cli', 'ros2', None)
    if out.exists():
        raise MissingInput(f'不覆盖已有专项采集 {out}')
    map_data = None
    if args.module == MAP:
        original = Path(params.get('map_file', ''))
        if not original.is_absolute() or not original.is_file():
            raise MissingInput('map_adapter 历史参数的 map_file 已丢失；不能以当前默认地图代替')
        map_data = original.read_bytes()
    out.mkdir(parents=True)
    bag = out / 'bag'
    snapshot = out / 'params_applied.yaml'
    snapshot.write_bytes(source.read_bytes())
    if map_data is not None:
        (out / 'map_geometry.yaml').write_bytes(map_data)
    with (out / 'recorder.log').open('w') as log:
        proc = subprocess.Popen(record_cmd(ros, bag, inputs + outputs),
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            proc.wait(timeout=args.window_s)
        except subprocess.TimeoutExpired:
            pass
        finally:
            rc = signal_stop(proc)
    report = {'bag': str(bag), 'window_s': args.window_s, 'parameter_source': str(source),
              'parameter_archive': str(snapshot), 'record_topics': inputs + outputs,
              'capture_domain': os.environ.get('ROS_DOMAIN_ID', '0')}
    if rc != 0 or not (bag / 'metadata.yaml').is_file():
        return 2, {**report, 'status': 'capture_failed', 'recorder_exit': rc}
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    recorded = {v['topic_metadata']['name'] for v in metadata['topics_with_message_count'] if v['message_count']}
    missing = sorted(set(inputs + outputs) - recorded)
    return (2 if missing else 0), {**report, 'status': 'capture_incomplete' if missing else 'captured',
                                 'missing_topics': missing}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='运行目录；读取已应用参数快照')
    parser.add_argument('--module', choices=(MAP, NADIR), required=True)
    parser.add_argument('--perception-window-s', type=float, dest='window_s', required=True,
                        help='在当前 ROS 域只订阅采集，不启动任何回放（最长 30 s）')
    parser.add_argument('--out', type=Path, help='新建采集目录，默认 RUN/perception_capture/MODULE')
    args = parser.parse_args(argv)
    if not math.isfinite(args.window_s) or not 0 < args.window_s <= 30:
        parser.error('--perception-window-s 必须在 (0, 30]')
    args.run = args.run.resolve()
    try:
        rc, report = capture(args)
    except (MissingInput, OSError, KeyError, ValueError, yaml.YAMLError, subprocess.SubprocessError) as exc:
        rc, report = 2, {'status': 'capture_unavailable', 'diagnostic': str(exc)}
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
