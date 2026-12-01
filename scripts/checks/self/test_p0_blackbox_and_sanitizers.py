"""P0-3（黑盒 MCAP 环形录包 + 双机 PX4 ULog + PlotJuggler）与 P0-4（Sanitizer 门禁）离线回归测试。"""

from __future__ import annotations

import json
import os
import platform
import struct
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))
sys.path.insert(0, str(ROOT / 'scripts' / 'checks'))
sys.path.insert(0, str(ROOT / 'scripts' / 'run'))

import blackbox  # noqa: E402
import check_sanitizers  # noqa: E402
import run_smoke  # noqa: E402


# --------------------------------------------------------------------------------------
# P0-3：黑盒 MCAP 录包、原始图像排除、环形缓存与触发判定
# --------------------------------------------------------------------------------------

def test_blackbox_mode_parsing_supports_aas_env_and_overrides():
    assert blackbox.parse_blackbox_mode(None, env={}) == 'ring'
    assert blackbox.parse_blackbox_mode(None, env={'RECORD_ROSBAG': 'true'}) == 'always'
    assert blackbox.parse_blackbox_mode(None, env={'RECORD_ROSBAG': 'false'}) == 'off'
    assert blackbox.parse_blackbox_mode(None, env={'RECORD_ROSBAG': 'ring'}) == 'ring'
    assert blackbox.parse_blackbox_mode('off', env={'RECORD_ROSBAG': 'true'}) == 'off'
    assert blackbox.parse_blackbox_mode('always', env={'RECORD_ROSBAG': 'false'}) == 'always'
    with pytest.raises(ValueError):
        blackbox.parse_blackbox_mode('bogus')


def test_default_mcap_command_excludes_raw_images_and_keeps_core_topics(tmp_path):
    cmd = blackbox.build_ros2_bag_cmd(
        tmp_path / 'bag',
        mode='ring',
        ring_window_s=45.0,
        extra_topics=['/agc/air/nadir/depth', '/agc/air/nadir/seg/labels_map', '/custom/diag'],
    )
    assert cmd[:4] == ['ros2', 'bag', 'record', '-s']
    assert cmd[4] == 'mcap'
    assert '--use-sim-time' in cmd
    # Do not subscribe with default RELIABLE before the PX4 writers offer BEST_EFFORT.
    assert '--include-unpublished-topics' not in cmd
    assert '-d' in cmd
    # Jazzy CLI 约束：--topics 白名单不得混用 --exclude-regex / --exclude-topic-types
    assert '--exclude-topic-types' not in cmd
    assert '--exclude-regex' not in cmd

    topics_idx = cmd.index('--topics')
    topics = cmd[topics_idx + 1:]
    for raw in blackbox.EXCLUDED_RAW_IMAGE_TOPICS:
        assert raw not in topics, '默认录包不得包含高带宽原始传感器话题：%s' % raw
    for heavy in blackbox.OPTIONAL_HEAVY_TOPICS:
        assert heavy not in topics, '默认录包不得包含重型足迹点云：%s' % heavy
    assert '/agc/obstacle_footprints' not in blackbox.DEFAULT_RECORD_TOPICS
    for required in (
        '/clock',
        '/agc/task/state',
        '/agc/ground/cmd_vel',
        '/agc/ground/safety_status',
        '/fmu/out/vehicle_odometry',
        '/fmu/in/trajectory_setpoint',
        '/px4_1/fmu/out/vehicle_odometry',
        '/agc/obstacles',
        '/agc/map/source_status',
        '/agc/map/valid',
        '/custom/diag',
    ):
        assert required in topics

    # 显式开启 include_footprints=True 时才纳入 /agc/obstacle_footprints
    fp_cmd = blackbox.build_ros2_bag_cmd(
        tmp_path / 'fp_bag',
        mode='ring',
        include_footprints=True,
    )
    assert '/agc/obstacle_footprints' in fp_cmd[fp_cmd.index('--topics') + 1:]

    # 全话题兜底模式下必须同时启用 --all-topics 与 --exclude-topic-types / --exclude-regex（默认也排除足迹点云）
    all_cmd = blackbox.build_ros2_bag_cmd(
        tmp_path / 'all_bag',
        mode='always',
        record_all_except_raw=True,
    )
    assert '--all-topics' in all_cmd
    assert '--exclude-topic-types' in all_cmd
    assert 'sensor_msgs/msg/Image' in all_cmd
    assert '--exclude-regex' in all_cmd
    assert 'obstacle_footprints' in all_cmd[all_cmd.index('--exclude-regex') + 1]


def test_snapshot_ring_backend_command_uses_snapshot_mode(tmp_path):
    cmd = blackbox.build_ros2_bag_cmd(
        tmp_path / 'snap_bag',
        mode='ring',
        ring_backend='snapshot',
        max_cache_size=32 * 1024 * 1024,
    )
    assert '--snapshot-mode' in cmd
    assert '--max-cache-size' in cmd
    assert '-d' not in cmd


@pytest.mark.parametrize(('kwargs', 'expected_persist', 'expected_reason'), [
    ({'terminal_state': 'TRACKING_SUCCESS', 'classification': 'mission', 'exit_code': 0}, False, None),
    ({'terminal_state': 'INFRA_FAILURE'}, True, 'INFRA_FAILURE'),
    ({'classification': 'infra'}, True, 'INFRA_FAILURE'),
    ({'terminal_state': 'MISSION_FAILED'}, True, 'MISSION_FAILED'),
    ({'terminal_state': 'ABORTED'}, True, 'EMERGENCY_STOP'),
    ({'reason_code': 'STOP_EMERGENCY_COLLISION'}, True, 'EMERGENCY_STOP'),
    ({'summary_doc': {'safety_status': {'state_counts': {'BUDGET_EXCEEDED': 2}}}}, True, 'BUDGET_EXCEEDED'),
    ({'summary_doc': {'safety_status': {'state_counts': {'STOP_EMERGENCY': 1}}}}, True, 'EMERGENCY_STOP'),
])
def test_ring_bag_trigger_matrix(kwargs, expected_persist, expected_reason):
    persist, reasons = blackbox.should_persist_ring_bag(**kwargs)
    assert persist is expected_persist
    if expected_reason is not None:
        assert expected_reason in reasons


def test_parse_safety_status_triggers_json_and_text():
    assert blackbox.parse_safety_status_triggers('{"state":"OK","dt_ms":1.2}') == []
    assert blackbox.parse_safety_status_triggers('{"state":"BUDGET_EXCEEDED","dt_ms":12.4}') == ['BUDGET_EXCEEDED']
    assert blackbox.parse_safety_status_triggers('{"state":"STOP_EMERGENCY"}') == ['EMERGENCY_STOP']
    assert blackbox.parse_safety_status_triggers('EMERGENCY_STOP due to obstacle') == ['EMERGENCY_STOP']


def test_ring_segment_pruning_and_metadata_rewrite(tmp_path):
    bag_dir = tmp_path / 'ep_ring'
    bag_dir.mkdir()
    now = time.time()
    files_meta = []
    rel_paths = []
    for i in range(8):
        name = 'ep_ring_%d.mcap' % i
        p = bag_dir / name
        p.write_bytes(b'MCAP' + bytes([i]) * 16)
        mtime = now - (7 - i) * 10.0
        os.utime(p, (mtime, mtime))
        rel_paths.append(name)
        files_meta.append({
            'path': name,
            'starting_time': {'nanoseconds_since_epoch': i * 10_000_000_000},
            'duration': {'nanoseconds': 10_000_000_000},
            'message_count': 100,
        })
    meta = {
        'rosbag2_bagfile_information': {
            'version': 9,
            'storage_identifier': 'mcap',
            'relative_file_paths': rel_paths,
            'files': files_meta,
            'starting_time': {'nanoseconds_since_epoch': 0},
            'duration': {'nanoseconds': 80_000_000_000},
            'message_count': 800,
        }
    }
    (bag_dir / 'metadata.yaml').write_text(yaml.safe_dump(meta), encoding='utf-8')

    removed = blackbox.prune_ring_segments(
        bag_dir, ring_window_s=30.0, segment_duration_s=10, keep_active_newest=False
    )
    assert len(removed) >= 4
    kept = [p.name for p in blackbox.list_mcap_segments(bag_dir)]
    assert kept[-1] == 'ep_ring_7.mcap'
    assert 'ep_ring_0.mcap' not in kept

    rewritten = blackbox.rewrite_mcap_metadata(bag_dir)
    info = rewritten['rosbag2_bagfile_information']
    assert info['relative_file_paths'] == kept
    assert len(info['files']) == len(kept)
    assert info['message_count'] == len(kept) * 100
    assert info['duration']['nanoseconds'] == len(kept) * 10_000_000_000


def test_ring_pruning_is_immune_to_low_and_high_rtf_wall_clock_drift(tmp_path):
    now = time.time()

    # 低 RTF (0.3x)：每 10s 仿真段耗时 33s 墙钟，30s 窗应保留 3 满段 + 1 活跃段 = 4 段，不得因墙钟超时误删
    low_rtf = tmp_path / 'low_rtf'
    low_rtf.mkdir()
    for i in range(4):
        p = low_rtf / ('seg_%d.mcap' % i)
        p.write_bytes(b'MCAP')
        mt = now - (3 - i) * 33.0
        os.utime(p, (mt, mt))
    removed_low = blackbox.prune_ring_segments(
        low_rtf, ring_window_s=30.0, segment_duration_s=10, keep_active_newest=True
    )
    assert removed_low == []
    assert len(blackbox.list_mcap_segments(low_rtf)) == 4

    # 高 RTF (5.0x)：8 段墙钟间隔仅 1s（全部落在墙钟 30s 内），仍必须按 max_keep=4 严格裁剪防堆积
    high_rtf = tmp_path / 'high_rtf'
    high_rtf.mkdir()
    for i in range(8):
        p = high_rtf / ('seg_%d.mcap' % i)
        p.write_bytes(b'MCAP')
        mt = now - (7 - i) * 1.0
        os.utime(p, (mt, mt))
    removed_high = blackbox.prune_ring_segments(
        high_rtf, ring_window_s=30.0, segment_duration_s=10, keep_active_newest=True
    )
    assert removed_high == ['seg_0.mcap', 'seg_1.mcap', 'seg_2.mcap', 'seg_3.mcap']
    assert [p.name for p in blackbox.list_mcap_segments(high_rtf)] == [
        'seg_4.mcap', 'seg_5.mcap', 'seg_6.mcap', 'seg_7.mcap'
    ]


def _make_fake_ulog(path: Path, start_us: int, *, sys_name: str = 'PX4') -> None:
    header = blackbox.ULOG_HEADER_MAGIC + bytes([1]) + struct.pack('<Q', start_us)
    key = ('char[%d] sys_name' % len(sys_name)).encode('ascii')
    info_payload = bytes([len(key)]) + key + sys_name.encode('ascii')
    info_msg = struct.pack('<HB', len(info_payload), ord('I')) + info_payload
    path.write_bytes(header + info_msg)


def test_ulog_header_and_mcap_timeline_offset_alignment(tmp_path):
    bag_dir = tmp_path / 'bags' / 'ep'
    bag_dir.mkdir(parents=True)
    (bag_dir / 'ep_0.mcap').write_bytes(b'MCAP')
    meta = {
        'rosbag2_bagfile_information': {
            'version': 9,
            'storage_identifier': 'mcap',
            'relative_file_paths': ['ep_0.mcap'],
            'files': [{
                'path': 'ep_0.mcap',
                'starting_time': {'nanoseconds_since_epoch': 15_250_000_000},
                'duration': {'nanoseconds': 20_000_000_000},
                'message_count': 42,
            }],
            'starting_time': {'nanoseconds_since_epoch': 15_250_000_000},
            'duration': {'nanoseconds': 20_000_000_000},
            'message_count': 42,
        }
    }
    (bag_dir / 'metadata.yaml').write_text(yaml.safe_dump(meta), encoding='utf-8')

    own_ulg = tmp_path / 'own.ulg'
    tgt_ulg = tmp_path / 'target.ulg'
    _make_fake_ulog(own_ulg, 12_000_000)
    _make_fake_ulog(tgt_ulg, 13_500_000)

    hdr = blackbox.parse_ulog_header(own_ulg)
    assert hdr['valid'] is True
    assert hdr['start_timestamp_s'] == pytest.approx(12.0)
    assert hdr['info']['sys_name'] == 'PX4'

    align = blackbox.compute_timeline_alignment(
        bag_dir,
        {
            'count': 2,
            'vehicles': {
                'own': {'role': 'own', 'archived_path': str(own_ulg)},
                'target': {'role': 'target', 'archived_path': str(tgt_ulg)},
            },
        },
        probe_clock=False,
    )
    assert align['ros_clock_ref_s'] == pytest.approx(15.25)
    assert align['ros_clock_source'] == 'mcap_metadata_sim_time'
    assert align['vehicles']['own']['ulog_to_ros_offset_s'] == pytest.approx(3.25)
    assert align['vehicles']['target']['ulog_to_ros_offset_s'] == pytest.approx(1.75)
    assert align['own_vs_target_ulog_offset_s'] == pytest.approx(-1.5)


def test_collect_dual_px4_ulogs_isolated_root_filters_stale_and_picks_latest(tmp_path):
    px4_root = tmp_path / 'px4'
    now = time.time()
    own_dir = px4_root / 'instance_0' / 'log' / '2026-11-29'
    tgt_dir = px4_root / 'instance_1' / 'log' / '2026-11-29'
    own_dir.mkdir(parents=True)
    tgt_dir.mkdir(parents=True)

    stale = own_dir / '00_00_01.ulg'
    stale.write_bytes(b'ULog-stale')
    os.utime(stale, (now - 300, now - 300))

    own_old = own_dir / '10_00_01.ulg'
    own_old.write_bytes(b'ULog-own-old')
    os.utime(own_old, (now + 1, now + 1))

    own_new = own_dir / '10_00_05.ulg'
    own_new.write_bytes(b'ULog-own-new')
    os.utime(own_new, (now + 5, now + 5))

    tgt_new = tgt_dir / '10_00_06.ulg'
    tgt_new.write_bytes(b'ULog-target-new')
    os.utime(tgt_new, (now + 6, now + 6))

    dest = tmp_path / 'run' / 'px4_logs'
    report = blackbox.collect_px4_ulogs(dest, px4_run_root=px4_root, wall_start_unix_s=now)
    assert report['count'] == 2
    assert set(report['vehicles'].keys()) == {'own', 'target'}
    assert Path(report['vehicles']['own']['archived_path']).read_bytes() == b'ULog-own-new'
    assert Path(report['vehicles']['target']['archived_path']).read_bytes() == b'ULog-target-new'
    assert report['vehicles']['own']['sha256']
    assert report['vehicles']['target']['sha256']


def test_plotjuggler_layout_template_is_valid_xml_with_joint_curves(tmp_path):
    layout = blackbox.PLOTJUGGLER_LAYOUT_PATH
    assert layout.is_file(), '缺少标准 PlotJuggler 布局模板：%s' % layout
    tree = ET.parse(layout)
    curves = {elem.attrib.get('name', '') for elem in tree.iter('curve')}
    assert '/clock/clock/sec' in curves
    assert '/agc/ground/cmd_vel/twist/linear/x' in curves
    assert '/agc/ground/safety_status/code' in curves
    assert any(c.startswith('/fmu/out/vehicle_odometry/') for c in curves)
    assert any(c.startswith('/fmu/in/trajectory_setpoint/') for c in curves)
    assert any(c.startswith('vehicle_local_position/') for c in curves)

    manifest_info = blackbox.write_blackbox_manifest(
        tmp_path / 'run_bundle',
        bag_report={'persisted': True, 'bag_dir': str(tmp_path / 'bags' / 'ep'),
                    'mcap_files': ['ep_0.mcap'], 'total_bytes': 128},
        ulog_report={'count': 2, 'vehicles': {}},
        scene='s08',
        seed=42,
        terminal_state='MISSION_FAILED',
    )
    manifest_doc = json.loads(Path(manifest_info['manifest_path']).read_text(encoding='utf-8'))
    assert manifest_doc['schema'] == 'agc-blackbox-manifest-v1'
    assert Path(manifest_doc['plotjuggler']['layout_copy']).is_file()
    assert 'plotjuggler --layout' in manifest_doc['plotjuggler']['open_command']


# --------------------------------------------------------------------------------------
# P0-4：编译期告警与 Sanitizer 门禁契约
# --------------------------------------------------------------------------------------

def test_colcon_sanitizer_mixin_declares_strict_warnings_asan_ubsan_and_tsan():
    assert check_sanitizers.MIXIN_FILE.is_file()
    doc = yaml.safe_load(check_sanitizers.MIXIN_FILE.read_text(encoding='utf-8'))
    build = doc['build']
    for name in ('strict-warnings', 'asan-ubsan', 'tsan'):
        assert name in build
        cmake_args = build[name]['cmake-args']
        assert '-DAGC_STRICT_WARNINGS=ON' in cmake_args
    assert '-DAGC_SANITIZER=asan-ubsan' in build['asan-ubsan']['cmake-args']
    assert '-DAGC_SANITIZER=tsan' in build['tsan']['cmake-args']


@pytest.mark.parametrize('pkg', check_sanitizers.CORE_CPP_PACKAGES)
def test_core_cpp_packages_support_warnings_and_sanitizers_in_cmake(pkg):
    cmake = (ROOT / 'src' / pkg / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert 'AGC_STRICT_WARNINGS' in cmake
    assert '-Wall -Wextra -Wshadow' in cmake
    assert 'AGC_SANITIZER' in cmake
    assert '-fsanitize=address,undefined' in cmake
    assert '-fsanitize=thread' in cmake


def test_sanitizer_gate_commands_and_env_are_isolated_from_main_build():
    for mode in ('asan-ubsan', 'tsan'):
        dirs = check_sanitizers.workspace_dirs(mode)
        assert dirs['build'].parent.name == 'build_san'
        assert dirs['install'].parent.name == 'install_san'
        bcmd = check_sanitizers.build_colcon_build_cmd(mode)
        assert '--mixin-files' in bcmd
        assert mode in bcmd
        assert set(check_sanitizers.CORE_CPP_PACKAGES).issubset(set(bcmd))

    tcmd_tsan = check_sanitizers.build_colcon_test_cmd('tsan')
    if platform.system() == 'Linux':
        assert tcmd_tsan[0] == 'setarch'
        assert '-R' in tcmd_tsan

    asan_env = check_sanitizers.sanitizer_env('asan-ubsan', base_env={})
    assert 'detect_leaks=1' in asan_env['ASAN_OPTIONS']
    assert 'halt_on_error=1' in asan_env['UBSAN_OPTIONS']
    tsan_env = check_sanitizers.sanitizer_env('tsan', base_env={})
    assert 'halt_on_error=1' in tsan_env['TSAN_OPTIONS']

    warn_summary = check_sanitizers.summarize_compiler_warnings(
        '/home/chen/AGC/src/agc_task/src/a.cpp:12:5: warning: declaration of x shadows [-Wshadow]\n'
        '/home/chen/AGC/src/agc_perception/test/t.cpp:9:5: warning: character constant too long for its type\n'
        '/opt/ros/jazzy/include/rclcpp/node.hpp:9:1: warning: unused param [-Wunused-parameter]\n'
    )
    assert warn_summary['total_warnings'] == 3
    assert warn_summary['agc_source_warnings'] == 2
    assert warn_summary['by_flag'] == {
        '(unflagged)': 1, '-Wshadow': 1, '-Wunused-parameter': 1
    }


def test_sanitizer_warning_ratchet_colcon_ignore_and_tsan_probe(tmp_path):
    import inspect
    sig = inspect.signature(check_sanitizers.run_mode)
    assert sig.parameters['fail_on_agc_warnings'].default is True

    markers = check_sanitizers.ensure_colcon_ignore_markers(root=tmp_path)
    assert len(markers) == 3
    for m in markers:
        assert m.name == 'COLCON_IGNORE' and m.is_file()

    # 仓库 .gitignore 必须覆盖 build_san/install_san/log_san
    gi = (ROOT / '.gitignore').read_text(encoding='utf-8')
    for entry in ('/build_san/', '/install_san/', '/log_san/'):
        assert entry in gi

    # task_manager TSan 红灯压测探针已注册进 agc_task CMakeLists
    probe = ROOT / 'src' / 'agc_task' / 'test' / 'test_task_manager_concurrency_probe.py'
    assert probe.is_file()
    cmake = (ROOT / 'src' / 'agc_task' / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert 'task_manager_concurrency_probe' in cmake


def test_run_smoke_exposes_sanitizers_optional_group():
    names = [g[0] for g in run_smoke.OPTIONAL_GROUPS]
    assert 'sanitizers' in names
