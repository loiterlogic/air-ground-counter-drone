#!/usr/bin/env python3
"""AGC P0-1 标准性能基线采集脚本。

在代表场景（默认 `dense_map` 与 `s08`）与模式（`headless` / `gui`）下采集：
  * 宿主机环境与硬件渲染预检 + `ogre2.log` 逐 run 渲染器证据；
  * Gazebo Server `gz stats`（RTF / 物理步 / 传感器消融对比）；
  * 关键进程 CPU% 与 RSS MB（`gz_server` / `gz_gui` / `ros_gz_bridge` /
    `nadir_projection` / `map_adapter` / `ground_safety_filter` / 2×PX4 / 2×MicroXRCEAgent）；
  * DDS 话题吞吐量 MB/s 与 Hz（深度图、足迹点云、LiDAR、全部栅格图）；
  * `agc_world.sdf` 物理碰撞审计。

产物落点：`experiments/perf-baseline/<timestamp>/{baseline.json, summary.md}`（网页工作台自动读取）。

用法：
  # 校验矩阵与环境（不启仿真）
  python3 scripts/tools/perf_baseline.py --dry-run

  # 附着到当前已在运行的仿真采样 20 s 并写基线
  python3 scripts/tools/perf_baseline.py --attach --sample-s 20 --scenario dense_map --mode headless

  # 跑标准矩阵（默认 dense_map + s08 × headless + gui）
  python3 scripts/tools/perf_baseline.py --scenarios dense_map,s08 --modes headless,gui --sample-s 25

  # 带传感器消融（对比物理步 vs 相机/LiDAR 开销）
  python3 scripts/tools/perf_baseline.py --scenarios s08 --modes headless --ablations all_sensors,no_camera
"""

import argparse
import json
import math
import os
from pathlib import Path
import platform
import random
import signal
import statistics
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))
sys.path.insert(0, str(ROOT / 'scripts' / 'tools'))

import gui_renderer_evidence as gre  # noqa: E402
import perf_profile as pp  # noqa: E402


SCENARIO_SPECS = {
    'dense_map': {
        'label': 'dense_map（密障碍压力图，dense_scene）',
        'scene': 'dense_scene',
        'map': 'dense_map',
        'extra_args': ['--spawn-verify-timeout', '180', '--reset-timeout', '240'],
    },
    's08': {
        'label': 's08 / custom（标准场站跟踪场景，yard）',
        'scene': 'custom',
        'map': 'yard',
        'extra_args': [],
    },
    'sparse_map': {
        'label': 'sparse_map（稀疏障碍绕行，sparse_scene）',
        'scene': 'sparse_scene',
        'map': 'sparse_map',
        'extra_args': [],
    },
    'yard': {
        'label': 'yard（工业场站主场景，custom）',
        'scene': 'custom',
        'map': 'yard',
        'extra_args': [],
    },
}

ABLATION_SPECS = {
    'all_sensors': {
        'label': '全传感器（相机 + LiDAR）',
        'extra_args': [],
    },
    'no_camera': {
        'label': '关机载相机（gz_agc_x500，保持整套地面栈，消融深度/分割渲染开销）',
        'extra_args': ['--px4-sim-model', 'gz_agc_x500'],
    },
    'no_lidar': {
        'label': '关车载 LiDAR（--no-car-lidar，保持整套地面车物理/规划/安全栈，干净消融 GPU LiDAR）',
        'extra_args': ['--no-car-lidar'],
    },
    'no_sensors': {
        'label': '关相机与 LiDAR（gz_agc_x500 + --no-car-lidar，保持整套地面栈纯物理基线）',
        'extra_args': ['--px4-sim-model', 'gz_agc_x500', '--no-car-lidar'],
    },
    'air_only': {
        'label': '仅空中栈（--entities air，无地面车/规划/安全层，仅作对照）',
        'extra_args': ['--entities', 'air'],
    },
}


def _stat_summary(values):
    nums = [float(v) for v in values if v is not None]
    if not nums:
        return {'mean': None, 'p95': None, 'max': None, 'min': None, 'n': 0}
    ordered = sorted(nums)
    p95_idx = min(len(ordered) - 1, int(round(0.95 * (len(ordered) - 1))))
    return {
        'mean': round(statistics.mean(ordered), 3),
        'p95': round(ordered[p95_idx], 3),
        'max': round(ordered[-1], 3),
        'min': round(ordered[0], 3),
        'n': len(ordered),
    }


def _positive_finite(raw):
    value = float(raw)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('需要有限正数')
    return value


def _nonnegative_finite(raw):
    value = float(raw)
    return value if value == 0 else _positive_finite(raw)


def _sim_rtf(raw):
    return raw if raw == 'auto' else _nonnegative_finite(raw)


_EXPERIMENT_FLAGS = {
    'nadir_camera_type': '--nadir-camera-type', 'nadir_resolution': '--nadir-resolution',
    'nadir_update_rate_hz': '--nadir-update-rate-hz', 'enable_shadows': '--enable-shadows',
    'sim_rtf': '--sim-rtf', 'step_mode': '--step-mode',
    'px4_graph_stable_hold_s': '--px4-graph-stable-hold-s',
    'air_odom_window_s': '--air-odom-window-s',
}


def _build_run_argv(scenario_key, mode, ablation, duration_s, gui_render_backend, experiment=None):
    spec = SCENARIO_SPECS[scenario_key]
    ab_spec = ABLATION_SPECS[ablation]
    argv = [
        str(ROOT / 'run_demo.sh'),
        '--scene', spec['scene'],
        '--duration', str(int(duration_s)),
        '--headless' if mode == 'headless' else '--gui',
    ]
    if spec['map']:
        argv.extend(['--map', spec['map']])
    if mode == 'gui' and gui_render_backend:
        argv.extend(['--gui-render-backend', gui_render_backend])
    argv.extend(spec['extra_args'])
    argv.extend(ab_spec['extra_args'])
    for key, flag in _EXPERIMENT_FLAGS.items():
        value = (experiment or {}).get(key)
        if value is not None:
            argv.extend([flag, str(value)])
    if (experiment or {}).get('enable_nadir_seg'):
        argv.append('--enable-nadir-seg')
    # --allow-software-render 由子进程环境透传；run_demo.sh 顶层无此开关。
    return argv


def sample_live_window(duration_s=20.0, interval_s=1.0, world='agc_world',
                       use_ros=True, stop_fn=None, root_pid=None, rss_warn_mb=None,
                       perf_profile_s=0.0, perf_out_dir=None,
                       perf_targets=('gz_server', 'ground_safety_filter')):
    """常规采样完成后，再独立运行 perf 热点采样。"""
    profiler = pp.ProcessProfiler(root_pid=root_pid)
    meter = pp.DdsBandwidthMeter(window_s=max(3.0, duration_s), observe_nadir=True)
    timing_meter = pp.NodeTimingMeter()
    rclpy_mod = None
    node = None
    attached_topics = []
    attached_timing_topics = []
    if use_ros:
        try:
            demo_dir = str(ROOT / 'scripts' / 'demo')
            if demo_dir not in sys.path:
                sys.path.insert(0, demo_dir)
            try:
                import dds_transport  # noqa: E402
                dds_transport.apply(os.environ)
            except Exception:  # noqa: BLE001
                pass
            import rclpy
            from rclpy.node import Node
            if not rclpy.ok():
                rclpy.init()
            rclpy_mod = rclpy
            node = Node('agc_perf_baseline_meter')
            attached_topics = meter.attach(node)
            attached_timing_topics = timing_meter.attach(node)
        except Exception:  # noqa: BLE001
            node = None
            rclpy_mod = None

    proc_cpu_series = {key: [] for key, _ in pp.PROCESS_BUCKETS}
    proc_rss_series = {key: [] for key, _ in pp.PROCESS_BUCKETS}
    proc_rss_hwm = {key: [] for key, _ in pp.PROCESS_BUCKETS}
    proc_counts = {key: 0 for key, _ in pp.PROCESS_BUCKETS}
    total_cpu_series = []
    total_rss_series = []
    gz_rtf_series = []
    last_gz_stats = None

    def record_processes(snap):
        totals = snap['totals']
        if totals['count'] and snap['cpu_ready']:
            total_cpu_series.append(totals['cpu_pct'])
        if totals['count'] and totals['rss_count'] == totals['count']:
            total_rss_series.append(totals['rss_mb'])
        for row in snap['processes']:
            k = row['key']
            proc_counts[k] = max(proc_counts[k], row['count'])
            if row['count'] and snap['cpu_ready']:
                proc_cpu_series[k].append(row['cpu_pct'])
            if row['count'] and row['rss_count'] == row['count']:
                proc_rss_series[k].append(row['rss_mb'])
            if row['rss_hwm_mb_max'] is not None:
                proc_rss_hwm[k].append(row['rss_hwm_mb_max'])

    started = time.monotonic()
    deadline = started + float(duration_s)
    next_tick = started + float(interval_s)
    record_processes(profiler.sample())
    ended_early = False
    try:
        while time.monotonic() < deadline:
            if stop_fn and stop_fn():
                ended_early = True
                break
            if node is not None and rclpy_mod is not None:
                # 连续快速排空就绪回调，避免高频 DDS 话题（10-30 Hz × 15 路）在采样循环里积压
                rclpy_mod.spin_once(node, timeout_sec=0.01)
            else:
                time.sleep(0.05)
            now = time.monotonic()
            if now < next_tick or now >= deadline:
                continue
            next_tick = now + float(interval_s)
            record_processes(profiler.sample())
            gz_s = pp.probe_gz_stats(world=world, timeout_s=min(1.2, deadline - now))
            if gz_s:
                last_gz_stats = gz_s
                rtf = gz_s.get('real_time_factor')
                if rtf is not None and math.isfinite(rtf):
                    gz_rtf_series.append(rtf)
        if not ended_early and not (stop_fn and stop_fn()):
            record_processes(profiler.sample())
        else:
            ended_early = True
        dds = meter.snapshot()
        nadir_frames = meter.nadir.snapshot()
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if rclpy_mod is not None:
            try:
                if rclpy_mod.ok():
                    rclpy_mod.shutdown()
            except Exception:  # noqa: BLE001
                pass

    def current_pids():
        return {row['key']: row['pids'] for row in profiler.sample()['processes']}

    node_timings = timing_meter.snapshot()
    processes = []
    for key, label in pp.PROCESS_BUCKETS:
        cpu_s = _stat_summary(proc_cpu_series[key])
        rss_s = _stat_summary(proc_rss_series[key])
        processes.append({
            'key': key,
            'label': label,
            'max_count': proc_counts[key],
            'cpu_pct_mean': cpu_s['mean'],
            'cpu_pct_p95': cpu_s['p95'],
            'cpu_pct_max': cpu_s['max'],
            'rss_mb_mean': rss_s['mean'],
            'rss_mb_max': rss_s['max'],
            'process_rss_hwm_mb_max': max(proc_rss_hwm[key], default=None),
        })

    rtf_stats = _stat_summary(gz_rtf_series)
    tot_cpu_stats = _stat_summary(total_cpu_series)
    tot_rss_stats = _stat_summary(total_rss_series)
    rss_peak = tot_rss_stats['max']
    result = {
        'sample_window_s': float(duration_s),
        'sample_status': 'partial' if ended_early else 'complete',
        'attached_dds_topics': len(attached_topics),
        'attached_timing_topics': len(attached_timing_topics),
        'rtf_mean': rtf_stats['mean'],
        'rtf_p95': rtf_stats['p95'],
        'rtf_min': rtf_stats['min'],
        'gz_stats_last': last_gz_stats,
        'total_cpu_pct': tot_cpu_stats['mean'],
        'total_cpu_p95': tot_cpu_stats['p95'],
        'total_rss_mb': tot_rss_stats['mean'],
        'total_rss_peak_mb': rss_peak,
        'rss_peak': {
            'status': ('unavailable' if rss_peak is None else 'partial' if ended_early else 'ok'),
            'method': 'max_sampled_sum_of_classified_process_VmRSS',
            'n': tot_rss_stats['n'], 'threshold_mb': rss_warn_mb,
            'alert': 'WARN' if rss_warn_mb is not None and rss_peak is not None
            and rss_peak > rss_warn_mb else None,
        },
        'nadir_frames': nadir_frames,
        'processes': processes,
        'dds_total_mb_s': dds['total_mb_s'],
        'dds_by_category_mb_s': dds['by_category_mb_s'],
        'dds_topics': dds['topics'],
        'node_timings': node_timings,
    }
    if perf_profile_s > 0 and perf_out_dir is not None:
        result['perf_hotspots'] = (
            {'status': pp.SKIP, 'hint': '仿真已退出', 'targets': {}}
            if stop_fn and stop_fn() else pp.capture_perf_hotspots(
                current_pids(), duration_s=perf_profile_s, out_dir=perf_out_dir, targets=perf_targets,
            )
        )
    return result


def _wait_for_task_ready(proc, log_path, timeout_s=120.0):
    """Wait for this demo's boot event, not merely Gazebo/process existence."""
    deadline = time.monotonic() + float(timeout_s)
    marker = b'[boot stage=task state=ready '
    # Read incrementally. Keep the overlap so a write split at EOF cannot lose the marker.
    with log_path.open('rb') as fh:
        suffix = b''
        while time.monotonic() < deadline and proc.poll() is None:
            chunk = fh.read(65536)
            if chunk:
                block = suffix + chunk
                if marker in block:
                    return True
                suffix = block[-(len(marker) - 1):]
            else:
                time.sleep(min(0.1, max(0, deadline - time.monotonic())))
    return False


def read_startup_metrics(path):
    """Only a passed startup segment is a valid latency sample."""
    result = {'status': 'unavailable', 'path': str(path) if path else None,
              'runtime_ready_wall_s': None, 'task_start_wall_s': None, 'failure': None}
    if path is None:
        result['detail'] = 'attach 未启动本次运行，未归属启动时间线'
        return result
    try:
        doc = json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, UnicodeError, ValueError):
        result['detail'] = '启动时间线缺失或无法解析'
        return result
    if not isinstance(doc, dict) or doc.get('schema') != 'startup-timeline-v1':
        result['detail'] = '启动时间线 schema 不支持'
        return result
    result['failure'] = doc.get('failure')
    for segment, key in (('bringup', 'runtime_ready_wall_s'), ('start_transaction', 'task_start_wall_s')):
        row = doc.get(segment)
        if not isinstance(row, dict) or row.get('outcome') != 'passed':
            continue
        value = row.get('elapsed_wall_s')
        if type(value) in (int, float) and 0 <= value <= 1e9:
            result[key] = value
    count = sum(result[key] is not None for key in ('runtime_ready_wall_s', 'task_start_wall_s'))
    result['status'] = ('unavailable', 'partial', 'ok')[count]
    return result


def _stop_process_group(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except OSError:
        pass
    try:
        proc.wait(timeout=20)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except OSError:
            pass
        proc.wait(timeout=5)


def run_entry(scenario_key, mode, ablation, *, sample_s, warmup_timeout_s,
              gui_render_backend, out_dir, dry_run=False, experiment=None,
              rss_warn_mb=None, allow_software_render=False,
              perf_profile_s=0.0, perf_targets=('gz_server', 'ground_safety_filter')):
    # perf 对每个目标串行采样，预留采证时间；不把 tracing 算进常规采样统计。
    argv = _build_run_argv(
        scenario_key, mode, ablation,
        duration_s=math.ceil(warmup_timeout_s + sample_s + perf_profile_s * len(perf_targets)
                             + 45),
        gui_render_backend=gui_render_backend, experiment=experiment,
    )
    entry = {
        'scenario': scenario_key,
        'scenario_label': SCENARIO_SPECS[scenario_key]['label'],
        'mode': mode,
        'ablation': ablation,
        'ablation_label': ABLATION_SPECS[ablation]['label'],
        'argv': argv,
        'experiment_requested': experiment or {},
        'single_isolation': 'off',  # 外部 DDS/Gazebo 探针须与 demo 同一命名空间
        'status': 'dry_run' if dry_run else 'pending',
        'renderer': None,
        'renderer_evidence': None,
    }
    if dry_run:
        return entry

    ogre_snap = gre.snapshot() if mode == 'gui' else None
    name = '%s_%s_%s' % (scenario_key, mode, ablation)
    run_tag = name + '-' + uuid.uuid4().hex
    log_path = out_dir / (run_tag + '.log')
    perf_dir = out_dir / 'perf' / run_tag
    timeline_path = (out_dir / 'startup' / run_tag / 'metrics' / 'startup_timeline.json').resolve()
    env = dict(os.environ, AGC_STARTUP_TIMELINE_PATH=str(timeline_path), AGC_SINGLE_ISOLATION='off')
    if allow_software_render:
        env[pp.ALLOW_SOFTWARE_ENV] = '1'
    proc = None
    try:
        with log_path.open('wb') as log_fh:
            proc = subprocess.Popen(
                argv,
                cwd=str(ROOT),
                stdin=subprocess.DEVNULL,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                env=env,
            )
            ready = _wait_for_task_ready(proc, log_path, timeout_s=warmup_timeout_s)
            if not ready:
                entry['status'] = 'startup_exited' if proc.poll() is not None else 'warmup_timeout'
            else:
                metrics = sample_live_window(
                    duration_s=sample_s,
                    interval_s=min(1.0, sample_s / 2),
                    stop_fn=lambda: proc.poll() is not None,
                    root_pid=proc.pid, rss_warn_mb=rss_warn_mb,
                    perf_profile_s=perf_profile_s, perf_out_dir=perf_dir, perf_targets=perf_targets,
                )
                entry.update(metrics)
                entry['status'] = 'ok' if metrics['sample_status'] == 'complete' else 'partial'
            entry['log'] = str(log_path)
    finally:
        _stop_process_group(proc)

    # demo 退出才写时间线；不读取 current.json 或按 mtime 猜测上一份产物。
    entry['startup'] = read_startup_metrics(timeline_path)
    if ogre_snap is not None:
        ev = gre.probe(ogre_snap)
        entry['renderer'] = ev.get('renderer')
        entry['renderer_evidence'] = {
            'status': ev.get('status'),
            'renderer': ev.get('renderer'),
            'is_software': pp.is_software_renderer(ev.get('renderer')),
        }
    return entry


def render_markdown(doc):
    git_info = doc.get('git') or {}
    commit_str = git_info.get('short_commit') or 'unknown'
    if git_info.get('dirty'):
        commit_str += ' (dirty)'
    lines = [
        '# AGC P0-1 性能基线报告',
        '',
        '- **采集时间**：`%s`' % doc['captured_at'],
        '- **仓库基线**：`%s`（分支 `%s`）' % (commit_str, git_info.get('branch') or 'unknown'),
        '- **宿主机**：`%s`' % doc['host'],
        '- **启动前自检**：`%s`' % ('PASS' if doc['preflight']['ok'] else 'FAIL'),
        '',
        '## 环境与渲染自检',
        '',
        '| 检查项 | 状态 | 详情 |',
        '|---|---|---|',
    ]
    for chk in doc['preflight']['checks']:
        lines.append('| %s | `%s` | %s |' % (chk['name'], chk['status'], chk['detail']))
    lines.extend([
        '',
        '## 场景与消融汇总',
        '',
        '| 场景 | 模式 | 消融 | 状态 | RTF 均值 | 总 CPU% | RSS 均值 / 采样峰值 (MiB) | DDS (MB/s) | Safety P50/P95/P99 (ms) | Nadir P50/P95/P99 (ms) | 渲染器 |',
        '|---|---|---|---|---:|---:|---:|---:|---|---|---|',
    ])

    def _fmt_tri(stat_obj):
        if not isinstance(stat_obj, dict) or not stat_obj.get('n'):
            return '—'
        return '%.2f / %.2f / %.2f (n=%d)' % (
            stat_obj['p50'], stat_obj['p95'], stat_obj['p99'], stat_obj['n']
        )

    def fmt(v, spec='%.2f'):
        return '—' if v is None else (spec % v)

    def label(e):
        return '%s / %s / %s' % (e.get('scenario'), e.get('mode'), e.get('ablation'))

    for e in doc['entries']:
        nt = e.get('node_timings') or {}
        rss = '%s / %s' % (fmt(e.get('total_rss_mb'), '%.0f'), fmt(e.get('total_rss_peak_mb'), '%.0f'))
        if (e.get('rss_peak') or {}).get('alert') == pp.WARN:
            rss += ' **WARN** (> %g MiB)' % e['rss_peak']['threshold_mb']
        sf_b = (nt.get('ground_safety_filter') or {}).get('budget_ms')
        nd_w = (nt.get('nadir_projection') or {}).get('frame_wall_ms')
        lines.append('| %s | %s | %s | `%s` | %s | %s | %s | %s | %s | %s | %s |' % (
            e.get('scenario'), e.get('mode'), e.get('ablation'), e.get('status'),
            fmt(e.get('rtf_mean'), '%.3f'),
            fmt(e.get('total_cpu_pct'), '%.1f'),
            rss,
            fmt(e.get('dds_total_mb_s'), '%.3f'),
            _fmt_tri(sf_b),
            _fmt_tri(nd_w),
            e.get('renderer') or '—',
        ))

    runtime_entries = [e for e in doc['entries'] if 'startup' in e]
    if runtime_entries:
        lines.extend(['', '## 启动时间线', '',
                      '| 场景 / 模式 / 消融 | 状态 | 运行就绪 (墙钟 s) | 启动任务 (墙钟 s) |',
                      '|---|---|---:|---:|'])
        for e in runtime_entries:
            startup = e['startup']
            lines.append('| %s | `%s` | %s | %s |' % (
                label(e), startup['status'], fmt(startup.get('runtime_ready_wall_s')),
                fmt(startup.get('task_start_wall_s'))))

    nadir_entries = [e for e in doc['entries'] if e.get('nadir_frames')]
    if nadir_entries:
        lines.extend(['', '## DDS 实收下视深度帧', '',
                      '| 场景 / 模式 / 消融 | 分辨率 | 帧数 | 仿真 Hz | 墙钟 Hz |',
                      '|---|---|---:|---:|---:|'])
        for e in nadir_entries:
            nadir = e['nadir_frames']
            resolutions = ', '.join('%dx%d' % (r['width'], r['height']) for r in nadir['resolutions'])
            lines.append('| %s | %s | %d | %s | %s |' % (
                label(e), resolutions or '—', nadir['frame_count'],
                fmt(nadir['observed_sim_hz']), fmt(nadir['observed_wall_hz'])))

    hotspot_entries = [e for e in doc['entries'] if e.get('perf_hotspots')]
    if hotspot_entries:
        lines.extend(['', '## 函数级 `perf` 热点采样', ''])
        for e in hotspot_entries:
            ph = e['perf_hotspots']
            lines.append('### %s / %s / %s（`%s`）' % (
                e.get('scenario'), e.get('mode'), e.get('ablation'), ph.get('status')))
            if ph.get('hint'):
                lines.append('- %s' % ph['hint'])
            for bucket, binfo in (ph.get('targets') or {}).items():
                lines.append('- **%s**（`%s`, pids=%s）' % (
                    bucket, binfo.get('status'), binfo.get('pids')))
                for row in (binfo.get('top_functions') or [])[:5]:
                    lines.append('  - `%.2f%%` `%s` (`%s`)' % (
                        row['overhead_pct'], row['symbol'], row['dso']))
    return '\n'.join(lines) + '\n'


def _number(value, floor=0, ceil=float('inf')):
    return type(value) in (int, float) and floor <= value < float('inf') and value <= ceil


def batch_evidence(task, run_id, paths, experiments, returncode):
    """Adapt the runner's termination verdict; never infer a mission result from exit status alone."""
    from batch_campaign import read_json
    from summary_schema import load_summary

    report_path, lifecycle_path, timeline_path, summary_path = paths
    result = {'outcome': 'infra', 'reason': 'runner_report_missing_or_invalid', 'returncode': returncode,
              'artifacts': {key: path.relative_to(experiments).as_posix() for key, path in zip(
                  ('runner_report', 'lifecycle', 'startup_timeline', 'summary'), paths) if path.is_file()}}
    # A startup failure still cost wall time; its timed cold bringup is not zero.
    try:
        timeline = read_json(timeline_path)
        bringup = timeline['bringup']
        if (timeline.get('schema') == 'startup-timeline-v1' and bringup.get('outcome') in ('passed', 'failed')
                and _number(bringup.get('elapsed_wall_s'))):
            result['cold_start_s'] = bringup['elapsed_wall_s']
    except (OSError, KeyError, TypeError, ValueError):
        pass

    summary = None
    try:
        parsed = load_summary(summary_path)
        launch = read_json(lifecycle_path)
        owner = launch.get('launch_instance_id')
        if (isinstance(owner, str) and len(owner) == 32 and parsed.get('launch_instance_id') == owner
                and launch.get('logger_run_id') == parsed.get('run_id') == run_id
                and type(parsed.get('seed')) is int and parsed['seed'] == task['seed']):
            summary = parsed
    except (OSError, ValueError):
        pass
    result['summary_verified'] = summary is not None
    result['summary_invalid'] = summary is None and 'summary' in result['artifacts']
    if summary:
        result['terminal_summary'] = summary.get('terminal_state_latched') is True
        for key in ('shield_infeasible_rate', 'reset_failure_rate'):
            value = summary.get(key)
            if _number(value, ceil=1):
                result[key] = value
        opportunity = summary.get('mission_opportunity_v1')
        if (isinstance(opportunity, dict) and opportunity.get('definition_version') == 'mission_opportunity_v1'
                and type(opportunity.get('episode_id')) is int and opportunity['episode_id'] == summary.get('episode_id')):
            value = opportunity.get('mission_opportunity_fraction')
            lo, hi = opportunity.get('lower_bound'), opportunity.get('upper_bound')
            if _number(lo, ceil=1) and _number(hi, ceil=1) and lo <= hi:
                if opportunity.get('status') == 'computed' and _number(value, ceil=1) and lo == hi == value:
                    result.update(mission_opportunity_fraction=value, opportunity_bounds=[lo, hi])
                elif opportunity.get('status') == 'bounded' and value is None:
                    result['opportunity_bounds'] = [lo, hi]
    try:
        report = read_json(report_path)
        episode, = report['episodes']
        if (report['run_id'], episode['scene'], episode['seed']) != (run_id, task['scene'], task['seed']):
            raise ValueError('runner receipt identity mismatch')
    except FileNotFoundError:
        result['reason'] = 'runner_report_missing'
        return result
    except (OSError, KeyError, TypeError, ValueError):
        result['reason'] = 'runner_report_invalid'
        return result

    terminal = episode.get('terminal_state')
    result.update(reason=episode.get('outcome_class'), terminal=terminal,
                  terminal_reason=episode.get('reason_code'), sim_s=episode.get('sim_elapsed_s'))
    if returncode not in (None, 0, 1):
        result['reason'] = 'runner_exit_nonstandard'
    elif episode.get('unsupported') is True:
        result.update(outcome='unsupported', reason='unsupported')
    elif episode.get('classification') != 'mission':
        result['reason'] = result.get('reason') or 'runner_infra_or_unclassified'
    elif terminal == 'ABORTED':
        result.update(outcome='aborted', reason='aborted')
    elif not (summary and episode.get('layer_integrity') is True and summary.get('terminal_state') == terminal
              and summary.get('terminal_state_latched') is True):
        result['reason'] = 'mission_evidence_missing_or_unverified'
    elif terminal == 'MISSION_FAILED':
        result['outcome'] = 'mission_failure'
    elif terminal in ('CAPTURE_CONFIRMED', 'TRACKING_SUCCESS') and episode.get('counted_as_success') is True:
        result['outcome'] = 'success'
    else:
        result.update(outcome='mission_failure', reason='unexpected_mission_terminal')
    return result


def _rate(n, total, *, ci=False):
    row = {'count': n, 'N': total, 'value': n / total if total else None}
    if ci:
        row['wilson_95'] = None
        if total:
            p, z = n / total, 1.959963984540054
            center = p + z*z / (2*total)
            radius = z * math.sqrt((p*(1-p) + z*z / (4*total)) / total)
            denom = 1 + z*z / total
            row['wilson_95'] = [max(0., (center - radius) / denom), min(1., (center + radius) / denom)]
    return row


def _metric(rows, key, *, ci=False):
    samples = [r[key] for r in rows if _number(r.get(key), ceil=1)]
    row = {'N': len(samples), 'missing': len(rows) - len(samples),
           'value': statistics.fmean(samples) if samples else None}
    if ci:
        rng = random.Random(0)
        boot = sorted(statistics.fmean(rng.choices(samples, k=len(samples))) for _ in range(2000)) if len(samples) > 1 else []
        row['bootstrap_95'] = [boot[49], boot[1949]] if boot else None
    return row


_VALID = ('success', 'mission_failure')
_INFRA = ('infra', 'interrupted')


def summarize_batch(attempts, tasks):
    """Report scientific outcomes per final task and infrastructure reliability per actual attempt."""
    arms = {}
    for arm in dict.fromkeys(t['arm'] for t in tasks.values()):
        group = [a for a in attempts if tasks[a['task_id']]['arm'] == arm]
        results = [a['result'] for a in group]
        final = [a['result'] for a in group if a['final']]
        valid = [r for r in final if r['outcome'] in _VALID]
        attempted = [r for r in results if r['outcome'] != 'unsupported']
        counts = dict(planned=sum(t['arm'] == arm for t in tasks.values()), attempted=len(attempted),
                      valid_task=len(valid), success=sum(r['outcome'] == 'success' for r in valid),
                      mission_failure=sum(r['outcome'] == 'mission_failure' for r in valid),
                      infra_failure=sum(r['outcome'] in _INFRA for r in attempted),
                      aborted=sum(r['outcome'] == 'aborted' for r in attempted),
                      unsupported=sum(r['outcome'] == 'unsupported' for r in final),
                      missing_summary=sum(not r.get('summary_verified') for r in final))
        # Unknown and infrastructure slots retain [0,1]; a complete-case mean is not the arm estimate.
        slots = [r.get('opportunity_bounds', [0., 1.]) if r['outcome'] in _VALID else [0., 1.] for r in final]
        slots.extend([[0., 1.]] * (counts['planned'] - len(slots)))
        opportunity = _metric(valid, 'mission_opportunity_fraction', ci=True)
        opportunity.update(lower_bound=statistics.fmean(x[0] for x in slots),
                           upper_bound=statistics.fmean(x[1] for x in slots), planned_N=len(slots))
        opportunity['available_case_mean'] = opportunity['value']
        if opportunity['N'] != len(slots):
            opportunity.update(value=None, bootstrap_95=None)
        arms[arm] = {'counts': counts, 'success_rate': _rate(counts['success'], len(valid), ci=True),
                     'timeout_rate': _rate(sum(r['outcome'] == 'mission_failure' and r.get('terminal_reason') == 'TIMEOUT'
                                               for r in valid), len(valid)),
                     'infra_failure_rate': _rate(counts['infra_failure'], len(attempted)),
                     'missing_rate': _rate(counts['missing_summary'], counts['planned']),
                     'mission_opportunity_v1': opportunity,
                     'shield_infeasible_rate': _metric(valid, 'shield_infeasible_rate'),
                     'reset_failure_rate': _metric(attempted, 'reset_failure_rate')}
    counts = {k: sum(group['counts'][k] for group in arms.values()) for k in next(iter(arms.values()))['counts']}
    return counts, arms


def summarize_throughput(attempts, counts):
    """Aggregate simulated work and completions over makespan, not the sum of parallel worker durations."""
    def timed(a):
        start, end = a.get('started_unix_s'), a.get('ended_unix_s')
        return (a['timing_complete'] and _number(a.get('wall_s')) and _number(start) and _number(end)
                and end >= start and abs((end - start) - a['wall_s']) <= 1)

    measured = [a for a in attempts if timed(a)]
    starts, ends = [a.get('started_unix_s') for a in attempts], [a['ended_unix_s'] for a in measured]
    span = max(ends) - min(starts) if ends and all(_number(v) for v in starts) else None
    if not _number(span) or span == 0 or any(a['final'] and not timed(a) for a in attempts):
        span = None
    eligible = [a for a in attempts if a['result']['outcome'] != 'unsupported']
    startup = [(a['wall_s'], a['result']['cold_start_s']) for a in eligible
               if timed(a) and _number(a['result'].get('cold_start_s'), ceil=a['wall_s'])]
    with_sim = [a for a in eligible if _number(a['result'].get('sim_s'))]
    sim_s = math.fsum(a['result']['sim_s'] for a in with_sim)
    startup_wall, startup_s = (math.fsum(x) for x in zip(*startup)) if startup else (0., 0.)
    return {'valid_episodes_per_hour': counts['valid_task'] * 3600 / span if span else None,
            'campaign_makespan_wall_s': span, 'measured_worker_wall_s': math.fsum(a['wall_s'] for a in measured),
            'cold_start_wall_fraction': startup_s / startup_wall if startup_wall else None,
            'cold_start_wall_s': startup_s, 'cold_start_denominator_worker_wall_s': startup_wall,
            'cold_start_timed_attempts': len(startup), 'cold_start_missing_attempts': len(eligible) - len(startup),
            'aggregate_rtf': sim_s / span if span and with_sim else None, 'measured_sim_s': sim_s,
            'sim_timed_attempts': len(with_sim), 'sim_missing_attempts': len(eligible) - len(with_sim),
            'infra_failure_rate': _rate(counts['infra_failure'], counts['attempted'])['value'],
            'timed_attempts': len(measured), 'total_attempts': len(attempts),
            'notes': {'campaign_makespan_wall_s': 'first attempt start to last known final attempt completion; includes idle/recovery',
                      'cold_start_wall_fraction': 'observed cold bringup / worker wall on same measured attempts',
                      'aggregate_rtf': 'observed simulation seconds (all workers) / campaign makespan; partial if evidence missing',
                      'infra_failure_rate': 'failed or interrupted attempts / attempted, including recovered failures'}}


def publish_batch_report(queue, tasks, *, archive=False):
    """Snapshot the terminal queue exactly once; paths are relative to the shared experiments root."""
    from batch_campaign import lock, read_json, write_json, atomic_text
    with lock(queue.tx):
        if any(p for state in ('running', 'pending') for p in (queue.path / state).glob('*.json')):
            return None
        metrics = queue.run_dir / 'metrics'
        path = metrics / 'report.json'
        if path.exists():
            report = read_json(path)
        else:
            terminal = {p.stem: p for state in ('done', 'failed') for p in (queue.path / state).glob('*.json')}
            if set(terminal) != set(tasks):
                raise ValueError('queue terminal entries do not match the frozen manifest')
            attempts = []
            for task_id, entry in sorted(terminal.items()):
                ids = read_json(entry)['attempts']
                if not ids or len(set(ids)) != len(ids):
                    raise ValueError(f'invalid attempt ledger for {task_id}')
                for run_id in ids:
                    meta = queue.attempt_file(run_id)
                    row = read_json(meta)
                    row.update(task_id=task_id, final=run_id == ids[-1],
                               receipt=meta.relative_to(queue.experiments).as_posix())
                    attempts.append(row)
            if len({row['run_id'] for row in attempts}) != len(attempts):
                raise ValueError('attempt attributed to more than one task')
            counts, arms = summarize_batch(attempts, tasks)
            report = dict(schema='agc-batch-report-v1', campaign=queue.run_dir.parent.name,
                          run_id=queue.run_dir.name, counts=counts, arms=arms,
                          throughput=summarize_throughput(attempts, counts), attempts=attempts)
            metrics.mkdir(exist_ok=True)
            md = [f"# Batch: {report['campaign']}/{report['run_id']}", '',
                  '| Arm | Planned | Attempted | Valid N | Success [Wilson 95%] | Timeout | Infra | Missing summary | Opportunity [bootstrap 95%] | Shield | Reset |',
                  '|---|---:|---:|---:|---|---|---|---|---|---|---|']
            def metric(row):
                v = row['value']
                ci = row.get('wilson_95', row.get('bootstrap_95'))
                return ('—' if v is None else f'{v:.4f}') + (f' [{ci[0]:.4f}, {ci[1]:.4f}]' if ci else '') + f" (N={row['N']})"
            for arm, g in arms.items():
                c = g['counts']
                values = [metric(g[k]) for k in ('success_rate', 'timeout_rate', 'infra_failure_rate', 'missing_rate',
                                                 'mission_opportunity_v1', 'shield_infeasible_rate', 'reset_failure_rate')]
                md.append('| ' + ' | '.join(map(str, [arm, c['planned'], c['attempted'], c['valid_task'], *values])) + ' |')
            md.extend(['', *_throughput_markdown(report['throughput'])])
            atomic_text(metrics / 'report.md', '\n'.join(md) + '\n')
            write_json(path, report)  # Final commit marker, after Markdown is durable.
        if archive:
            env = dict(os.environ)
            for row in report['attempts']:
                run_id = row['run_id']
                for campaign in (report['campaign'], 'mission-eval'):
                    if (queue.experiments / campaign / run_id).is_dir():
                        subprocess.run([sys.executable, str(ROOT / 'scripts/tools/evidence_archive.py'),
                                        '--campaign', campaign, '--run-id', run_id], env=env, check=True)
            subprocess.run([sys.executable, str(ROOT / 'scripts/tools/evidence_archive.py'),
                            '--campaign', report['campaign'], '--run-id', report['run_id']], env=env, check=True)
        return report


def _throughput_markdown(throughput):
    return ['## Throughput', '', *(f'- `{k}`: {"—" if v is None else v}' for k, v in throughput.items() if k != 'notes'),
            '', *(f'- `{k}`: {v}' for k, v in throughput['notes'].items())]


def _batch_baseline(args):
    from batch_campaign import read_json, write_json, atomic_text
    source = args.batch_run / 'metrics' / 'report.json'
    report = read_json(source)
    if report.get('schema') != 'agc-batch-report-v1':
        raise ValueError('expected a finalized batch campaign report')
    throughput = summarize_throughput(report['attempts'], report['counts'])
    checks = {}
    for key, bound in (('valid_episodes_per_hour', 'min'), ('cold_start_wall_fraction', 'max'),
                       ('aggregate_rtf', 'min'), ('infra_failure_rate', 'max')):
        limit = getattr(args, f'{bound}_{key}')
        if limit is None:
            continue
        value = throughput[key]
        coverage_key = {'cold_start_wall_fraction': 'cold_start_missing_attempts', 'aggregate_rtf': 'sim_missing_attempts'}.get(key)
        measured = _number(value) and not throughput.get(coverage_key, 0)
        checks[key] = {'bound': bound, 'limit': limit, 'value': value,
                       'passed': bool(measured and (value <= limit if bound == 'max' else value >= limit))}
    out_dir = Path(args.out_dir) if args.out_dir else source.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    write_json(out_dir / 'throughput.json', dict(schema='agc-throughput-v1', source=str(source),
                                                throughput=throughput, checks=checks))
    atomic_text(out_dir / 'throughput.md', '\n'.join([*_throughput_markdown(throughput), '',
        *(f"- `{key}` {check['bound']} {check['limit']}: {'PASS' if check['passed'] else 'FAIL (bound or evidence)'}"
          for key, check in checks.items())]) + '\n')
    return 1 if any(not c['passed'] for c in checks.values()) else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description='AGC 标准性能基线或离线批次吞吐')
    ap.add_argument('--batch-run', type=Path, help='离线汇总已结批目录，不启动 ROS/GPU')
    ap.add_argument('--min-valid-episodes-per-hour', type=_nonnegative_finite)
    ap.add_argument('--max-cold-start-wall-fraction', type=_nonnegative_finite)
    ap.add_argument('--min-aggregate-rtf', type=_nonnegative_finite)
    ap.add_argument('--max-infra-failure-rate', type=_nonnegative_finite)
    ap.add_argument('--scenarios', default='dense_map,s08',
                    help='逗号分隔的场景列表（可选：%s）' % ','.join(SCENARIO_SPECS))
    ap.add_argument('--modes', default='headless,gui',
                    help='逗号分隔的运行模式（headless,gui）')
    ap.add_argument('--ablations', default='all_sensors',
                    help='逗号分隔的传感器消融项（可选：%s）' % ','.join(ABLATION_SPECS))
    ap.add_argument('--sample-s', type=_positive_finite, default=20.0, help='每组有效采样时长（秒）')
    ap.add_argument('--warmup-timeout-s', type=_positive_finite, default=120.0,
                    help='等待本次 demo 的任务启动就绪上限（秒）')
    ap.add_argument('--perf-profile-s', type=_nonnegative_finite, default=0.0,
                    help='>0 时在每组采样后追加 perf 函数级热点采样（秒，建议 15）')
    ap.add_argument('--perf-targets', default='gz_server,ground_safety_filter',
                    help='perf 采样的进程桶（逗号分隔）')
    ap.add_argument('--rss-warn-mb', type=_positive_finite,
                    help='总 RSS 采样峰值超过此阈值时给出 WARN（MiB）')
    ap.add_argument('--sim-rtf', type=_sim_rtf, help='向 demo 请求实时倍率；0 仅允许 lockstep_sync')
    ap.add_argument('--step-mode', choices=('realtime', 'lockstep_sync'), help='向 demo 请求仿真步进模式')
    ap.add_argument('--nadir-camera-type', choices=('depth', 'rgbd'))
    ap.add_argument('--nadir-resolution', type=int, choices=(1152, 768, 512))
    ap.add_argument('--nadir-update-rate-hz', type=_positive_finite)
    ap.add_argument('--enable-nadir-seg', action='store_true', default=None)
    ap.add_argument('--enable-shadows', choices=('auto', 'true', 'false'))
    ap.add_argument('--px4-graph-stable-hold-s', type=_positive_finite)
    ap.add_argument('--air-odom-window-s', type=_positive_finite)
    ap.add_argument('--gui-render-backend', default='auto', choices=('auto', 'software'))
    ap.add_argument('--allow-software-render', action='store_true')
    ap.add_argument('--attach', action='store_true', help='不启新仿真，直接采样当前运行中的栈')
    ap.add_argument('--scenario', default='custom', help='--attach 模式记录的场景标签')
    ap.add_argument('--mode', default='headless', choices=('headless', 'gui'),
                    help='--attach 模式记录的模式标签')
    ap.add_argument('--dry-run', action='store_true', help='仅运行预检并写出矩阵计划，不启仿真')
    ap.add_argument('--out-dir', default='', help='自定义产物输出目录')
    args = ap.parse_args(argv)
    if args.batch_run:
        if args.attach or args.dry_run:
            ap.error('--batch-run cannot be combined with --attach or --dry-run')
        try:
            return _batch_baseline(args)
        except (OSError, KeyError, TypeError, ValueError) as exc:
            print(f'[perf_baseline] {exc}', file=sys.stderr)
            return 2
    if any(getattr(args, name) is not None for name in ('min_valid_episodes_per_hour',
            'max_cold_start_wall_fraction', 'min_aggregate_rtf', 'max_infra_failure_rate')):
        ap.error('throughput thresholds require --batch-run')
    experiment = {key: getattr(args, key) for key in (*_EXPERIMENT_FLAGS, 'enable_nadir_seg')
                  if getattr(args, key) is not None}
    if args.sim_rtf == 0 and args.step_mode != 'lockstep_sync':
        ap.error('--sim-rtf 0 仅允许显式 --step-mode lockstep_sync')
    if args.attach and experiment:
        ap.error('--attach 不可向已有运行传入实验参数')
    perf_targets = tuple(dict.fromkeys(t.strip() for t in args.perf_targets.split(',') if t.strip()))
    if args.perf_profile_s > 0 and (not perf_targets or set(perf_targets) - dict(pp.PROCESS_BUCKETS).keys()):
        ap.error('--perf-targets 仅支持已知进程桶：' + ','.join(dict(pp.PROCESS_BUCKETS)))

    want_gui = ('gui' in (m.strip() for m in args.modes.split(','))) if not args.attach else (args.mode == 'gui')
    allow_sw = args.allow_software_render or pp.allow_software_from_env(
        os.environ, args.gui_render_backend)
    preflight = pp.run_preflight_checks(
        ROOT,
        want_gui=want_gui,
        allow_software=allow_sw,
        gui_render_backend=args.gui_render_backend,
    )
    if not preflight['ok'] and not args.dry_run:
        print('[perf_baseline] 启动前环境/渲染自检未通过，拒绝采集基线：', file=sys.stderr)
        for c in preflight['checks']:
            if c['status'] == pp.FAIL:
                print('  FAIL %s: %s' % (c['name'], c['detail']), file=sys.stderr)
        return 1

    stamp = time.strftime('%Y%m%d-%H%M%S', time.localtime())
    out_dir = Path(args.out_dir) if args.out_dir else (ROOT / 'experiments' / 'perf-baseline' / stamp)
    out_dir.mkdir(parents=True, exist_ok=True)

    entries = []
    if args.attach:
        entry = {
            'scenario': args.scenario, 'mode': args.mode, 'ablation': 'all_sensors',
            'status': 'dry_run' if args.dry_run else 'ok',
            'renderer': (preflight['checks'][1].get('data') or {}).get('primary_renderer'),
            'startup': read_startup_metrics(None),
        }
        if not args.dry_run:
            metrics = sample_live_window(
                duration_s=args.sample_s, interval_s=min(1.0, args.sample_s / 2), rss_warn_mb=args.rss_warn_mb,
                perf_profile_s=args.perf_profile_s, perf_out_dir=out_dir / 'perf' / 'attach',
                perf_targets=perf_targets,
            )
            entry.update(metrics)
        entries.append(entry)
    else:
        scenarios = [s.strip() for s in args.scenarios.split(',') if s.strip()]
        modes = [m.strip() for m in args.modes.split(',') if m.strip()]
        ablations = [a.strip() for a in args.ablations.split(',') if a.strip()]
        for s in scenarios:
            if s not in SCENARIO_SPECS:
                print('[perf_baseline] 未知场景：%s' % s, file=sys.stderr)
                return 2
        for m in modes:
            if m not in ('headless', 'gui'):
                print('[perf_baseline] 未知模式：%s' % m, file=sys.stderr)
                return 2
        for a in ablations:
            if a not in ABLATION_SPECS:
                print('[perf_baseline] 未知消融项：%s' % a, file=sys.stderr)
                return 2
        for s in scenarios:
            for m in modes:
                for a in ablations:
                    print('[perf_baseline] %s | %s | %s (%s)' % (
                        s, m, a, 'dry-run' if args.dry_run else 'running'), flush=True)
                    entries.append(run_entry(
                        s, m, a,
                        sample_s=args.sample_s,
                        warmup_timeout_s=args.warmup_timeout_s,
                        gui_render_backend=args.gui_render_backend,
                        out_dir=out_dir,
                        dry_run=args.dry_run, experiment=experiment,
                        rss_warn_mb=args.rss_warn_mb, allow_software_render=allow_sw,
                        perf_profile_s=args.perf_profile_s, perf_targets=perf_targets,
                    ))

    doc = {
        'schema': 'agc-perf-baseline-v1',
        'captured_at': time.strftime('%Y-%m-%dT%H:%M:%S%z', time.localtime()),
        'git': pp.read_git_revision(ROOT),
        'host': '%s (%s)' % (platform.node(), platform.release()),
        'preflight': preflight,
        'entries': entries,
    }
    if args.rss_warn_mb is not None:
        doc['rss_warn_mb'] = args.rss_warn_mb
    for entry in entries:
        if (entry.get('rss_peak') or {}).get('alert') == pp.WARN:
            print('[perf_baseline] RSS WARN：%s/%s/%s 采样峰值 %.1f MiB > %.1f MiB' % (
                entry['scenario'], entry['mode'], entry['ablation'], entry['total_rss_peak_mb'],
                args.rss_warn_mb), file=sys.stderr)
    (out_dir / 'baseline.json').write_text(
        json.dumps(doc, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    (out_dir / 'summary.md').write_text(render_markdown(doc), encoding='utf-8')
    display_out = out_dir.relative_to(ROOT) if out_dir.is_relative_to(ROOT) else out_dir
    print('[perf_baseline] 已写出：%s' % display_out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
