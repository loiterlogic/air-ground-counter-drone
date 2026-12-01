#!/usr/bin/env python3
"""AGC 系统级黑盒录包（MCAP + 环形缓存）与 PX4 `.ulg` 联合归档纯核。

设计目标：
1. 按需（`always`）或失败自动触发（`ring`）的 `ros2 bag record -s mcap` 录包；
   默认排除原始 1152×1152 未压缩图像（`sensor_msgs/msg/Image` 与 `/agc/air/nadir/*` 原始图），
   仅录制控制、状态、odom、轨迹、安全诊断与压缩/降采样感知输出，避免磁盘 I/O 拖垮仿真。
2. 循环环形缓存模式（Ring-Buffer Recording）：在内存盘（`/dev/shm` 余量充足时）或临时盘
   仅保留最近 30–60 s 缓冲；一旦触发 `INFRA_FAILURE`、`BUDGET_EXCEEDED`、`MISSION_FAILED`
   或 `EMERGENCY_STOP` 时自动落盘到 `experiments/.../bags/`，否则自动清理。
3. 每个 episode 结束时自动拷贝双机 PX4（own / target）的最新 `.ulg` 到 run 目录，
   并配套标准 PlotJuggler 布局模板（`.xml`）与联合时间轴清单 `blackbox_manifest.json`。

本模块不依赖 rclpy，进程回收只按记录的 PGID（`os.killpg`），绝不使用 `pkill`/`killall`。
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import signal
import struct
import subprocess
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Iterable, Mapping

import yaml

from blackbox_analysis import SimClock, px4_drift_for_bag
from blackbox_analysis import WALL_BUDGET_METRICS as WALL_BUDGET_METRICS
from blackbox_analysis import write_latency_breakdown as write_latency_breakdown
from blackbox_decode import DecodeUnavailable, iter_decoded_messages
from blackbox_gz_stats import GazeboStatsRecorder, relocate_gz_stats

ROOT = Path(__file__).resolve().parents[2]
PLOTJUGGLER_LAYOUT_REL = 'src/agc_task/config/agc_blackbox_plotjuggler.xml'
PLOTJUGGLER_LAYOUT_PATH = ROOT / PLOTJUGGLER_LAYOUT_REL

# --------------------------------------------------------------------------------------
# 话题目录与原始图像硬排除边界
# --------------------------------------------------------------------------------------

# 默认禁止录制的高带宽原始图像与未降采样重传感器话题（防磁盘 I/O 拖垮仿真）
EXCLUDED_RAW_IMAGE_TOPICS: tuple[str, ...] = (
    '/agc/air/nadir/depth',
    '/agc/air/nadir/image_raw',
    '/agc/air/nadir/rgb',
    '/agc/air/nadir/seg/labels_map',
    '/agc/air/nadir/seg/colored_map',
    '/agc/car_lidar/points',
)

EXCLUDED_TOPIC_TYPES: tuple[str, ...] = (
    'sensor_msgs/msg/Image',
)

EXCLUDED_TOPIC_REGEX = (
    r'^(/agc/air/nadir/(depth|image_raw|rgb|seg/.*)|/agc/car_lidar/points)$'
)

# 可选重型点云/足迹话题（默认不录：/agc/obstacle_footprints 单帧约 1.6e5 带实例 ID 点，
# 环形模式下会快速吃光 /dev/shm 或拖慢刷盘；默认仅录 /agc/obstacles 与地图状态元信息）
OPTIONAL_HEAVY_TOPICS: tuple[str, ...] = (
    '/agc/obstacle_footprints',
)

EXCLUDED_TOPIC_WITH_HEAVY_REGEX = (
    r'^(/agc/air/nadir/(depth|image_raw|rgb|seg/.*)|/agc/car_lidar/points|/agc/obstacle_footprints)$'
)

# 关键控制、状态、odom、轨迹、安全诊断、PX4 EKF/Setpoint 与压缩/降采样感知输出
DEFAULT_RECORD_TOPICS: tuple[str, ...] = (
    # 时间轴与坐标树
    '/clock',
    '/tf',
    '/tf_static',
    # 任务状态与生命周期活性
    '/agc/task/state',
    '/agc/task/episode',
    '/agc/scenario/ready',
    '/agc/scenario/reset_epoch',
    '/agc/scenario/reset_commit',
    '/agc/system/diagnostics',
    '/agc/sim/entities_ready',
    '/bond',
    # 地面控制、安全诊断、里程计与规划路径
    '/agc/ground/cmd_vel',
    '/agc/ground/cmd_vel_raw',
    '/model/agc_car/cmd_vel',
    '/agc/ground/planner_status',
    '/agc/ground/safety_status',
    '/agc/ground/odom',
    '/agc/ground/odom_valid',
    '/agc/ground/odom_state',
    '/agc/ground/path',
    '/agc/ground/local_path',
    '/agc/gt/agc_car',
    '/agc/gt/target_uav',
    # 空中控制、里程计与跟踪诊断
    '/agc/air/odom',
    '/agc/air/status',
    '/agc/air/ref',
    '/agc/air/tracking_ref',
    '/agc/air/tracking_status',
    '/agc/air/active_controller',
    '/agc/air/control_permit',
    '/agc/air/control_conflict',
    # 双机 PX4 EKF / Setpoint / 状态（own + target px4_1）
    '/fmu/out/vehicle_odometry',
    '/fmu/out/vehicle_status',
    '/fmu/out/vehicle_local_position',
    '/fmu/in/trajectory_setpoint',
    '/fmu/in/offboard_control_mode',
    '/fmu/in/vehicle_command',
    '/px4_1/fmu/out/vehicle_odometry',
    '/px4_1/fmu/out/vehicle_status',
    '/px4_1/fmu/in/trajectory_setpoint',
    '/px4_1/fmu/in/vehicle_command',
    # 压缩/降采样后的感知与地图状态输出（不含原始 1152^2 图像与 1.6e5 足迹点云）
    '/agc/targets',
    '/agc/obstacles',
    '/agc/map/source_status',
    '/agc/map/valid',
    '/agc/air/nadir/camera_info',
    '/agc/perception/nadir_timing',
)

# 可选栅格图与离线回放输入（按需开启，避免无必要膨胀）
OPTIONAL_GRID_TOPICS: tuple[str, ...] = (
    '/agc/map',
    '/agc/map/ground_snapshot',
    '/agc/map/navigation',
    '/agc/ground/goal',
    '/agc/ground/goal_info',
)

# 环形缓冲默认窗口（30–60 s 建议区间，默认 45 s）与分段粒度
DEFAULT_RING_WINDOW_S = 45.0
MIN_RING_WINDOW_S = 10.0
MAX_RING_WINDOW_S = 180.0
DEFAULT_SEGMENT_DURATION_S = 10
DEFAULT_SNAPSHOT_CACHE_BYTES = 64 * 1024 * 1024
MIN_SHM_FREE_BYTES = 256 * 1024 * 1024

# 失败自动落盘触发分类
TRIGGER_INFRA_FAILURE = 'INFRA_FAILURE'
TRIGGER_BUDGET_EXCEEDED = 'BUDGET_EXCEEDED'
TRIGGER_MISSION_FAILED = 'MISSION_FAILED'
TRIGGER_EMERGENCY_STOP = 'EMERGENCY_STOP'

EMERGENCY_SAFETY_STATES = frozenset({
    'EMERGENCY_STOP',
    'STOP_EMERGENCY',
    'STOP_COLLISION',
})

BUDGET_SAFETY_STATES = frozenset({
    'BUDGET_EXCEEDED',
})

VALID_MODES = ('off', 'ring', 'always')
VALID_RING_BACKENDS = ('segmented', 'snapshot')


# --------------------------------------------------------------------------------------
# 模式解析与命令拼装（纯函数）
# --------------------------------------------------------------------------------------

def parse_blackbox_mode(value: str | None = None, *,
                        env: Mapping[str, str] | None = None,
                        default: str = 'ring') -> str:
    """解析黑盒录包模式：`off` | `ring` | `always`。

    兼容 AAS 的 `RECORD_ROSBAG` 环境变量习惯：
    - `true` / `1` / `yes` / `always` / `full` → `'always'`
    - `ring` / `auto` / `on_failure` / `on-failure` → `'ring'`
    - `false` / `0` / `no` / `off` / `none` → `'off'`
    """
    raw = (value or '').strip()
    if not raw:
        env_map = os.environ if env is None else env
        raw = (env_map.get('AGC_BLACKBOX_MODE') or env_map.get('RECORD_ROSBAG') or '').strip()
    if not raw:
        return default
    word = raw.lower()
    if word in ('off', 'false', '0', 'no', 'none', 'disable', 'disabled'):
        return 'off'
    if word in ('ring', 'auto', 'on_failure', 'on-failure', 'failure'):
        return 'ring'
    if word in ('always', 'true', '1', 'yes', 'on', 'full'):
        return 'always'
    raise ValueError('未知黑盒录包模式：%r（可用：off | ring | always）' % (value or raw))


def clamp_ring_window_s(window_s: float | None) -> float:
    val = DEFAULT_RING_WINDOW_S if window_s is None else float(window_s)
    if not math.isfinite(val) or val <= 0:
        raise ValueError('ring_window_s 必须是正有限数：%r' % window_s)
    return max(MIN_RING_WINDOW_S, min(MAX_RING_WINDOW_S, val))


def effective_segment_duration_s(ring_window_s: float = DEFAULT_RING_WINDOW_S,
                                 segment_duration_s: int = DEFAULT_SEGMENT_DURATION_S) -> int:
    """计算与 `ros2 bag record -d` 一致的有效分段仿真时长（秒）。"""
    window = clamp_ring_window_s(ring_window_s)
    return max(5, min(int(segment_duration_s), max(5, int(window // 3))))


def select_topics(*,
                  extra_topics: Iterable[str] = (),
                  include_grids: bool = False,
                  include_footprints: bool = False,
                  include_raw_images: bool = False) -> list[str]:
    """构建最终录包话题清单；未显式放行时硬剔除原始图像、LiDAR 原始点云与重型足迹点云。"""
    topics: list[str] = list(DEFAULT_RECORD_TOPICS)
    if include_grids:
        topics.extend(OPTIONAL_GRID_TOPICS)
    if include_footprints or include_raw_images:
        topics.extend(OPTIONAL_HEAVY_TOPICS)
    topics.extend(t.strip() for t in extra_topics if t and t.strip())
    deduped = list(dict.fromkeys(topics))
    if include_raw_images:
        return deduped
    excluded = set(EXCLUDED_RAW_IMAGE_TOPICS)
    if not include_footprints:
        excluded.update(OPTIONAL_HEAVY_TOPICS)
    pat = re.compile(EXCLUDED_TOPIC_REGEX)
    return [t for t in deduped if t not in excluded and not pat.match(t)]


def build_ros2_bag_cmd(output_dir: str | os.PathLike[str],
                       *,
                       mode: str = 'ring',
                       ring_window_s: float = DEFAULT_RING_WINDOW_S,
                       ring_backend: str = 'segmented',
                       segment_duration_s: int = DEFAULT_SEGMENT_DURATION_S,
                       max_cache_size: int = DEFAULT_SNAPSHOT_CACHE_BYTES,
                       use_sim_time: bool = True,
                       storage_preset: str | None = None,
                       node_name: str = 'agc_blackbox_recorder',
                       extra_topics: Iterable[str] = (),
                       include_grids: bool = False,
                       include_footprints: bool = False,
                       include_raw_images: bool = False,
                       record_all_except_raw: bool = False) -> list[str]:
    """构造 `ros2 bag record -s mcap` 命令行参数列表。

    注意 ROS 2 Jazzy `ros2 bag record` CLI 约束：`--exclude-regex` 与 `--exclude-topic-types`
    仅允许与 `--all-topics` / `--regex` 同用，与显式 `--topics` 白名单混用会直接报参数错误。
    默认走显式白名单（`select_topics` 已硬剔除所有原始图像、LiDAR 原始点云与重型足迹点云）；
    需要全量兜底时可传 `record_all_except_raw=True` 改走 `--all-topics` + `--exclude-topic-types`
    + `--exclude-regex`。
    """
    if mode not in ('ring', 'always'):
        raise ValueError('构建录包命令要求 mode 为 ring 或 always，收到：%r' % mode)
    if ring_backend not in VALID_RING_BACKENDS:
        raise ValueError('未知 ring_backend：%r（可用：%s）'
                         % (ring_backend, ', '.join(VALID_RING_BACKENDS)))
    preset = storage_preset or ('fastwrite' if mode == 'ring' else 'zstd_fast')
    cmd = [
        'ros2', 'bag', 'record',
        '-s', 'mcap',
        '-o', str(output_dir),
        '--storage-preset-profile', preset,
        '--node-name', node_name,
        '--disable-keyboard-controls',
    ]
    # Let discovery see the first writer's offered QoS. A subscription made
    # before any writer exists requests RELIABLE and misses late PX4 BEST_EFFORT.
    if use_sim_time:
        cmd.append('--use-sim-time')
    if mode == 'ring':
        window = clamp_ring_window_s(ring_window_s)
        if ring_backend == 'snapshot':
            cmd.append('--snapshot-mode')
            cmd.extend(['--max-cache-size', str(max(int(max_cache_size), 4 * 1024 * 1024))])
        else:
            seg = effective_segment_duration_s(window, segment_duration_s)
            cmd.extend(['-d', str(seg)])
    if record_all_except_raw:
        cmd.append('--all-topics')
        if not include_raw_images:
            cmd.extend(['--exclude-topic-types', *EXCLUDED_TOPIC_TYPES])
            regex = EXCLUDED_TOPIC_REGEX if include_footprints else EXCLUDED_TOPIC_WITH_HEAVY_REGEX
            cmd.extend(['--exclude-regex', regex])
    else:
        topics = select_topics(
            extra_topics=extra_topics,
            include_grids=include_grids,
            include_footprints=include_footprints,
            include_raw_images=include_raw_images,
        )
        cmd.extend(['--topics', *topics])
    return cmd


# --------------------------------------------------------------------------------------
# 失败触发判定（纯函数）
# --------------------------------------------------------------------------------------

def parse_safety_status_triggers(payload: str | Mapping[str, Any] | None) -> list[str]:
    """从 `/agc/ground/safety_status` 单条 JSON 或状态字符串中提取黑盒触发项。"""
    if payload is None:
        return []
    triggers: list[str] = []
    if isinstance(payload, Mapping):
        doc: Mapping[str, Any] | None = payload
        text = ''
    else:
        text = str(payload).strip()
        if not text:
            return []
        doc = None
        if text.startswith('{'):
            try:
                parsed = json.loads(text)
                if isinstance(parsed, Mapping):
                    doc = parsed
            except ValueError:
                doc = None
    if doc is not None:
        state = str(doc.get('state') or doc.get('safety_state') or '').strip().upper()
        reason = str(doc.get('reason') or doc.get('reason_code') or '').strip().upper()
        if state in BUDGET_SAFETY_STATES or bool(doc.get('budget_exceeded')):
            triggers.append(TRIGGER_BUDGET_EXCEEDED)
        if (state in EMERGENCY_SAFETY_STATES or
                'EMERGENCY_STOP' in reason or 'STOP_EMERGENCY' in reason):
            triggers.append(TRIGGER_EMERGENCY_STOP)
    else:
        upper = text.upper()
        if 'BUDGET_EXCEEDED' in upper:
            triggers.append(TRIGGER_BUDGET_EXCEEDED)
        if any(tok in upper for tok in ('EMERGENCY_STOP', 'STOP_EMERGENCY', 'STOP_COLLISION')):
            triggers.append(TRIGGER_EMERGENCY_STOP)
    return list(dict.fromkeys(triggers))


def should_persist_ring_bag(*,
                            terminal_state: str | None = None,
                            reason_code: str | None = None,
                            classification: str | None = None,
                            start_failure: str | None = None,
                            exit_code: int | None = None,
                            unexpected_child_exits: Iterable[Any] = (),
                            observed_triggers: Iterable[str] = (),
                            summary_doc: Mapping[str, Any] | None = None) -> tuple[bool, list[str]]:
    """判定环形缓冲黑盒包是否需要自动落盘，返回 `(should_persist, trigger_reasons)`。"""
    reasons: list[str] = []
    for item in observed_triggers:
        if item and item not in reasons:
            reasons.append(str(item))

    t_state = (terminal_state or '').strip().upper()
    r_code = (reason_code or '').strip().upper()
    cls = (classification or '').strip().lower()

    if (t_state == TRIGGER_INFRA_FAILURE or cls == 'infra' or
            bool(start_failure) or bool(list(unexpected_child_exits)) or
            (exit_code is not None and int(exit_code) != 0 and t_state != 'TRACKING_SUCCESS')):
        if TRIGGER_INFRA_FAILURE not in reasons:
            reasons.append(TRIGGER_INFRA_FAILURE)

    if t_state == TRIGGER_MISSION_FAILED:
        if TRIGGER_MISSION_FAILED not in reasons:
            reasons.append(TRIGGER_MISSION_FAILED)

    if (t_state == 'ABORTED' or
            any(tok in r_code for tok in ('EMERGENCY_STOP', 'STOP_EMERGENCY', 'STOP_COLLISION'))):
        if TRIGGER_EMERGENCY_STOP not in reasons:
            reasons.append(TRIGGER_EMERGENCY_STOP)

    if 'BUDGET_EXCEEDED' in r_code:
        if TRIGGER_BUDGET_EXCEEDED not in reasons:
            reasons.append(TRIGGER_BUDGET_EXCEEDED)

    if isinstance(summary_doc, Mapping):
        safety_block = summary_doc.get('safety_status') or summary_doc.get('safety') or {}
        if isinstance(safety_block, Mapping):
            counts = safety_block.get('state_counts') or safety_block.get('counts') or safety_block
            if isinstance(counts, Mapping):
                if int(counts.get('BUDGET_EXCEEDED') or 0) > 0:
                    if TRIGGER_BUDGET_EXCEEDED not in reasons:
                        reasons.append(TRIGGER_BUDGET_EXCEEDED)
                for key in EMERGENCY_SAFETY_STATES:
                    if int(counts.get(key) or 0) > 0:
                        if TRIGGER_EMERGENCY_STOP not in reasons:
                            reasons.append(TRIGGER_EMERGENCY_STOP)
                        break

    return bool(reasons), reasons


# --------------------------------------------------------------------------------------
# 分段环形缓存裁剪与 MCAP metadata.yaml 一致性重写
# --------------------------------------------------------------------------------------

def _segment_index(path: Path) -> int:
    m = re.search(r'_(\d+)\.mcap$', path.name)
    return int(m.group(1)) if m else 0


def list_mcap_segments(bag_dir: str | os.PathLike[str]) -> list[Path]:
    root = Path(bag_dir)
    if not root.is_dir():
        return []
    # 纯按 rosbag2 分段序号与文件名排序，不混用墙钟 st_mtime（避免低/高 RTF 或文件复制抖动重排）
    return sorted(root.glob('*.mcap'), key=lambda p: (_segment_index(p), p.name))


def _metadata_segment_durations_ns(bag_dir: Path) -> dict[str, int]:
    """若 `metadata.yaml` 已落盘，读取各 `.mcap` 分段对应的仿真/录包时长（ns）。"""
    meta_path = bag_dir / 'metadata.yaml'
    if not meta_path.is_file():
        return {}
    try:
        doc = yaml.safe_load(meta_path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError):
        return {}
    if not isinstance(doc, dict):
        return {}
    info = doc.get('rosbag2_bagfile_information')
    if not isinstance(info, dict) or not isinstance(info.get('files'), list):
        return {}
    out: dict[str, int] = {}
    for entry in info['files']:
        if not isinstance(entry, dict):
            continue
        name = Path(str(entry.get('path', ''))).name
        dur = entry.get('duration')
        if name and isinstance(dur, dict) and dur.get('nanoseconds') is not None:
            try:
                out[name] = max(0, int(dur['nanoseconds']))
            except (TypeError, ValueError):
                pass
    return out


def prune_ring_segments(bag_dir: str | os.PathLike[str],
                        *,
                        ring_window_s: float = DEFAULT_RING_WINDOW_S,
                        segment_duration_s: int = DEFAULT_SEGMENT_DURATION_S,
                        keep_active_newest: bool = True) -> list[str]:
    """在环形缓冲录包目录中按仿真分段窗口裁剪旧 `.mcap` 分段（不依赖墙钟 `st_mtime`）。

    `ros2 bag record --use-sim-time -d <seg_s>` 已按仿真时长切分每个分段：
    - 在线录包阶段（`keep_active_newest=True`）：绝不删最新正在写入的分段，纯按最大保留分段数
      `max_keep = max(2, ceil(window / seg_s) + 1)` 裁剪，低 RTF（如 0.3×）下不误删未凑齐的仿真窗，
      高 RTF（如 5×）下不堆积多余分段；
    - 收尾落盘阶段（`keep_active_newest=False`）：若 `metadata.yaml` 已包含分段时长，从最新分段
      反向累计仿真时长直到覆盖 `ring_window_s`（至少保留 2 段且不超过 `ceil(window / seg_s) + 1`），
      否则退回纯 `max_keep = max(2, ceil(window / seg_s))` 裁剪。
    """
    root = Path(bag_dir)
    segments = list_mcap_segments(root)
    if not segments:
        return []
    window = clamp_ring_window_s(ring_window_s)
    seg_s = max(1, int(segment_duration_s))
    base_keep = max(2, int(math.ceil(window / seg_s)))
    max_keep = base_keep + (1 if keep_active_newest else 0)

    if not keep_active_newest:
        dur_map = _metadata_segment_durations_ns(root)
        if dur_map and all(s.name in dur_map for s in segments):
            target_ns = int(round(window * 1e9))
            acc_ns = 0
            keep_count = 0
            for seg in reversed(segments):
                acc_ns += dur_map[seg.name]
                keep_count += 1
                if keep_count >= 2 and acc_ns >= target_ns:
                    break
            max_keep = min(len(segments), max(2, min(keep_count, base_keep + 1)))

    if len(segments) <= max_keep:
        return []

    drop_count = len(segments) - max_keep
    # keep_active_newest=True 时绝不碰最后一个正在写入的分段
    max_droppable = max(0, len(segments) - 1) if keep_active_newest else len(segments)
    to_remove = segments[:min(drop_count, max_droppable)]
    removed: list[str] = []
    for seg in to_remove:
        try:
            seg.unlink()
            removed.append(seg.name)
        except OSError:
            pass
    return removed


def rewrite_mcap_metadata(bag_dir: str | os.PathLike[str]) -> dict[str, Any] | None:
    """在环形裁剪后同步修复 `metadata.yaml`，只保留现存 `.mcap` 分段并重算统计。"""
    root = Path(bag_dir)
    meta_path = root / 'metadata.yaml'
    existing_names = {p.name for p in list_mcap_segments(root)}
    if not meta_path.is_file():
        return None
    try:
        doc = yaml.safe_load(meta_path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError):
        return None
    if not isinstance(doc, dict) or not isinstance(doc.get('rosbag2_bagfile_information'), dict):
        return None

    info = doc['rosbag2_bagfile_information']
    rel_paths = [p for p in (info.get('relative_file_paths') or []) if Path(p).name in existing_names]
    if not rel_paths and existing_names:
        rel_paths = [p.name for p in list_mcap_segments(root)]
    info['relative_file_paths'] = rel_paths

    files_meta = info.get('files')
    if isinstance(files_meta, list):
        kept_files = [f for f in files_meta
                      if isinstance(f, dict) and Path(str(f.get('path', ''))).name in existing_names]
        info['files'] = kept_files
        if kept_files:
            starts = [
                int((f.get('starting_time') or {}).get('nanoseconds_since_epoch', 0))
                for f in kept_files
                if isinstance(f.get('starting_time'), dict)
            ]
            ends = [
                int((f.get('starting_time') or {}).get('nanoseconds_since_epoch', 0)) +
                int((f.get('duration') or {}).get('nanoseconds', 0))
                for f in kept_files
                if isinstance(f.get('starting_time'), dict) and isinstance(f.get('duration'), dict)
            ]
            if starts:
                min_start = min(starts)
                info['starting_time'] = {'nanoseconds_since_epoch': min_start}
                if ends:
                    info['duration'] = {'nanoseconds': max(0, max(ends) - min_start)}
            msg_counts = [int(f.get('message_count', 0)) for f in kept_files
                          if f.get('message_count') is not None]
            if msg_counts:
                info['message_count'] = sum(msg_counts)

    meta_path.write_text(yaml.safe_dump(doc, sort_keys=False, allow_unicode=True), encoding='utf-8')
    return doc


# --------------------------------------------------------------------------------------
# 暂存目录选择（优先 /dev/shm 内存盘，余量不足回退临时盘）
# --------------------------------------------------------------------------------------

def choose_ring_staging_parent(*, min_shm_free_bytes: int = MIN_SHM_FREE_BYTES) -> tuple[Path, str]:
    """优先选 `/dev/shm`（内存盘），空间不足时自动回退系统临时目录。"""
    shm = Path('/dev/shm')
    if shm.is_dir() and os.access(shm, os.W_OK):
        try:
            usage = shutil.disk_usage(shm)
            if usage.free >= min_shm_free_bytes:
                return shm, 'shm'
        except OSError:
            pass
    return Path(tempfile.gettempdir()), 'tmpfs_or_disk'


def _sha256_file(path: Path) -> str | None:
    h = hashlib.sha256()
    try:
        with path.open('rb') as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b''):
                h.update(chunk)
        return h.hexdigest()
    except OSError:
        return None


def _reap_pgid(proc: subprocess.Popen[Any], pgid: int | None, timeout_s: float = 8.0) -> bool:
    """仅向本录包进程组发 SIGINT → 等优雅刷盘 → 必要时 SIGKILL。"""
    if proc.poll() is not None:
        return True
    if pgid is not None:
        try:
            os.killpg(pgid, signal.SIGINT)
        except ProcessLookupError:
            return True
        except OSError:
            proc.send_signal(signal.SIGINT)
    else:
        proc.send_signal(signal.SIGINT)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return True
        time.sleep(0.1)
    if pgid is not None:
        try:
            os.killpg(pgid, signal.SIGTERM)
        except OSError:
            pass
    else:
        proc.terminate()
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return True
        time.sleep(0.1)
    if pgid is not None:
        try:
            os.killpg(pgid, signal.SIGKILL)
        except OSError:
            pass
    else:
        proc.kill()
    try:
        proc.wait(timeout=2.0)
    except subprocess.TimeoutExpired:
        return False
    return True


# --------------------------------------------------------------------------------------
# BlackboxRecorder：在线录包与环形缓存生命周期控制器
# --------------------------------------------------------------------------------------

class BlackboxRecorder:
    """管理单个 episode / demo run 的 MCAP 黑盒录包进程与环形缓冲裁剪。"""

    def __init__(self,
                 *,
                 mode: str = 'ring',
                 bag_name: str = 'episode',
                 ring_window_s: float = DEFAULT_RING_WINDOW_S,
                 ring_backend: str = 'segmented',
                 segment_duration_s: int = DEFAULT_SEGMENT_DURATION_S,
                 use_sim_time: bool = True,
                 include_grids: bool = False,
                 include_footprints: bool = False,
                 include_raw_images: bool = False,
                 extra_topics: Iterable[str] = (),
                 env: Mapping[str, str] | None = None,
                 direct_output_dir: str | os.PathLike[str] | None = None,
                 step_mode: str | None = None,
                 command_source: str | None = None):
        self.mode = parse_blackbox_mode(mode)
        self.bag_name = re.sub(r'[^A-Za-z0-9._-]+', '_', bag_name).strip('_') or 'episode'
        self.ring_window_s = clamp_ring_window_s(ring_window_s)
        self.ring_backend = ring_backend
        self.segment_duration_s = effective_segment_duration_s(self.ring_window_s, segment_duration_s)
        self.use_sim_time = bool(use_sim_time)
        self.include_grids = bool(include_grids)
        self.include_footprints = bool(include_footprints)
        self.include_raw_images = bool(include_raw_images)
        self.extra_topics = tuple(extra_topics)
        self.env = dict(os.environ if env is None else env)
        self.direct_output_dir = Path(direct_output_dir) if direct_output_dir else None
        self.step_mode = step_mode or self.env.get('AGC_STEP_MODE')
        self.command_source = command_source
        self._gz_stats: GazeboStatsRecorder | None = None

        self.node_name = 'agc_blackbox_%d' % os.getpid()
        self.staging_root: Path | None = None
        self.staging_storage_kind: str = 'none'
        self.bag_work_dir: Path | None = None
        self.log_path: Path | None = None
        self.cmd: list[str] = []

        self._proc: subprocess.Popen[Any] | None = None
        self._pgid: int | None = None
        self._log_fh: Any = None
        self._stop_prune = threading.Event()
        self._pruner_thread: threading.Thread | None = None
        self._observed_triggers: list[str] = []
        self._pruned_segments: list[str] = []
        self._start_error: str | None = None
        self._started = False

    def note_trigger(self, trigger: str) -> None:
        tok = (trigger or '').strip().upper()
        if tok and tok not in self._observed_triggers:
            self._observed_triggers.append(tok)

    def note_task_state(self, state_name: str | None, reason_code: str | None = None) -> None:
        st = (state_name or '').strip().upper()
        rc = (reason_code or '').strip().upper()
        if st == TRIGGER_INFRA_FAILURE:
            self.note_trigger(TRIGGER_INFRA_FAILURE)
        elif st == TRIGGER_MISSION_FAILED:
            self.note_trigger(TRIGGER_MISSION_FAILED)
        elif st == 'ABORTED':
            self.note_trigger(TRIGGER_EMERGENCY_STOP)
        if 'BUDGET_EXCEEDED' in rc:
            self.note_trigger(TRIGGER_BUDGET_EXCEEDED)
        if any(tok in rc for tok in ('EMERGENCY_STOP', 'STOP_EMERGENCY', 'STOP_COLLISION')):
            self.note_trigger(TRIGGER_EMERGENCY_STOP)

    def note_safety_status(self, payload: str | Mapping[str, Any] | None) -> None:
        for trig in parse_safety_status_triggers(payload):
            self.note_trigger(trig)

    def start(self) -> dict[str, Any]:
        """启动 `ros2 bag record -s mcap`；`mode == 'off'` 时空操作。"""
        if self.mode == 'off':
            return {'enabled': False, 'mode': 'off'}
        if shutil.which('ros2') is None:
            self._start_error = 'ros2 CLI 不在 PATH 中，跳过黑盒录包'
            return {'enabled': False, 'mode': self.mode, 'error': self._start_error}

        if self.mode == 'always' and self.direct_output_dir is not None:
            self.direct_output_dir.parent.mkdir(parents=True, exist_ok=True)
            self.bag_work_dir = self.direct_output_dir
            self.staging_storage_kind = 'direct'
            self.log_path = self.direct_output_dir.parent / (self.bag_name + '.recorder.log')
        else:
            parent, kind = choose_ring_staging_parent()
            self.staging_storage_kind = kind
            self.staging_root = Path(tempfile.mkdtemp(prefix='agc-blackbox-', dir=str(parent)))
            self.bag_work_dir = self.staging_root / self.bag_name
            self.log_path = self.staging_root / 'recorder.log'

        self.cmd = build_ros2_bag_cmd(
            self.bag_work_dir,
            mode=self.mode,
            ring_window_s=self.ring_window_s,
            ring_backend=self.ring_backend,
            segment_duration_s=self.segment_duration_s,
            use_sim_time=self.use_sim_time,
            node_name=self.node_name,
            extra_topics=self.extra_topics,
            include_grids=self.include_grids,
            include_footprints=self.include_footprints,
            include_raw_images=self.include_raw_images,
        )
        try:
            self._log_fh = open(self.log_path, 'w', encoding='utf-8')
            self._proc = subprocess.Popen(
                self.cmd,
                env=self.env,
                stdout=self._log_fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                self._pgid = os.getpgid(self._proc.pid)
            except ProcessLookupError:
                self._pgid = None
            self._started = True
        except OSError as exc:
            self._start_error = '%s: %s' % (type(exc).__name__, exc)
            if self._log_fh is not None:
                self._log_fh.close()
                self._log_fh = None
            return {'enabled': False, 'mode': self.mode, 'error': self._start_error}

        self._gz_stats = GazeboStatsRecorder(self.env)
        self._gz_stats.start()

        if self.mode == 'ring' and self.ring_backend == 'segmented':
            self._stop_prune.clear()
            self._pruner_thread = threading.Thread(
                target=self._prune_loop, name='agc-blackbox-pruner', daemon=True
            )
            self._pruner_thread.start()

        return {
            'enabled': True,
            'mode': self.mode,
            'ring_backend': self.ring_backend if self.mode == 'ring' else None,
            'ring_window_s': self.ring_window_s if self.mode == 'ring' else None,
            'staging_kind': self.staging_storage_kind,
            'pid': self._proc.pid,
        }

    def _prune_loop(self) -> None:
        interval = max(2.0, min(5.0, self.segment_duration_s / 2.0))
        while not self._stop_prune.wait(interval):
            if self.bag_work_dir is not None and self.bag_work_dir.is_dir():
                removed = prune_ring_segments(
                    self.bag_work_dir,
                    ring_window_s=self.ring_window_s,
                    segment_duration_s=self.segment_duration_s,
                    keep_active_newest=True,
                )
                self._pruned_segments.extend(removed)

    def _trigger_snapshot_service(self) -> bool:
        srv = '/%s/snapshot' % self.node_name
        try:
            proc = subprocess.run(
                ['ros2', 'service', 'call', srv, 'rosbag2_interfaces/srv/Snapshot', '{}'],
                env=self.env,
                capture_output=True,
                text=True,
                timeout=5.0,
            )
            return proc.returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False

    def finish(self,
               dest_bags_dir: str | os.PathLike[str],
               *,
               terminal_state: str | None = None,
               reason_code: str | None = None,
               classification: str | None = None,
               start_failure: str | None = None,
               exit_code: int | None = None,
               unexpected_child_exits: Iterable[Any] = (),
               summary_doc: Mapping[str, Any] | None = None,
               force_persist: bool = False,
               metrics_dir: str | os.PathLike[str] | None = None) -> dict[str, Any]:
        """停止录包进程，按策略落盘到 `dest_bags_dir` 或清理临时缓冲。"""
        base_report: dict[str, Any] = {
            'mode': self.mode,
            'ring_window_s': self.ring_window_s if self.mode == 'ring' else None,
            'ring_backend': self.ring_backend if self.mode == 'ring' else None,
            'staging_kind': self.staging_storage_kind,
            'raw_images_excluded': not self.include_raw_images,
            'persisted': False,
            'bag_dir': None,
            'trigger_reasons': [],
            'mcap_files': [],
            'total_bytes': 0,
            'pruned_segments_count': len(self._pruned_segments),
            'step_mode': self.step_mode,
            'command_source': self.command_source,
        }
        stats, self._gz_stats = self._gz_stats, None
        stats_dir = Path(metrics_dir) if metrics_dir is not None else None
        if stats is not None:
            stats.stop()
            if stats_dir is not None:
                base_report['gz_stats'] = stats.export(stats_dir)
                stats = None
        if self.mode == 'off':
            return base_report
        if not self._started:
            base_report['error'] = self._start_error or 'recorder never started'
            self._cleanup_staging()
            return base_report

        triggered, trigger_reasons = should_persist_ring_bag(
            terminal_state=terminal_state,
            reason_code=reason_code,
            classification=classification,
            start_failure=start_failure,
            exit_code=exit_code,
            unexpected_child_exits=unexpected_child_exits,
            observed_triggers=self._observed_triggers,
            summary_doc=summary_doc,
        )
        should_save = (self.mode == 'always') or force_persist or triggered
        if self.mode == 'always' and 'ALWAYS_ON' not in trigger_reasons:
            trigger_reasons = ['ALWAYS_ON'] + trigger_reasons
        base_report['trigger_reasons'] = trigger_reasons

        # snapshot 后端需在停止前触发落盘服务
        if should_save and self.mode == 'ring' and self.ring_backend == 'snapshot':
            base_report['snapshot_called'] = self._trigger_snapshot_service()

        # 停止裁剪线程并优雅停止 ros2 bag record，让 MCAP 尾部索引与 metadata.yaml 完整刷盘
        self._stop_prune.set()
        if self._pruner_thread is not None:
            self._pruner_thread.join(timeout=2.0)
        if self._proc is not None:
            base_report['reaped_cleanly'] = _reap_pgid(self._proc, self._pgid)
        if self._log_fh is not None:
            self._log_fh.flush()
            self._log_fh.close()
            self._log_fh = None

        if not should_save or self.bag_work_dir is None or not self.bag_work_dir.is_dir():
            if stats is not None:
                base_report['gz_stats'] = stats.export(None)
            self._cleanup_staging()
            return base_report

        # 环形分段模式在最终落盘前裁剪并同步修复 metadata.yaml
        if self.mode == 'ring' and self.ring_backend == 'segmented':
            extra_removed = prune_ring_segments(
                self.bag_work_dir,
                ring_window_s=self.ring_window_s,
                segment_duration_s=self.segment_duration_s,
                keep_active_newest=False,
            )
            self._pruned_segments.extend(extra_removed)
            base_report['pruned_segments_count'] = len(self._pruned_segments)
            rewrite_mcap_metadata(self.bag_work_dir)

        mcap_files = list_mcap_segments(self.bag_work_dir)
        if not mcap_files:
            base_report['note'] = '录包目录无 .mcap 数据（可能在录包前即退出）'
            if stats is not None:
                base_report['gz_stats'] = stats.export(None)
            self._cleanup_staging()
            return base_report

        dest_root = Path(dest_bags_dir)
        dest_root.mkdir(parents=True, exist_ok=True)
        dest_bag = dest_root / self.bag_name
        if self.bag_work_dir.resolve() != dest_bag.resolve():
            if dest_bag.exists():
                dest_bag = dest_root / ('%s_%d' % (self.bag_name, int(time.time())))
            shutil.copytree(self.bag_work_dir, dest_bag)
            if self.log_path is not None and self.log_path.is_file():
                shutil.copy2(self.log_path, dest_bag / 'recorder.log')
            self._cleanup_staging()

        final_mcaps = list_mcap_segments(dest_bag)
        base_report['persisted'] = True
        base_report['bag_dir'] = str(dest_bag)
        base_report['mcap_files'] = [p.name for p in final_mcaps]
        base_report['total_bytes'] = sum(p.stat().st_size for p in final_mcaps if p.is_file())
        if stats is not None:
            base_report['gz_stats'] = stats.export(dest_bag / 'metrics')
        return base_report

    def _cleanup_staging(self) -> None:
        if self.staging_root is not None and self.staging_root.exists():
            shutil.rmtree(self.staging_root, ignore_errors=True)
            self.staging_root = None


# --------------------------------------------------------------------------------------
# PX4 `.ulg` 双机自动回收与联合时间轴归档
# --------------------------------------------------------------------------------------

def _find_ulogs_under(root: Path, *, min_mtime: float = 0.0) -> list[Path]:
    if not root.is_dir():
        return []
    found: list[Path] = []
    for path in root.rglob('*.ulg'):
        if not path.is_file():
            continue
        try:
            if path.stat().st_mtime >= min_mtime:
                found.append(path)
        except OSError:
            continue
    return sorted(found, key=lambda p: (p.stat().st_mtime, p.name))


def collect_px4_ulogs(dest_dir: str | os.PathLike[str],
                      *,
                      agc_root: str | os.PathLike[str] = ROOT,
                      px4_run_root: str | os.PathLike[str] | None = None,
                      wall_start_unix_s: float = 0.0) -> dict[str, Any]:
    """收集双机 PX4（own=实例 0，target=实例 1）在本 episode 窗口内最新的 `.ulg`。

    支持两类运行根：
    1. 隔离 `px4_run_root`（`instance_0/log/**/*.ulg` 与 `instance_1/log/**/*.ulg`）；
    2. 共享 `toolchain/PX4-Autopilot/build/px4_sitl_default/rootfs/` 兜底扫描。
    """
    min_mtime = max(0.0, float(wall_start_unix_s) - 2.0)
    out_dir = Path(dest_dir)
    archived: dict[str, dict[str, Any]] = {}
    scanned_roots: list[str] = []

    role_roots: list[tuple[str, list[Path]]] = []
    if px4_run_root:
        pr = Path(px4_run_root)
        role_roots.append(('own', [pr / 'instance_0' / 'log', pr / 'instance_0']))
        role_roots.append(('target', [pr / 'instance_1' / 'log', pr / 'instance_1']))
    else:
        rootfs = (Path(agc_root) / 'toolchain' / 'PX4-Autopilot' /
                  'build' / 'px4_sitl_default' / 'rootfs')
        role_roots.append(('own', [rootfs / '0' / 'log', rootfs / 'log']))
        role_roots.append(('target', [rootfs / '1' / 'log']))

    claimed_sources: set[Path] = set()
    for role, candidates in role_roots:
        ulogs: list[Path] = []
        for cand in candidates:
            scanned_roots.append(str(cand))
            ulogs.extend(_find_ulogs_under(cand, min_mtime=min_mtime))
        # 去重并按 mtime 升序取最新一条未归属其它角色的 .ulg
        uniq = sorted({p.resolve() for p in ulogs if p.resolve() not in claimed_sources},
                      key=lambda p: (p.stat().st_mtime, p.name))
        if not uniq:
            continue
        latest = uniq[-1]
        claimed_sources.add(latest)
        out_dir.mkdir(parents=True, exist_ok=True)
        dst_name = '%s_px4_%s' % (role, latest.name)
        dst = out_dir / dst_name
        shutil.copy2(latest, dst)
        archived[role] = {
            'role': role,
            'source': str(latest),
            'archived_path': str(dst),
            'size_bytes': dst.stat().st_size,
            'mtime_unix_s': round(latest.stat().st_mtime, 3),
            'sha256': _sha256_file(dst),
        }

    # 共享 rootfs/log 下双机同写一个目录时：若 target 尚未命中且存在第 2 条最新 ulog，一并收录
    if not px4_run_root and 'target' not in archived:
        shared_log = (Path(agc_root) / 'toolchain' / 'PX4-Autopilot' /
                      'build' / 'px4_sitl_default' / 'rootfs' / 'log')
        rem = [p.resolve() for p in _find_ulogs_under(shared_log, min_mtime=min_mtime)
               if p.resolve() not in claimed_sources]
        if rem:
            latest = rem[-1]
            out_dir.mkdir(parents=True, exist_ok=True)
            dst = out_dir / ('target_px4_%s' % latest.name)
            shutil.copy2(latest, dst)
            archived['target'] = {
                'role': 'target',
                'source': str(latest),
                'archived_path': str(dst),
                'size_bytes': dst.stat().st_size,
                'mtime_unix_s': round(latest.stat().st_mtime, 3),
                'sha256': _sha256_file(dst),
            }

    return {
        'dest_dir': str(out_dir) if archived else None,
        'count': len(archived),
        'vehicles': archived,
        'scanned_roots': scanned_roots,
    }


# --------------------------------------------------------------------------------------
# PX4 `.ulg` 头部解析与 MCAP `/clock` 时间轴偏移计算（零外部依赖纯核）
# --------------------------------------------------------------------------------------

ULOG_HEADER_MAGIC = b'ULog\x01\x12\x35'
_SIM_TIME_EPOCH_THRESHOLD_NS = 1_000_000_000_000_000_000  # 1e18 ns (~2001-09-09 UTC)


def parse_ulog_header(path: str | os.PathLike[str], *, max_scan_bytes: int = 65536) -> dict[str, Any]:
    """解析 PX4 `.ulg` 二进制文件头与前段 INFO 元信息（纯 Python 标准库）。

    ULog 规范：
    - 字节 0..6: 固定魔数 `ULog\\x01\\x12\\x35`
    - 字节 7:    格式版本号（uint8，通常为 1）
    - 字节 8..15: 日志起点时间戳（uint64 LE，微秒；PX4 SITL lockstep 下对齐仿真启动时间）
    """
    p = Path(path)
    if not p.is_file():
        return {'valid': False, 'path': str(p), 'reason': 'missing_file'}
    try:
        raw = p.read_bytes()[:max(16, int(max_scan_bytes))]
    except OSError as exc:
        return {'valid': False, 'path': str(p), 'reason': str(exc)}
    if len(raw) < 16 or raw[:7] != ULOG_HEADER_MAGIC:
        return {'valid': False, 'path': str(p), 'reason': 'invalid_magic'}

    version = int(raw[7])
    start_us = int(struct.unpack('<Q', raw[8:16])[0])
    info_fields: dict[str, Any] = {}

    # 顺序扫描前段消息块，提取常见 INFO 字段（time_ref_utc / sys_name / ver_sw）
    pos = 16
    limit = len(raw)
    while pos + 3 <= limit:
        msg_size, msg_type = struct.unpack('<HB', raw[pos:pos + 3])
        pos += 3
        if pos + msg_size > limit:
            break
        payload = raw[pos:pos + msg_size]
        pos += msg_size
        if msg_type == ord('I') and msg_size >= 2:
            key_len = payload[0]
            if 1 + key_len <= msg_size:
                key_raw = payload[1:1 + key_len].decode('ascii', errors='ignore')
                val_bytes = payload[1 + key_len:]
                parts = key_raw.split(' ', 1)
                if len(parts) == 2:
                    type_name, field_name = parts[0], parts[1]
                    if field_name == 'time_ref_utc' and type_name == 'int32_t' and len(val_bytes) >= 4:
                        info_fields['time_ref_utc'] = int(struct.unpack('<i', val_bytes[:4])[0])
                    elif field_name in ('sys_name', 'ver_sw', 'ver_hw') and type_name.startswith('char['):
                        info_fields[field_name] = val_bytes.split(b'\x00', 1)[0].decode('utf-8', errors='ignore')
        elif msg_type == ord('D'):
            # 进入数据段即停止头部扫描
            break

    return {
        'valid': True,
        'path': str(p),
        'version': version,
        'start_timestamp_us': start_us,
        'start_timestamp_s': round(start_us * 1e-6, 6),
        'info': info_fields,
    }


def probe_bag_clock_bounds(bag_dir: str | os.PathLike[str]) -> dict[str, Any] | None:
    """读取 MCAP `/clock` 首尾仿真时间；依赖不可用或无消息时返回 None。"""
    clock = SimClock()
    try:
        for row in iter_decoded_messages(bag_dir, ('/clock',), include_publish_time=False):
            clock.observe(row)
    except DecodeUnavailable:
        return None
    return clock.bounds()


def read_mcap_bag_time_bounds(bag_dir: str | os.PathLike[str] | None,
                              *,
                              probe_clock: bool = True) -> dict[str, Any]:
    """从 `metadata.yaml`（及可选 `/clock` 消息）提取 MCAP 录包的起止时间信息。"""
    if not bag_dir:
        return {'available': False}
    root = Path(bag_dir)
    meta_path = root / 'metadata.yaml'
    result: dict[str, Any] = {'available': False, 'bag_dir': str(root)}
    if meta_path.is_file():
        try:
            doc = yaml.safe_load(meta_path.read_text(encoding='utf-8'))
        except (OSError, yaml.YAMLError):
            doc = None
        info = doc.get('rosbag2_bagfile_information') if isinstance(doc, dict) else None
        if isinstance(info, dict):
            start_ns = int((info.get('starting_time') or {}).get('nanoseconds_since_epoch', 0))
            dur_ns = int((info.get('duration') or {}).get('nanoseconds', 0))
            is_sim_epoch = start_ns < _SIM_TIME_EPOCH_THRESHOLD_NS
            result.update({
                'available': True,
                'storage_identifier': info.get('storage_identifier'),
                'message_count': int(info.get('message_count', 0)),
                'segment_count': len(info.get('relative_file_paths') or []),
                'metadata_start_ns': start_ns,
                'metadata_start_s': round(start_ns * 1e-9, 6),
                'metadata_duration_s': round(dur_ns * 1e-9, 6),
                'metadata_is_sim_time_epoch': is_sim_epoch,
            })
    if probe_clock:
        clock_info = probe_bag_clock_bounds(root)
        if clock_info is not None:
            result['available'] = True
            result['clock'] = clock_info
    return result


def compute_timeline_alignment(bag_dir: str | os.PathLike[str] | None,
                               ulog_report: Mapping[str, Any] | None,
                               *,
                               clock_start_s: float | None = None,
                               probe_clock: bool = True) -> dict[str, Any]:
    """计算 MCAP `/clock` 与双机 PX4 `.ulg` 起点的时间偏移（供 PlotJuggler 直接对齐横轴）。

    约定：`t_ros_clock = t_ulog + ulog_to_ros_offset_s`；若 PlotJuggler 以 ROS `/clock` 为主轴，
    在 ULog 导入设置（或 Time Offset 工具）中填入 `ulog_to_ros_offset_s` 即可消除 Gazebo 与
    PX4 启动起点偏差。
    """
    bag_bounds = read_mcap_bag_time_bounds(bag_dir, probe_clock=False)
    drift = px4_drift_for_bag(bag_dir if probe_clock else None)
    if not probe_clock:
        drift['reason'] = 'MCAP clock probe disabled'
    elif drift.get('clock') is not None:
        bag_bounds.update(available=True, clock=drift['clock'])
    elif bag_dir:
        # Missing PX4 message definitions must not discard /clock evidence.
        if (clock := probe_bag_clock_bounds(bag_dir)) is not None:
            bag_bounds.update(available=True, clock=clock)
    ros_clock_ref_s: float | None = None
    ros_clock_source = 'unavailable'
    if clock_start_s is not None and math.isfinite(float(clock_start_s)):
        ros_clock_ref_s = round(float(clock_start_s), 6)
        ros_clock_source = 'explicit_clock_start_s'
    elif isinstance(bag_bounds.get('clock'), Mapping) and bag_bounds['clock'].get('clock_first_s') is not None:
        ros_clock_ref_s = float(bag_bounds['clock']['clock_first_s'])
        ros_clock_source = 'mcap_clock_topic'
    elif bag_bounds.get('available') and bag_bounds.get('metadata_is_sim_time_epoch'):
        ros_clock_ref_s = float(bag_bounds['metadata_start_s'])
        ros_clock_source = 'mcap_metadata_sim_time'

    vehicles_in = (ulog_report or {}).get('vehicles') if isinstance(ulog_report, Mapping) else {}
    vehicles_align: dict[str, dict[str, Any]] = {}
    if isinstance(vehicles_in, Mapping):
        for role, meta in vehicles_in.items():
            if not isinstance(meta, Mapping):
                continue
            ulog_path = meta.get('archived_path') or meta.get('source')
            if not ulog_path:
                continue
            hdr = parse_ulog_header(ulog_path)
            entry: dict[str, Any] = {
                'path': str(ulog_path),
                'ulog_valid': bool(hdr.get('valid')),
            }
            if hdr.get('valid'):
                ulog_start_s = float(hdr['start_timestamp_s'])
                entry['ulog_start_timestamp_us'] = hdr['start_timestamp_us']
                entry['ulog_start_s'] = ulog_start_s
                if hdr.get('info'):
                    entry['ulog_info'] = hdr['info']
                if ros_clock_ref_s is not None:
                    entry['ros_clock_ref_s'] = ros_clock_ref_s
                    entry['ulog_to_ros_offset_s'] = round(ros_clock_ref_s - ulog_start_s, 6)
                else:
                    entry['ros_clock_ref_s'] = None
                    entry['ulog_to_ros_offset_s'] = None
            else:
                entry['reason'] = hdr.get('reason')
            vehicles_align[str(role)] = entry

    own_vs_target_offset_s: float | None = None
    if ('own' in vehicles_align and 'target' in vehicles_align
            and vehicles_align['own'].get('ulog_valid')
            and vehicles_align['target'].get('ulog_valid')):
        own_vs_target_offset_s = round(
            float(vehicles_align['own']['ulog_start_s']) - float(vehicles_align['target']['ulog_start_s']),
            6,
        )

    return {
        'primary_axis': 'sim_time (/clock & ROS header.stamp)',
        'px4_ulog_axis': 'PX4 SITL lockstep timestamp (us -> s since sim boot)',
        'formula': 't_ros_clock = t_ulog + ulog_to_ros_offset_s',
        'ros_clock_ref_s': ros_clock_ref_s,
        'ros_clock_source': ros_clock_source,
        'bag_time_bounds': bag_bounds,
        'vehicles': vehicles_align,
        'own_vs_target_ulog_offset_s': own_vs_target_offset_s,
        'px4_dynamic_drift': drift,
        'key_series': [
            '/clock/clock/sec',
            '/fmu/out/vehicle_odometry/position',
            '/fmu/in/trajectory_setpoint/position',
            '/agc/ground/cmd_vel/twist',
            '/agc/ground/safety_status',
        ],
    }


def write_blackbox_manifest(run_dir: str | os.PathLike[str],
                            *,
                            bag_report: Mapping[str, Any],
                            ulog_report: Mapping[str, Any],
                            scene: str = '',
                            seed: int | None = None,
                            terminal_state: str | None = None,
                            reason_code: str | None = None,
                            clock_start_s: float | None = None,
                            copy_plotjuggler_layout: bool = True) -> dict[str, Any]:
    """写出联合诊断清单 `blackbox_manifest.json` 与标准 PlotJuggler 布局模板副本。"""
    root = Path(run_dir)
    root.mkdir(parents=True, exist_ok=True)
    layout_dst: Path | None = None
    if copy_plotjuggler_layout and PLOTJUGGLER_LAYOUT_PATH.is_file():
        layout_dst = root / PLOTJUGGLER_LAYOUT_PATH.name
        if not layout_dst.exists():
            shutil.copy2(PLOTJUGGLER_LAYOUT_PATH, layout_dst)

    bag_report = dict(bag_report)
    if isinstance(bag_report.get('gz_stats'), Mapping):
        bag_report['gz_stats'] = relocate_gz_stats(bag_report['gz_stats'], root / 'metrics')
    bag_dir = bag_report.get('bag_dir')
    mcap_files = bag_report.get('mcap_files') or []
    first_mcap = str(Path(bag_dir) / mcap_files[0]) if (bag_dir and mcap_files) else None
    layout_ref = str(layout_dst or PLOTJUGGLER_LAYOUT_PATH)
    pj_cmd = (
        'plotjuggler --layout %s --datafile %s' % (layout_ref, first_mcap)
        if first_mcap else
        'plotjuggler --layout %s' % layout_ref
    )
    alignment = compute_timeline_alignment(
        bag_dir,
        ulog_report,
        clock_start_s=clock_start_s,
    )

    manifest = {
        'schema': 'agc-blackbox-manifest-v1',
        'scene': scene,
        'seed': seed,
        'terminal_state': terminal_state,
        'reason_code': reason_code,
        'bag': dict(bag_report),
        'px4_ulogs': dict(ulog_report),
        'plotjuggler': {
            'layout_template': str(PLOTJUGGLER_LAYOUT_PATH),
            'layout_copy': str(layout_dst) if layout_dst else None,
            'open_command': pj_cmd,
            'timeline_alignment': alignment,
        },
    }
    manifest_path = root / 'blackbox_manifest.json'
    manifest_path.write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False, sort_keys=True) + '\n',
        encoding='utf-8',
    )
    return {
        'manifest_path': str(manifest_path),
        'layout_path': layout_ref,
        'bag': dict(bag_report),
        'px4_ulogs': dict(ulog_report),
        'timeline_alignment': alignment,
    }


if __name__ == '__main__':
    import runpy
    import sys

    if any(arg == '--perception-window-s' or arg.startswith('--perception-window-s=') for arg in sys.argv[1:]):
        runpy.run_path(str(ROOT / 'scripts' / 'tools' / 'blackbox_replay_perception.py'), run_name='__main__')
    else:
        runpy.run_path(str(ROOT / 'scripts' / 'tools' / 'blackbox_archive.py'), run_name='__main__')
