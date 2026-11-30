#!/usr/bin/env python3
"""AGC P0-1 性能热点画像、硬件渲染自检与物理碰撞审计共享库。

纯 Python 标准库实现（仅 `DdsBandwidthMeter.attach` 按需延迟导入 `rclpy`），无 CLI 副作用。
供以下调用方共用：
  * `scripts/checks/check_env_preflight.py`（独立启动前自检 CLI）
  * `scripts/demo/doctor.py` / `scripts/demo/main.py`（`run_demo.sh doctor` 与 `preflight` 阻断门）
  * `scripts/tools/perf_baseline.py`（`dense_map` / `s08` headless vs GPU-GUI 性能基线采集）
  * `scripts/demo/workbench.py` / `workbench_status.py`（网页工作台性能仪表盘）
"""

from collections import deque
import json
import math
import os
from pathlib import Path
import platform
import re
import shutil
import struct
import subprocess
import time
from xml.etree import ElementTree

OK, WARN, FAIL, SKIP = 'OK', 'WARN', 'FAIL', 'SKIP'

SOFTWARE_RENDERER_PATTERNS = (
    'llvmpipe',
    'softpipe',
    'swrast',
    'swiftshader',
    'mesa offscreen',
)

SHM_PATH = '/dev/shm'
SHM_MIN_FREE_MB = 512.0
SHM_WARN_FREE_MB = 1024.0
SHM_WARN_SEGMENTS = 200

LO_FLAGS_PATH = '/sys/class/net/lo/flags'
IFF_UP = 0x1
IFF_LOOPBACK = 0x8
IFF_RUNNING = 0x40
IFF_MULTICAST = 0x1000
LO_FLAG_NAMES = (
    (IFF_UP, 'UP'),
    (IFF_LOOPBACK, 'LOOPBACK'),
    (IFF_RUNNING, 'RUNNING'),
    (IFF_MULTICAST, 'MULTICAST'),
)

GROUND_DECOR_PREFIXES = (
    'road_', 'apron_', 'curb_', 'bay_', 'drain_', 'gravel_', 'green_',
)

ALLOW_SOFTWARE_ENV = 'AGC_ALLOW_SOFTWARE_RENDER'

# 关键进程归类顺序（先精确后泛化，避免 gz GUI 被误算进 gz server）。
PROCESS_BUCKETS = (
    ('gz_gui', 'Gazebo GUI'),
    ('gz_server', 'Gazebo Server'),
    ('ros_gz_bridge', 'ros_gz_bridge'),
    ('agc_perception_container', 'agc_perception_container'),
    ('nadir_projection', 'nadir_projection'),
    ('map_adapter', 'map_adapter'),
    ('ground_safety_filter', 'ground_safety_filter'),
    ('task_manager', 'task_manager'),
    ('px4', 'PX4 SITL'),
    ('uxrce_agent', 'MicroXRCEAgent'),
    ('rviz2', 'RViz2'),
    ('other_agc', '其他 AGC 节点'),
)

# 重点监控的 DDS 高带宽话题（深度图 / 足迹点云 / LiDAR / 栅格图）。
DDS_TRACKED_TOPICS = (
    ('/agc/air/nadir/depth', 'Nadir 深度图', 'camera', 'sensor_msgs/msg/Image', 'sensor'),
    ('/agc/air/nadir/seg/labels_map', '语义分割图', 'camera', 'sensor_msgs/msg/Image', 'sensor'),
    ('/agc/air/nadir/camera_info', 'Nadir 相机内参', 'camera', 'sensor_msgs/msg/CameraInfo', 'sensor'),
    ('/agc/obstacle_footprints', '障碍足迹点云', 'footprint', 'agc_msgs/msg/ObstacleFootprintArray', 'default'),
    ('/agc/obstacles', '障碍航迹', 'footprint', 'agc_msgs/msg/ObstacleTrackArray', 'default'),
    ('/agc/car_lidar/points', '车载 3D LiDAR', 'lidar', 'sensor_msgs/msg/PointCloud2', 'sensor'),
    ('/agc/ground/scan', '车载 2D Scan', 'lidar', 'sensor_msgs/msg/LaserScan', 'sensor'),
    ('/agc/map', '规划栅格 /agc/map', 'grid', 'nav_msgs/msg/OccupancyGrid', 'latched'),
    ('/agc/map/evidence', '证据栅格', 'grid', 'nav_msgs/msg/OccupancyGrid', 'latched'),
    ('/agc/map/cell_meta', '逐格元数据', 'grid', 'agc_msgs/msg/PerceptionCellMeta', 'latched'),
    ('/agc/map/ground_snapshot', '地面快照栅格', 'grid', 'agc_msgs/msg/GroundMapSnapshot', 'latched'),
    ('/global_costmap/costmap', 'Nav2 全局代价图', 'grid', 'nav_msgs/msg/OccupancyGrid', 'latched'),
    ('/local_costmap/costmap', 'Nav2 局部代价图', 'grid', 'nav_msgs/msg/OccupancyGrid', 'latched'),
)

_OTHER_AGC_KEYWORDS = (
    'task_manager', 'run_logger', 'hybrid_astar', 'standoff_follower',
    'trajectory_tracker', 'ground_drive_relay', 'px4_adapter', 'gt_bypass',
    'gt_adapter', 'ground_odom_adapter', 'target_driver', 'inference_node',
    'viz_markers', 'lifecycle_manager', 'controller_server', 'planner_server',
    'behavior_server', 'bt_navigator', 'agc_',
)


def is_software_renderer(name):
    """渲染器字符串是否命中软件渲染（llvmpipe / softpipe / swrast 等）。"""
    text = (name or '').strip().lower()
    if not text:
        return False
    return any(pat in text for pat in SOFTWARE_RENDERER_PATTERNS)


def allow_software_from_env(env=None, gui_render_backend='auto'):
    """判断当前是否显式允许软件渲染（`--gui-render-backend software` 或环境变量）。"""
    if (gui_render_backend or '').strip().lower() == 'software':
        return True
    src = os.environ if env is None else env
    raw = str(src.get(ALLOW_SOFTWARE_ENV, '')).strip().lower()
    return raw in ('1', 'true', 'yes', 'on')


def decode_lo_flags(flags):
    """将 `/sys/class/net/lo/flags` 整数解为可读标志列表。"""
    if flags is None:
        return []
    return [name for bit, name in LO_FLAG_NAMES if flags & bit]


def _default_run_cmd(argv, env=None, timeout=5.0):
    try:
        proc = subprocess.run(
            argv,
            capture_output=True,
            text=True,
            timeout=timeout,
            env=env,
            check=False,
        )
        return proc.returncode, proc.stdout or '', proc.stderr or ''
    except (OSError, subprocess.TimeoutExpired) as exc:
        return -1, '', str(exc)


def _parse_glxinfo(stdout):
    info = {
        'renderer': None,
        'vendor': None,
        'direct_rendering': None,
        'version': None,
    }
    for line in (stdout or '').splitlines():
        s = line.strip()
        if s.startswith('OpenGL renderer string:'):
            info['renderer'] = s.split(':', 1)[1].strip()
        elif s.startswith('OpenGL vendor string:'):
            info['vendor'] = s.split(':', 1)[1].strip()
        elif s.startswith('direct rendering:'):
            info['direct_rendering'] = s.split(':', 1)[1].strip().lower() == 'yes'
        elif s.startswith('OpenGL version string:'):
            info['version'] = s.split(':', 1)[1].strip()
    return info


def _parse_eglinfo(stdout):
    renderers = []
    vendors = []
    for line in (stdout or '').splitlines():
        s = line.strip()
        if 'OpenGL core profile renderer:' in s or 'OpenGL ES profile renderer:' in s:
            val = s.split(':', 1)[1].strip()
            if val and val not in renderers:
                renderers.append(val)
        elif s.startswith('EGL vendor string:'):
            val = s.split(':', 1)[1].strip()
            if val and val not in vendors:
                vendors.append(val)
    # 优先挑硬件渲染器；若全是软件渲染则如实返回软件渲染器。
    hw = [r for r in renderers if not is_software_renderer(r)]
    chosen = hw[0] if hw else (renderers[0] if renderers else None)
    return {
        'renderer': chosen,
        'renderers': renderers,
        'vendors': vendors,
    }


def probe_gpu_driver(*, run_cmd=_default_run_cmd, which_fn=shutil.which,
                     dri_dir='/dev/dri', env=None, allow_software=False):
    """探测宿主机 GPU 驱动与设备节点（NVIDIA / DRI）。"""
    dri_nodes = []
    if os.path.isdir(dri_dir):
        try:
            dri_nodes = sorted(
                n for n in os.listdir(dri_dir)
                if n.startswith(('card', 'renderD'))
            )
        except OSError:
            dri_nodes = []
    nvidia = None
    nvidia_smi = which_fn('nvidia-smi')
    if nvidia_smi:
        rc, out, _ = run_cmd([
            nvidia_smi,
            '--query-gpu=name,driver_version,memory.total',
            '--format=csv,noheader',
        ])
        if rc == 0 and out.strip():
            first = out.strip().splitlines()[0]
            parts = [p.strip() for p in first.split(',')]
            nvidia = {
                'name': parts[0] if len(parts) > 0 else '',
                'driver_version': parts[1] if len(parts) > 1 else '',
                'memory_total': parts[2] if len(parts) > 2 else '',
            }

    if nvidia:
        detail = '%s（驱动 %s%s）' % (
            nvidia['name'],
            nvidia['driver_version'],
            ', %s' % nvidia['memory_total'] if nvidia['memory_total'] else '',
        )
        return {
            'key': 'gpu_driver',
            'name': 'GPU 驱动',
            'status': OK,
            'detail': detail,
            'hints': [],
            'data': {
                'nvidia': nvidia,
                'dri_nodes': dri_nodes,
            },
        }
    if dri_nodes:
        desc = '/dev/dri: ' + ', '.join(dri_nodes)
        return {
            'key': 'gpu_driver',
            'name': 'GPU 驱动',
            'status': OK,
            'detail': '检测到图形设备 %s（无 nvidia-smi）' % desc,
            'hints': [],
            'data': {
                'nvidia': None,
                'dri_nodes': dri_nodes,
            },
        }
    return {
        'key': 'gpu_driver',
        'name': 'GPU 驱动',
        'status': WARN if (allow_software or allow_software_from_env(env)) else FAIL,
        'detail': '未检测到 NVIDIA 驱动或 /dev/dri',
        'hints': [
            '确认 GPU 驱动已安装（nvidia-smi / Mesa DRI）',
            '无 GPU 环境若确需软渲染调试，请显式传 --allow-software-render 或设 %s=1'
            % ALLOW_SOFTWARE_ENV,
        ],
        'data': {'nvidia': None, 'dri_nodes': []},
    }


def probe_render_accel(*, want_gui=True, allow_software=False,
                       gui_render_backend='auto', env=None,
                       run_cmd=_default_run_cmd, which_fn=shutil.which):
    """校验 OpenGL / EGL 硬件加速；非显式允许时检出 llvmpipe 直接 FAIL。"""
    base_env = dict(os.environ if env is None else env)
    allow_sw = bool(allow_software or allow_software_from_env(base_env, gui_render_backend))
    display = base_env.get('DISPLAY', '')

    probe_env = dict(base_env)
    backend_norm = (gui_render_backend or 'auto').strip().lower()
    effective_backend = 'system-default'
    if backend_norm == 'software':
        probe_env.update({
            'LIBGL_ALWAYS_SOFTWARE': '1',
            'MESA_LOADER_DRIVER_OVERRIDE': 'swrast',
            'GALLIUM_DRIVER': 'llvmpipe',
        })
        effective_backend = 'software'

    glx = None
    glxinfo = which_fn('glxinfo')
    if display and glxinfo:
        rc, out, _ = run_cmd([glxinfo, '-B'], env=probe_env)
        if rc == 0:
            glx = _parse_glxinfo(out)

    egl = None
    eglinfo = which_fn('eglinfo')
    if eglinfo:
        rc, out, _ = run_cmd([eglinfo, '-B'], env=probe_env)
        if out and out.strip():
            parsed_egl = _parse_eglinfo(out)
            if parsed_egl['renderer'] or parsed_egl['vendors']:
                egl = parsed_egl

    glx_renderer = glx['renderer'] if glx else None
    egl_renderer = egl['renderer'] if egl else None
    primary_renderer = glx_renderer if (want_gui and glx_renderer) else (egl_renderer or glx_renderer)
    forced_sw_env = (
        probe_env.get('LIBGL_ALWAYS_SOFTWARE', '').strip().lower() in ('1', 'true', 'yes')
        or is_software_renderer(probe_env.get('GALLIUM_DRIVER', ''))
        or is_software_renderer(probe_env.get('MESA_LOADER_DRIVER_OVERRIDE', ''))
    )
    sw_detected = bool(
        forced_sw_env
        or (primary_renderer and is_software_renderer(primary_renderer))
        or (want_gui and glx_renderer and is_software_renderer(glx_renderer))
        or (not want_gui and egl_renderer and is_software_renderer(egl_renderer))
    )

    data = {
        'want_gui': bool(want_gui),
        'allow_software': allow_sw,
        'gui_render_backend': backend_norm,
        'effective_backend': effective_backend,
        'display': display,
        'glx_renderer': glx_renderer,
        'glx_direct': glx['direct_rendering'] if glx else None,
        'egl_renderer': egl_renderer,
        'primary_renderer': primary_renderer,
        'is_software': sw_detected,
    }

    if sw_detected:
        renderer_label = primary_renderer or probe_env.get('GALLIUM_DRIVER') or 'llvmpipe'
        if allow_sw:
            return {
                'key': 'render_accel',
                'name': '硬件渲染加速',
                'status': WARN,
                'detail': '软件渲染 %s（已显式允许，CPU 开销高）' % renderer_label,
                'hints': ['仅建议用于临时排障；性能基线与日常演示请使用硬件加速'],
                'data': data,
            }
        return {
            'key': 'render_accel',
            'name': '硬件渲染加速',
            'status': FAIL,
            'detail': '检测到软件渲染 %s（llvmpipe/swrast 禁止隐式退化）' % renderer_label,
            'hints': [
                '原生 Linux：检查 NVIDIA/Mesa 驱动并取消 LIBGL_ALWAYS_SOFTWARE / GALLIUM_DRIVER=llvmpipe',
                '若确需软件渲染调试，请显式传 --gui-render-backend software 或设 %s=1'
                % ALLOW_SOFTWARE_ENV,
            ],
            'data': data,
        }

    if primary_renderer:
        direct_note = ''
        if glx and glx['direct_rendering'] is False and want_gui:
            return {
                'key': 'render_accel',
                'name': '硬件渲染加速',
                'status': FAIL,
                'detail': '%s 但 direct rendering=No' % primary_renderer,
                'hints': ['检查 X11/GLX 直接渲染权限（video/render 组或驱动配置）'],
                'data': data,
            }
        if glx and glx['direct_rendering'] is True:
            direct_note = ' · direct rendering'
        mode_tag = 'GLX+EGL' if (glx_renderer and egl_renderer) else ('GLX' if glx_renderer else 'EGL')
        return {
            'key': 'render_accel',
            'name': '硬件渲染加速',
            'status': OK,
            'detail': '%s（%s%s, backend=%s）' % (
                primary_renderer, mode_tag, direct_note, effective_backend),
            'hints': [],
            'data': data,
        }

    if want_gui and not display:
        return {
            'key': 'render_accel',
            'name': '硬件渲染加速',
            'status': FAIL,
            'detail': 'GUI 模式需要 DISPLAY 且未探测到可用 EGL/GLX 渲染器',
            'hints': ['设置 DISPLAY（X11/XWayland）或改用 --headless'],
            'data': data,
        }

    return {
        'key': 'render_accel',
        'name': '硬件渲染加速',
        'status': WARN,
        'detail': '未安装 glxinfo/eglinfo，无法直接读取渲染器字符串（backend=%s）' % effective_backend,
        'hints': ['安装 mesa-utils 以启用 GLX/EGL 渲染器自检：sudo apt install mesa-utils'],
        'data': data,
    }


def probe_shm(*, path=SHM_PATH, min_free_mb=SHM_MIN_FREE_MB,
              warn_free_mb=SHM_WARN_FREE_MB, warn_segments=SHM_WARN_SEGMENTS):
    """检查 `/dev/shm` 可用空间与 FastDDS 共享内存残留段数。"""
    try:
        st = os.statvfs(path)
        total_mb = (st.f_frsize * st.f_blocks) / (1024.0 * 1024.0)
        free_mb = (st.f_frsize * st.f_bavail) / (1024.0 * 1024.0)
        used_pct = 0.0 if total_mb <= 0 else (1.0 - free_mb / total_mb) * 100.0
    except OSError as exc:
        return {
            'key': 'shm',
            'name': '/dev/shm 空间',
            'status': FAIL,
            'detail': '无法读取 %s：%s' % (path, exc),
            'hints': ['确认 tmpfs 已挂载到 /dev/shm'],
            'data': {'path': path, 'total_mb': None, 'free_mb': None,
                     'used_pct': None, 'fastrtps_segments': None},
        }

    try:
        segments = sum(1 for n in os.listdir(path) if n.startswith('fastrtps'))
    except OSError:
        segments = None

    data = {
        'path': path,
        'total_mb': round(total_mb, 1),
        'free_mb': round(free_mb, 1),
        'used_pct': round(used_pct, 1),
        'fastrtps_segments': segments,
        'min_free_mb': min_free_mb,
        'warn_free_mb': warn_free_mb,
        'warn_segments': warn_segments,
    }
    seg_note = '' if segments is None else (' · fastrtps 段 %d' % segments)
    base_detail = '可用 %.0f MB / 共 %.0f MB（已用 %.1f%%%s）' % (
        free_mb, total_mb, used_pct, seg_note)

    if free_mb < min_free_mb:
        return {
            'key': 'shm',
            'name': '/dev/shm 空间',
            'status': FAIL,
            'detail': '%s < 下限 %.0f MB' % (base_detail, min_free_mb),
            'hints': [
                'FastDDS 16 MB SHM 段在 /dev/shm 不足时会丢帧或崩溃',
                '确认无 ROS 进程后清理残留：rm -f /dev/shm/fastrtps_* 或扩容 tmpfs',
            ],
            'data': data,
        }
    if free_mb < warn_free_mb or (segments is not None and segments >= warn_segments):
        hints = []
        if segments is not None and segments >= warn_segments:
            hints.append('确认无 ROS 进程后可清理：rm -f /dev/shm/fastrtps_*')
        if free_mb < warn_free_mb:
            hints.append('建议为 /dev/shm 预留 ≥ %.0f MB 空闲空间' % warn_free_mb)
        return {
            'key': 'shm',
            'name': '/dev/shm 空间',
            'status': WARN,
            'detail': base_detail,
            'hints': hints,
            'data': data,
        }
    return {
        'key': 'shm',
        'name': '/dev/shm 空间',
        'status': OK,
        'detail': base_detail,
        'hints': [],
        'data': data,
    }


def probe_lo_flags(*, path=LO_FLAGS_PATH):
    """读取 `/sys/class/net/lo/flags` 状态与组播能力，推导 DDS 传输口径。"""
    try:
        raw_text = Path(path).read_text(encoding='utf-8').strip()
        flags = int(raw_text, 16)
    except (OSError, ValueError) as exc:
        return {
            'key': 'lo_flags',
            'name': '回环网卡 lo 状态',
            'status': FAIL,
            'detail': '无法读取 %s：%s' % (path, exc),
            'hints': ['确认 Linux 网络命名空间中存在 lo 接口'],
            'data': {'path': path, 'raw': None, 'flags': None, 'names': [],
                     'up': False, 'multicast': False, 'recommended_policy': 'subnet-shm'},
        }

    names = decode_lo_flags(flags)
    is_up = bool(flags & IFF_UP) and bool(flags & IFF_LOOPBACK)
    has_mc = bool(flags & IFF_MULTICAST)
    policy = 'localhost-udp' if has_mc else 'subnet-shm'
    data = {
        'path': path,
        'raw': hex(flags),
        'flags': flags,
        'names': names,
        'up': is_up,
        'multicast': has_mc,
        'recommended_policy': policy,
    }
    if not is_up:
        return {
            'key': 'lo_flags',
            'name': '回环网卡 lo 状态',
            'status': FAIL,
            'detail': 'flags=%s (%s)：lo 未 UP' % (hex(flags), '|'.join(names) or 'NONE'),
            'hints': ['启用回环接口：sudo ip link set lo up'],
            'data': data,
        }
    detail = 'flags=%s (%s) · multicast=%s → DDS %s' % (
        hex(flags), '|'.join(names), 'yes' if has_mc else 'no', policy)
    return {
        'key': 'lo_flags',
        'name': '回环网卡 lo 状态',
        'status': OK,
        'detail': detail,
        'hints': [],
        'data': data,
    }


def audit_world_physics(world_sdf_path):
    """审计 `agc_world.sdf` 物理步长与冗余地面碰撞体。"""
    path = Path(world_sdf_path)
    if not path.is_file():
        return {
            'key': 'world_physics',
            'name': 'SDF 物理碰撞审计',
            'status': FAIL,
            'detail': '缺少世界文件：%s' % path,
            'hints': ['确认 src/agc_sim/worlds/agc_world.sdf 存在'],
            'data': {'path': str(path)},
        }

    root = ElementTree.parse(path).getroot()
    world = root.find('world')
    physics = world.find('physics') if world is not None else None
    step_s = float(physics.findtext('max_step_size', '0')) if physics is not None else None
    rate_hz = float(physics.findtext('real_time_update_rate', '0')) if physics is not None else None
    rtf_target = float(physics.findtext('real_time_factor', '0')) if physics is not None else None
    engine = physics.attrib.get('type', 'unknown') if physics is not None else 'unknown'

    models = world.findall('model') if world is not None else []
    ground_plane_collisions = 0
    decor_models = 0
    decor_with_collision = []
    other_collisions = 0
    total_collisions = 0
    total_visuals = 0

    for model in models:
        name = model.attrib.get('name', '')
        c_count = len(model.findall('.//collision'))
        v_count = len(model.findall('.//visual'))
        total_collisions += c_count
        total_visuals += v_count
        if name == 'ground_plane':
            ground_plane_collisions += c_count
        elif name.startswith(GROUND_DECOR_PREFIXES):
            decor_models += 1
            if c_count > 0:
                decor_with_collision.append(name)
        else:
            other_collisions += c_count

    data = {
        'path': str(path),
        'engine': engine,
        'max_step_size_s': step_s,
        'real_time_update_rate_hz': rate_hz,
        'real_time_factor_target': rtf_target,
        'total_models': len(models),
        'total_collisions': total_collisions,
        'total_visuals': total_visuals,
        'ground_plane_collisions': ground_plane_collisions,
        'decor_models': decor_models,
        'decor_collision_count': len(decor_with_collision),
        'decor_with_collision': decor_with_collision[:10],
        'other_collisions': other_collisions,
    }
    if ground_plane_collisions != 1:
        return {
            'key': 'world_physics',
            'name': 'SDF 物理碰撞审计',
            'status': FAIL,
            'detail': 'ground_plane 碰撞体数=%d（期望 1）' % ground_plane_collisions,
            'hints': ['保留唯一 ground_plane 支承碰撞平面'],
            'data': data,
        }
    if decor_with_collision:
        return {
            'key': 'world_physics',
            'name': 'SDF 物理碰撞审计',
            'status': FAIL,
            'detail': '%d 块纯装饰地表层仍挂 <collision>（总碰撞 %d，步长 %.0f Hz）' % (
                len(decor_with_collision), total_collisions, rate_hz or 0.0),
            'hints': ['移除 road_/apron_/curb_/bay_/drain_/gravel_/green_ 上的冗余 <collision>'],
            'data': data,
        }
    return {
        'key': 'world_physics',
        'name': 'SDF 物理碰撞审计',
        'status': OK,
        'detail': '引擎 %s %.0f Hz（dt=%.4fs）· 唯一地面碰撞 1 · 装饰层碰撞 0/%d' % (
            engine, rate_hz or 0.0, step_s or 0.0, decor_models),
        'hints': [],
        'data': data,
    }


def run_preflight_checks(root, *, want_gui=True, allow_software=False,
                         gui_render_backend='auto', env=None,
                         run_cmd=_default_run_cmd, which_fn=shutil.which):
    """运行 P0-1 全部宿主机环境、渲染与世界物理预检。"""
    world_sdf = Path(root) / 'src' / 'agc_sim' / 'worlds' / 'agc_world.sdf'
    checks = [
        probe_gpu_driver(run_cmd=run_cmd, which_fn=which_fn, env=env,
                         allow_software=allow_software or allow_software_from_env(env, gui_render_backend)),
        probe_render_accel(
            want_gui=want_gui,
            allow_software=allow_software,
            gui_render_backend=gui_render_backend,
            env=env,
            run_cmd=run_cmd,
            which_fn=which_fn,
        ),
        probe_shm(),
        probe_lo_flags(),
        audit_world_physics(world_sdf),
    ]
    counts = {}
    for item in checks:
        counts[item['status']] = counts.get(item['status'], 0) + 1
    return {
        'schema': 'agc-p0-preflight-v1',
        'checked_at_unix_s': round(time.time(), 3),
        'ok': counts.get(FAIL, 0) == 0,
        'counts': counts,
        'checks': checks,
    }


# --------------------------------------------------------------------------------------
# 进程热点画像（纯 /proc 采样，无子进程开销）
# --------------------------------------------------------------------------------------

def classify_process(cmdline, comm=''):
    """将进程命令行归入 P0-1 关注桶；非本项目进程返回 None。"""
    cmd = (cmdline or '').strip()
    if not cmd:
        return None
    low = cmd.lower()
    # 排除本采样/测试/编辑脚本自身，避免把监控器算作仿真热点。
    if ('perf_baseline.py' in low or 'check_env_preflight.py' in low or 'pytest' in low
            or re.search(r'(?:^|[ /])ros2\s+launch\s', low)):
        return None
    if 'gz' in low and ('sim' in low or 'gazebo' in low):
        tokens = cmd.split()
        if any(t in ('-g', '--gui', 'gui') for t in tokens) or 'gz-sim-gui' in low:
            return 'gz_gui'
        if 'gz sim' in low or 'gz-sim' in low or 'ign gazebo' in low:
            return 'gz_server'
    if re.search(r'(?:^|/)component_container(?:_mt|_isolated)?\s', low) and (
            re.search(r'(?:^|\s)__node:=agc_perception_container(?:\s|$)', low)):
        return 'agc_perception_container'
    if 'parameter_bridge' in low or 'ros_gz_bridge' in low:
        return 'ros_gz_bridge'
    if 'nadir_projection' in low:
        return 'nadir_projection'
    if 'map_adapter' in low:
        return 'map_adapter'
    if re.search(r'(?:^|[ /])ground_safety_filter(?:\s|$)', low):
        return 'ground_safety_filter'
    if re.search(r'(?:^|[ /])task_manager(?:\s|$)', low):
        return 'task_manager'
    if 'microxrceagent' in low:
        return 'uxrce_agent'
    if 'px4_sitl_default/bin/px4' in low or comm == 'px4' or re.search(r'(^|/)px4(\s|$)', low):
        return 'px4'
    if 'rviz2' in low:
        return 'rviz2'
    if any(kw in low for kw in _OTHER_AGC_KEYWORDS):
        # 避免把 workbench 自身 HTTP 服务算进仿真节点。
        if 'scripts/demo/workbench.py' in low or 'scripts/demo/main.py' in low:
            return None
        return 'other_agc'
    return None


def _read_proc_entry(pid, proc_root='/proc'):
    base = os.path.join(proc_root, str(pid))
    try:
        with open(os.path.join(base, 'cmdline'), 'rb') as fh:
            raw_cmd = fh.read()
        cmdline = raw_cmd.replace(b'\x00', b' ').decode('utf-8', 'replace').strip()
        with open(os.path.join(base, 'stat'), 'r', encoding='utf-8', errors='replace') as fh:
            stat_text = fh.read()
        rparen = stat_text.rfind(')')
        lparen = stat_text.find('(')
        if lparen < 0 or rparen < 0:
            return None
        comm = stat_text[lparen + 1:rparen]
        fields = stat_text[rparen + 2:].split()
        # fields[11]=utime, fields[12]=stime (1-based: 14, 15)
        cpu_ticks = int(fields[11]) + int(fields[12])
        ppid = int(fields[1])
        start_ticks = int(fields[19]) if len(fields) > 19 else None
        rss_kb = hwm_kb = None
        with open(os.path.join(base, 'status'), 'r', encoding='utf-8', errors='replace') as fh:
            for line in fh:
                if line.startswith('VmRSS:'):
                    rss_kb = int(line.split()[1])
                elif line.startswith('VmHWM:'):
                    hwm_kb = int(line.split()[1])
                if rss_kb is not None and hwm_kb is not None:
                    break
    except (OSError, ValueError, IndexError):
        return None
    return {
        'pid': pid,
        'ppid': ppid,
        'start_ticks': start_ticks,
        'comm': comm,
        'cmdline': cmdline,
        'cpu_ticks': cpu_ticks,
        'rss_mb': rss_kb / 1024.0 if rss_kb is not None else None,
        'rss_hwm_mb': hwm_kb / 1024.0 if hwm_kb is not None else None,
    }


class ProcessProfiler:
    """增量式 `/proc` 进程 CPU% 与 RSS 内存采样器。"""

    def __init__(self, proc_root='/proc', clk_tck=None, clock_fn=time.monotonic, root_pid=None):
        self.proc_root = proc_root
        self.clk_tck = float(clk_tck or os.sysconf('SC_CLK_TCK'))
        self.clock_fn = clock_fn
        self.root_pid = root_pid
        self._prev_ticks = {}
        self._prev_ts = None

    def sample(self):
        now = self.clock_fn()
        dt = None if self._prev_ts is None else max(1e-6, now - self._prev_ts)
        cur_ticks = {}
        buckets = {
            key: {'key': key, 'label': label, 'count': 0, 'pids': [],
                  'cpu_pct': 0.0, 'rss_mb': 0.0, 'rss_count': 0, 'rss_hwm_mb_max': None}
            for key, label in PROCESS_BUCKETS
        }

        try:
            entries = os.listdir(self.proc_root)
        except OSError:
            entries = []
        infos = {}
        children = {}
        for name in entries:
            if name.isdigit():
                info = _read_proc_entry(int(name), self.proc_root)
                if info is not None:
                    infos[info['pid']] = info
                    if self.root_pid is not None:
                        children.setdefault(info['ppid'], []).append(info['pid'])
        pids = infos
        if self.root_pid is not None:
            # ROS launch typically calls setsid, so process group matching would drop its children.
            pids = set()
            remaining = list(children.get(self.root_pid, ()))
            while remaining:
                pid = remaining.pop()
                if pid not in pids:
                    pids.add(pid)
                    remaining.extend(children.get(pid, ()))

        for pid in sorted(pids):
            info = infos[pid]
            bucket = classify_process(info['cmdline'], info['comm'])
            if bucket is None:
                continue
            identity = (pid, info['start_ticks'])
            cur_ticks[identity] = info['cpu_ticks']
            cpu_pct = 0.0
            if dt is not None and identity in self._prev_ticks:
                delta_ticks = max(0, info['cpu_ticks'] - self._prev_ticks[identity])
                cpu_pct = (delta_ticks / self.clk_tck) / dt * 100.0
            slot = buckets[bucket]
            slot['count'] += 1
            slot['pids'].append(pid)
            slot['cpu_pct'] += cpu_pct
            if info['rss_mb'] is not None:
                slot['rss_mb'] += info['rss_mb']
                slot['rss_count'] += 1
            if info['rss_hwm_mb'] is not None:
                slot['rss_hwm_mb_max'] = max(slot['rss_hwm_mb_max'] or 0, info['rss_hwm_mb'])

        self._prev_ticks = cur_ticks
        self._prev_ts = now

        rows = []
        total_cpu = 0.0
        total_rss = 0.0
        total_count = rss_count = 0
        for key, _ in PROCESS_BUCKETS:
            slot = buckets[key]
            slot['cpu_pct'] = round(slot['cpu_pct'], 1)
            slot['rss_mb'] = round(slot['rss_mb'], 1)
            rows.append(slot)
            total_cpu += slot['cpu_pct']
            total_rss += slot['rss_mb']
            total_count += slot['count']
            rss_count += slot['rss_count']

        return {
            'sampled_at_unix_s': round(time.time(), 3),
            'dt_s': None if dt is None else round(dt, 3),
            'cpu_ready': dt is not None,
            'totals': {
                'count': total_count,
                'rss_count': rss_count,
                'cpu_pct': round(total_cpu, 1),
                'rss_mb': round(total_rss, 1),
            },
            'processes': rows,
        }


# --------------------------------------------------------------------------------------
# Gazebo `gz stats` 解析与实时 RTF 估算
# --------------------------------------------------------------------------------------

def parse_gz_stats_text(text):
    """解析 `gz topic -e -n 1 -t /world/agc_world/stats` 文本输出。"""
    if not text or not text.strip():
        return None

    def _block_sec(block_name):
        m = re.search(
            r'%s\s*\{([^}]*)\}' % re.escape(block_name), text, re.S)
        if not m:
            return None
        body = m.group(1)
        sec_m = re.search(r'\bsec:\s*(-?\d+)', body)
        nsec_m = re.search(r'\bnsec:\s*(-?\d+)', body)
        sec = int(sec_m.group(1)) if sec_m else 0
        nsec = int(nsec_m.group(1)) if nsec_m else 0
        return sec + nsec * 1e-9

    rtf_m = re.search(r'\breal_time_factor:\s*([0-9.eE+-]+)', text)
    iter_m = re.search(r'\biterations:\s*(\d+)', text)
    paused_m = re.search(r'\bpaused:\s*(true|false)', text)
    sim_s = _block_sec('sim_time')
    real_s = _block_sec('real_time')
    step_s = _block_sec('step_size')
    if rtf_m is None and sim_s is None and iter_m is None:
        return None
    return {
        'real_time_factor': float(rtf_m.group(1)) if rtf_m else None,
        'sim_time_s': round(sim_s, 3) if sim_s is not None else None,
        'real_time_s': round(real_s, 3) if real_s is not None else None,
        'step_size_s': step_s,
        'iterations': int(iter_m.group(1)) if iter_m else None,
        'paused': (paused_m.group(1) == 'true') if paused_m else None,
    }


def probe_gz_stats(world='agc_world', timeout_s=2.0, run_cmd=_default_run_cmd,
                   which_fn=shutil.which):
    """采集单帧 Gazebo `/world/<world>/stats`。"""
    gz = which_fn('gz')
    if not gz:
        return None
    rc, out, _ = run_cmd(
        [gz, 'topic', '-e', '-n', '1', '-t', '/world/%s/stats' % world],
        timeout=timeout_s,
    )
    if rc != 0:
        return None
    return parse_gz_stats_text(out)


class ClockRtfTracker:
    """基于 `/clock` 的滑动窗口 RTF 估算器（无需轮询子进程）。"""

    def __init__(self, window_s=2.0, clock_fn=time.monotonic):
        self.window_s = float(window_s)
        self.clock_fn = clock_fn
        self._samples = deque()

    def update(self, sim_s, wall_s=None):
        if sim_s is None:
            return
        now = self.clock_fn() if wall_s is None else float(wall_s)
        sim_val = float(sim_s)
        # 仿真复位导致时钟回退时重置窗口，避免出现负 RTF。
        if self._samples and sim_val < self._samples[-1][1]:
            self._samples.clear()
        self._samples.append((now, sim_val))
        cutoff = now - self.window_s
        while len(self._samples) > 2 and self._samples[0][0] < cutoff:
            self._samples.popleft()

    def snapshot(self, now_s=None):
        if not self._samples:
            return {'rtf': None, 'sim_s': None, 'age_s': None}
        now = self.clock_fn() if now_s is None else float(now_s)
        last_w, last_sim = self._samples[-1]
        age = max(0.0, now - last_w)
        rtf = None
        if len(self._samples) >= 2:
            first_w, first_sim = self._samples[0]
            dw = last_w - first_w
            if dw >= 0.2:
                rtf = round(max(0.0, (last_sim - first_sim) / dw), 3)
        return {
            'rtf': rtf,
            'sim_s': round(last_sim, 2),
            'age_s': round(age, 2),
        }


# --------------------------------------------------------------------------------------
# DDS 话题带宽统计（raw=True 零反序列化采样 + 离线纯核）
# --------------------------------------------------------------------------------------

class NadirFrameMeter:
    """从已有 DDS raw 订阅读取 Image 的 CDR 头，跳过整幅像素。"""

    TOPIC = '/agc/air/nadir/depth'

    def __init__(self):
        self.samples = 0
        self.rejected = 0
        self.first = self.last = None
        self.shapes = set()
        self.sim_monotonic = True

    def record(self, raw, wall_s):
        try:
            # Jazzy Image 用 CDR XCDR1：4 字节封装头，随后 Header 和 uint32 height/width。
            endian = {b'\x00\x00': '>', b'\x00\x01': '<'}[raw[:2]]
            sec, ns, frame_len = struct.unpack_from(endian + 'iII', raw, 4)
            image_offset = (16 + frame_len + 3) & ~3
            height, width = struct.unpack_from(endian + 'II', raw, image_offset)
            if not frame_len or not (0 <= ns < 1_000_000_000) or not height or not width:
                raise ValueError('invalid Image header')
        except (KeyError, struct.error, ValueError):
            self.rejected += 1
            return
        sim_ns = sec * 1_000_000_000 + ns
        if self.last is not None and sim_ns <= self.last[0]:
            self.sim_monotonic = False
        self.samples += 1
        self.shapes.add((width, height))
        self.last = (sim_ns, wall_s)
        if self.first is None:
            self.first = self.last

    def snapshot(self):
        sim_hz = wall_hz = None
        if self.samples >= 2 and not self.rejected:
            sim_duration = (self.last[0] - self.first[0]) / 1e9
            wall_duration = self.last[1] - self.first[1]
            if self.sim_monotonic and sim_duration > 0:
                sim_hz = round((self.samples - 1) / sim_duration, 3)
            if wall_duration > 0:
                wall_hz = round((self.samples - 1) / wall_duration, 3)
        return {'topic': self.TOPIC, 'frame_count': self.samples, 'undecoded_count': self.rejected,
                'resolutions': [{'width': w, 'height': h} for w, h in sorted(self.shapes)],
                'observed_sim_hz': sim_hz, 'observed_wall_hz': wall_hz}


class DdsBandwidthMeter:
    """滑动窗口 DDS 话题字节吞吐率与频率统计。"""

    def __init__(self, topics=DDS_TRACKED_TOPICS, window_s=3.0, clock_fn=time.monotonic,
                 observe_nadir=False):
        self.nadir = NadirFrameMeter() if observe_nadir else None
        self.topics = list(topics)
        self.meta = {t[0]: {'label': t[1], 'category': t[2], 'type': t[3], 'qos': t[4]}
                     for t in self.topics}
        self.window_s = float(window_s)
        self.clock_fn = clock_fn
        self._events = {t[0]: deque() for t in self.topics}
        self._totals = {t[0]: {'bytes': 0, 'msgs': 0} for t in self.topics}
        self._subs = []

    def record_bytes(self, topic, nbytes, now_s=None):
        now = self.clock_fn() if now_s is None else float(now_s)
        size = int(max(0, nbytes))
        if topic not in self._events:
            self._events[topic] = deque()
            self._totals[topic] = {'bytes': 0, 'msgs': 0}
            self.meta.setdefault(topic, {'label': topic, 'category': 'other', 'type': '', 'qos': 'default'})
        self._events[topic].append((now, size))
        self._totals[topic]['bytes'] += size
        self._totals[topic]['msgs'] += 1
        self._prune(topic, now)

    def _prune(self, topic, now):
        cutoff = now - self.window_s
        q = self._events[topic]
        while q and q[0][0] < cutoff:
            q.popleft()

    def _record_raw(self, topic, raw_bytes):
        now = self.clock_fn()
        self.record_bytes(topic, len(raw_bytes), now)
        if self.nadir is not None and topic == NadirFrameMeter.TOPIC:
            self.nadir.record(raw_bytes, now)

    def attach(self, node):
        """将 `raw=True` 订阅挂到已有 `rclpy` 节点（不反序列化像素）。"""
        from agc_control.qos_profiles import (
            control_cmd_qos,
            sensor_stream_qos,
            state_latched_qos,
        )
        from rosidl_runtime_py.utilities import get_message

        qos_map = {
            'sensor': sensor_stream_qos(),
            'latched': state_latched_qos(),
            'default': control_cmd_qos(),
        }
        attached = []
        for topic, _label, _cat, msg_type_str, qos_kind in self.topics:
            try:
                msg_cls = get_message(msg_type_str)
            except Exception:  # noqa: BLE001
                continue
            qos = qos_map.get(qos_kind, qos_map['default'])
            try:
                sub = node.create_subscription(
                    msg_cls,
                    topic,
                    lambda raw_bytes, name=topic: self._record_raw(name, raw_bytes),
                    qos,
                    raw=True,
                )
            except Exception:  # noqa: BLE001
                continue
            self._subs.append(sub)
            attached.append(topic)
        return attached

    def snapshot(self, now_s=None):
        now = self.clock_fn() if now_s is None else float(now_s)
        rows = []
        total_mb_s = 0.0
        by_cat = {}
        for topic, info in self.meta.items():
            self._prune(topic, now)
            q = self._events[topic]
            win_bytes = sum(sz for _, sz in q)
            win_msgs = len(q)
            span = self.window_s
            if win_msgs >= 2:
                span = max(0.5, min(self.window_s, now - q[0][0]))
            mb_s = (win_bytes / (1024.0 * 1024.0)) / span if win_msgs > 0 else 0.0
            hz = win_msgs / span if win_msgs > 0 else 0.0
            avg_kb = (win_bytes / win_msgs) / 1024.0 if win_msgs > 0 else 0.0
            tot = self._totals[topic]
            rows.append({
                'topic': topic,
                'label': info['label'],
                'category': info['category'],
                'mb_s': round(mb_s, 3),
                'hz': round(hz, 1),
                'avg_kb': round(avg_kb, 1),
                'msg_count': tot['msgs'],
                'total_mb': round(tot['bytes'] / (1024.0 * 1024.0), 2),
            })
            total_mb_s += mb_s
            cat = info['category']
            by_cat[cat] = round(by_cat.get(cat, 0.0) + mb_s, 3)

        return {
            'window_s': self.window_s,
            'total_mb_s': round(total_mb_s, 3),
            'by_category_mb_s': by_cat,
            'topics': rows,
        }


# --------------------------------------------------------------------------------------
# 节点单拍耗时分位数统计（ground_safety_filter budget_ms + nadir_projection frame_wall_ms）
# --------------------------------------------------------------------------------------

def percentile_summary(values):
    """计算 P50 / P95 / P99 / 均值 / 最大 / 最小值（空序列返回 None 字段）。"""
    nums = sorted(float(v) for v in values if v is not None)
    if not nums:
        return {
            'n': 0, 'mean': None, 'p50': None, 'p95': None, 'p99': None,
            'max': None, 'min': None,
        }
    n = len(nums)

    def _pct(q):
        idx = min(n - 1, max(0, int(round(q * (n - 1)))))
        return round(nums[idx], 3)

    return {
        'n': n,
        'mean': round(sum(nums) / n, 3),
        'p50': _pct(0.50),
        'p95': _pct(0.95),
        'p99': _pct(0.99),
        'max': round(nums[-1], 3),
        'min': round(nums[0], 3),
    }


class NodeTimingMeter:
    """采集安全层单拍 `budget_ms` 与下视感知 `frame_wall_ms` 分位数（离线纯核 + 按需 ROS 订阅）。"""

    SAFETY_TOPIC = '/agc/ground/safety_status'
    NADIR_TOPIC = '/agc/perception/nadir_timing'

    def __init__(self):
        self.safety_budget_ms = []
        self.safety_state_counts = {}
        self.safety_budget_exceeded = 0
        self.nadir_frame_wall_ms = []
        self.nadir_footprint_points = []
        self.nadir_raw_pixels = []
        self.nadir_status_counts = {}
        self._subs = []

    def record_safety_status(self, payload):
        doc = None
        if isinstance(payload, dict):
            doc = payload
        elif isinstance(payload, str):
            text = payload.strip()
            if text.startswith('{'):
                try:
                    parsed = json.loads(text)
                    if isinstance(parsed, dict):
                        doc = parsed
                except ValueError:
                    doc = None
        if doc is None:
            return
        state = str(doc.get('state') or doc.get('safety_state') or 'UNKNOWN').strip().upper()
        self.safety_state_counts[state] = self.safety_state_counts.get(state, 0) + 1
        if state == 'BUDGET_EXCEEDED' or bool(doc.get('budget_exceeded')):
            self.safety_budget_exceeded += 1
        val = doc.get('budget_ms')
        if val is None:
            val = doc.get('dt_ms')
        if val is not None:
            try:
                fval = float(val)
                if fval >= 0.0 and fval == fval:
                    self.safety_budget_ms.append(fval)
            except (TypeError, ValueError):
                pass

    def record_nadir_timing(self, payload):
        doc = None
        if isinstance(payload, dict):
            doc = payload
        elif isinstance(payload, str):
            text = payload.strip()
            if text.startswith('{'):
                try:
                    parsed = json.loads(text)
                    if isinstance(parsed, dict):
                        doc = parsed
                except ValueError:
                    doc = None
        if doc is None:
            return
        st = str(doc.get('frame_status') or 'unknown').strip()
        self.nadir_status_counts[st] = self.nadir_status_counts.get(st, 0) + 1
        val = doc.get('frame_wall_ms')
        if val is not None:
            try:
                fval = float(val)
                if fval >= 0.0 and fval == fval:
                    self.nadir_frame_wall_ms.append(fval)
            except (TypeError, ValueError):
                pass
        for field, target in (('footprint_points', self.nadir_footprint_points),
                              ('raw_pixels', self.nadir_raw_pixels)):
            if doc.get(field) is not None:
                try:
                    target.append(float(doc[field]))
                except (TypeError, ValueError):
                    pass

    def attach(self, node):
        """订阅 `/agc/ground/safety_status` 与 `/agc/perception/nadir_timing`。

        注意 `/agc/perception/nadir_timing` 由 `nadir_projection` 以 SensorDataQoS（BEST_EFFORT）发布；
        订阅端采用 BEST_EFFORT（DDS 规则下可同时兼容 RELIABLE 与 BEST_EFFORT 发布者）。
        """
        from agc_control.qos_profiles import sensor_stream_qos
        from agc_msgs.msg import GroundSafetyStatus
        from std_msgs.msg import String as RosString

        sub_qos = sensor_stream_qos()
        attached = []
        for topic, msg_type, handler in (
            (self.SAFETY_TOPIC, GroundSafetyStatus, lambda msg: self.record_safety_status(
                {'state': msg.state, 'budget_ms': msg.budget_ms})
                if msg.schema_version == GroundSafetyStatus.VERSION else None),
            (self.NADIR_TOPIC, RosString, lambda msg: self.record_nadir_timing(msg.data)),
        ):
            try:
                sub = node.create_subscription(
                    msg_type,
                    topic,
                    handler,
                    sub_qos,
                )
            except Exception:  # noqa: BLE001
                continue
            self._subs.append(sub)
            attached.append(topic)
        return attached

    def snapshot(self):
        fp = percentile_summary(self.nadir_footprint_points)
        rp = percentile_summary(self.nadir_raw_pixels)
        return {
            'ground_safety_filter': {
                'topic': self.SAFETY_TOPIC,
                'budget_ms': percentile_summary(self.safety_budget_ms),
                'budget_exceeded_count': self.safety_budget_exceeded,
                'state_counts': dict(sorted(self.safety_state_counts.items())),
            },
            'nadir_projection': {
                'topic': self.NADIR_TOPIC,
                'frame_wall_ms': percentile_summary(self.nadir_frame_wall_ms),
                'footprint_points_mean': fp['mean'],
                'raw_pixels_mean': rp['mean'],
                'frame_status_counts': dict(sorted(self.nadir_status_counts.items())),
            },
        }


# --------------------------------------------------------------------------------------
# 仓库版本指纹与函数级 `perf` 热点 / 火焰图折叠栈采集
# --------------------------------------------------------------------------------------

def read_git_revision(root):
    """读取当前仓库 commit hash、分支与脏标记（固化基线分母用）。"""
    repo = str(root)
    rc, sha, _ = _default_run_cmd(['git', '-C', repo, 'rev-parse', 'HEAD'], timeout=3.0)
    rc2, branch, _ = _default_run_cmd(['git', '-C', repo, 'rev-parse', '--abbrev-ref', 'HEAD'], timeout=3.0)
    rc3, st, _ = _default_run_cmd(['git', '-C', repo, 'status', '--porcelain'], timeout=3.0)
    sha_clean = sha.strip() if rc == 0 else None
    return {
        'commit': sha_clean,
        'short_commit': sha_clean[:10] if sha_clean else None,
        'branch': branch.strip() if rc2 == 0 else None,
        'dirty': bool(st.strip()) if rc3 == 0 else None,
    }


def parse_perf_report_top(report_text, limit=12):
    """解析 `perf report --stdio --no-children` 输出中的 Top 热点函数。"""
    rows = []
    line_re = re.compile(r'^\s*(\d+(?:\.\d+)?)%\s+(\S+)\s+(\S+)\s+\[.\]\s+(.+?)\s*$')
    for line in (report_text or '').splitlines():
        m = line_re.match(line)
        if not m:
            continue
        rows.append({
            'overhead_pct': float(m.group(1)),
            'command': m.group(2),
            'dso': m.group(3),
            'symbol': m.group(4),
        })
        if len(rows) >= limit:
            break
    return rows


def fold_perf_script(script_text):
    """将 `perf script` 调用栈折叠为 FlameGraph 标准 `a;b;c count` 文本。"""
    counts = {}
    cur_comm = None
    frames = []

    def _flush():
        if cur_comm and frames:
            key = ';'.join([cur_comm] + list(reversed(frames)))
            counts[key] = counts.get(key, 0) + 1

    for raw in (script_text or '').splitlines():
        if not raw.strip():
            _flush()
            cur_comm = None
            frames = []
            continue
        if not raw[0].isspace():
            _flush()
            cur_comm = raw.split()[0]
            frames = []
        else:
            parts = raw.strip().split(None, 2)
            if len(parts) >= 2:
                sym = parts[1].split('+0x', 1)[0]
                frames.append(sym)
    _flush()
    lines = ['%s %d' % (k, v) for k, v in sorted(counts.items(), key=lambda kv: (-kv[1], kv[0]))]
    return '\n'.join(lines) + ('\n' if lines else '')


def capture_perf_hotspots(pids_by_bucket, duration_s, out_dir, *,
                          targets=('gz_server', 'ground_safety_filter'),
                          freq_hz=99,
                          run_cmd=_default_run_cmd,
                          which_fn=shutil.which,
                          paranoid_path='/proc/sys/kernel/perf_event_paranoid'):
    """对目标进程桶采集固定时长 `perf record` 热点与火焰图折叠栈（不越权、权限受限时如实记录）。"""
    perf_bin = which_fn('perf')
    if not perf_bin:
        return {'status': 'perf_missing', 'targets': {}, 'hint': '未安装 perf（linux-tools-generic）'}

    paranoid = None
    try:
        paranoid = int(Path(paranoid_path).read_text(encoding='utf-8').strip())
    except (OSError, ValueError):
        paranoid = None

    if paranoid is not None and paranoid > 1 and hasattr(os, 'geteuid') and os.geteuid() != 0:
        return {
            'status': 'blocked_by_perf_event_paranoid',
            'perf_event_paranoid': paranoid,
            'targets': {},
            'hint': (
                '内核 perf_event_paranoid=%d 禁止非特权采样；'
                '宿主机可执行 `sudo sysctl -w kernel.perf_event_paranoid=1` 后重采' % paranoid
            ),
        }

    out_root = Path(out_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    dur = max(1, int(round(float(duration_s))))
    results = {}
    any_ok = False
    for bucket in targets:
        pids = [int(p) for p in (pids_by_bucket.get(bucket) or []) if int(p) > 0]
        if not pids:
            results[bucket] = {'status': 'no_pid', 'pids': [], 'top_functions': []}
            continue
        data_file = out_root / ('%s.perf.data' % bucket)
        pid_arg = ','.join(str(p) for p in pids)
        rc, _out, err = run_cmd(
            [perf_bin, 'record', '-F', str(int(freq_hz)), '-g', '--call-graph', 'dwarf',
             '-p', pid_arg, '-o', str(data_file), '--', 'sleep', str(dur)],
            timeout=dur + 15.0,
        )
        if rc != 0 or not data_file.is_file():
            results[bucket] = {
                'status': 'record_failed',
                'pids': pids,
                'returncode': rc,
                'error': (err or '').strip()[:300],
                'top_functions': [],
            }
            continue
        rc_r, rep_out, _ = run_cmd(
            [perf_bin, 'report', '--stdio', '--no-children', '--percent-limit', '1.0',
             '-i', str(data_file)],
            timeout=30.0,
        )
        report_file = out_root / ('%s.perf_report.txt' % bucket)
        report_file.write_text(rep_out or '', encoding='utf-8')
        rc_s, scr_out, _ = run_cmd([perf_bin, 'script', '-i', str(data_file)], timeout=30.0)
        folded_file = out_root / ('%s.folded.txt' % bucket)
        folded_text = fold_perf_script(scr_out) if rc_s == 0 else ''
        folded_file.write_text(folded_text, encoding='utf-8')
        any_ok = True
        results[bucket] = {
            'status': 'ok' if rc_r == 0 else 'report_failed',
            'pids': pids,
            'duration_s': dur,
            'perf_data': str(data_file),
            'report_path': str(report_file),
            'folded_stacks_path': str(folded_file),
            'top_functions': parse_perf_report_top(rep_out),
        }
    return {
        'status': 'ok' if any_ok else 'no_samples',
        'perf_event_paranoid': paranoid,
        'duration_s': dur,
        'targets': results,
    }


# --------------------------------------------------------------------------------------
# 历史性能基线加载（供网页工作台仪表盘展示）
# --------------------------------------------------------------------------------------

def load_perf_baselines(root, limit=12):
    """读取 `experiments/perf-baseline/*/baseline.json` 摘要（按时间倒序）。"""
    base_dir = Path(root) / 'experiments' / 'perf-baseline'
    if not base_dir.is_dir():
        return []
    items = []
    for path in sorted(base_dir.glob('*/baseline.json'), reverse=True):
        if len(items) >= limit:
            break
        try:
            doc = json.loads(path.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            continue
        if not isinstance(doc, dict):
            continue
        entries = doc.get('entries') or []
        summary_entries = []
        for entry in entries[:12]:
            if not isinstance(entry, dict):
                continue
            summary_entries.append({
                'scenario': entry.get('scenario'),
                'mode': entry.get('mode'),
                'ablation': entry.get('ablation', 'all_sensors'),
                'status': entry.get('status'),
                'rtf_mean': entry.get('rtf_mean'),
                'total_cpu_pct': entry.get('total_cpu_pct'),
                'total_rss_mb': entry.get('total_rss_mb'),
                'dds_total_mb_s': entry.get('dds_total_mb_s'),
                'renderer': entry.get('renderer'),
            })
        items.append({
            'id': path.parent.name,
            'captured_at': doc.get('captured_at'),
            'host': doc.get('host'),
            'preflight_ok': (doc.get('preflight') or {}).get('ok'),
            'entries': summary_entries,
        })
    return items
