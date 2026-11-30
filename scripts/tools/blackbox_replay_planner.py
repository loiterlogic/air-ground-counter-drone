"""Extract a causal recorded snapshot and run the pure planner (not the online ROS wrapper)."""
from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess

from replay_from_blackbox import MissingInput, executable, parameters, resolve_bag
from blackbox_decode import iter_decoded_messages

CLOCK, GRID, SNAP, NAV = '/clock', '/agc/map', '/agc/map/ground_snapshot', '/agc/map/navigation'
ODOM, GOAL, PATH = '/agc/ground/odom', '/agc/ground/goal', '/agc/ground/path'
ODOM_VALID, GOAL_INFO, TASK = '/agc/ground/odom_valid', '/agc/ground/goal_info', '/agc/task/state'
FRAME = 'agc_world'


def stamp_ns(stamp) -> int:
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise MissingInput('记录中存在非法 ROS 时间戳')
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def pose_xyyaw(pose):
    p, q = pose.position, pose.orientation
    values = (p.x, p.y, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values) or abs(math.hypot(*values[2:]) - 1) > 0.01:
        raise MissingInput('记录中存在非有限位姿或非单位四元数')
    return p.x, p.y, math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def snapshot_at(bag, target_ns):
    """Use bag arrival order, not a nearest/future header; reject ambiguous reset epochs."""
    wanted = (CLOCK, GRID, SNAP, NAV, ODOM, GOAL, PATH, ODOM_VALID, GOAL_INFO, TASK)
    current_clock = None
    this_epoch = {}
    selected = None
    passed = False
    windows = 0
    lower = upper = None
    for item in iter_decoded_messages(bag, wanted, include_publish_time=False):
        if item.topic == CLOCK:
            ns = stamp_ns(item.msg.clock)
            if current_clock is None or ns < current_clock:
                if lower is not None and lower <= target_ns <= upper:
                    windows += 1
                    selected = this_epoch
                lower, this_epoch, passed = ns, {}, False
            upper = current_clock = ns
            if ns > target_ns:
                passed = True
        elif current_clock is not None and not passed:
            this_epoch[item.topic] = (item, current_clock)
    if lower is not None and lower <= target_ns <= upper:
        selected = this_epoch
        windows += 1
    if not windows:
        raise MissingInput('指定模拟时刻不在已录制 /clock 范围内')
    if windows != 1:
        raise MissingInput('时钟回跳后重复经过该时刻；请使用 --bag 指向单 epoch 的切片')
    return selected


def require_frame(topic, msg):
    if msg.header.frame_id != FRAME:
        raise MissingInput(f'{topic} 坐标帧 {msg.header.frame_id!r}，要求 {FRAME!r}；不转换历史帧')


def save_grid(file: Path, grid, start, goal):
    info = grid.info
    org = info.origin.position
    q = info.origin.orientation
    if (not 0 < info.width * info.height <= 10_000_000 or info.resolution <= 0
            or not all(math.isfinite(x) for x in (info.resolution, org.x, org.y))
            or (q.x, q.y, q.z, abs(q.w)) != (0, 0, 0, 1)
            or len(grid.data) != info.width * info.height
            or any(not -1 <= cell <= 100 for cell in grid.data)):
        raise MissingInput('栅格尺寸、分辨率、原点旋转或取值不合法')
    with file.open('x') as f:
        f.write(f'{info.resolution} {org.x} {org.y} {info.width} {info.height}\n')
        for row in range(0, len(grid.data), info.width):
            f.write(' '.join(map(str, grid.data[row:row + info.width])) + '\n')
        f.write(' '.join(map(str, start)) + '\n' + ' '.join(map(str, goal)) + '\n')


def path_diff(online, planned):
    aligned = min(len(online), len(planned))
    positions, headings = [], []
    for left, right in zip(online, planned):
        positions.append(math.dist(left[:2], right[:2]))
        d = left[2] - right[2]
        headings.append(abs(math.atan2(math.sin(d), math.cos(d))))
    return {'recorded_count': len(online), 'replayed_count': len(planned),
            'aligned_index_count': aligned, 'max_xy_m': max(positions, default=None),
            'max_yaw_rad': max(headings, default=None), 'equal': online == planned}


def replay_planner(args, scratch: Path):
    bag = resolve_bag(args.run, args.bag)
    target = round(args.sim_time * 1e9)
    rows = snapshot_at(bag, target)
    map_topic = next((topic for topic in (NAV, SNAP, GRID) if topic in rows), None)
    missing = sorted({ODOM, GOAL} - rows.keys())
    if map_topic is None:
        missing.append('grid snapshot (/agc/map/navigation, /agc/map/ground_snapshot 或 /agc/map)')
    if missing:
        raise MissingInput('该时刻缺 ' + ', '.join(missing) + '；录包用 --include-grids 并包含 goal')
    original_grid = rows[map_topic][0].msg
    if map_topic == NAV and (original_grid.schema_version != original_grid.VERSION or not original_grid.valid):
        raise MissingInput('最近记录的导航栅格无效（不回退到旧地图）')
    snapshot = original_grid.risk if map_topic == NAV else original_grid if map_topic == SNAP else None
    grid = snapshot.map if snapshot is not None else original_grid
    odom = rows[ODOM][0].msg
    goal = rows[GOAL][0].msg
    for topic, msg in ((map_topic, grid), (ODOM, odom), (GOAL, goal)):
        require_frame(topic, msg)
    if ODOM_VALID in rows and not rows[ODOM_VALID][0].msg.data:
        raise MissingInput('最近记录的 /agc/ground/odom_valid 为 false')
    if GOAL_INFO in rows:
        info = rows[GOAL_INFO][0].msg
        if info.schema_version != info.VERSION or not info.valid:
            raise MissingInput('最近记录的 /agc/ground/goal_info 无效或 schema 不匹配')
    source, params = parameters(args.run, 'hybrid_astar_se2_planner', optional=True)
    tracked = {'grid': (map_topic, grid, 'map_timeout_s', 2.0),
               'odom': (ODOM, odom, 'odom_timeout_s', 0.5), 'goal': (GOAL, goal, 'goal_timeout_s', 2.0)}
    selected = {}
    for key, (topic, msg, pname, limit) in tracked.items():
        header_ns = stamp_ns(msg.header.stamp)
        item, arrival_ns = rows[topic]
        age = (target - header_ns) / 1e9
        timeout = float(params.get(pname, limit))
        if not math.isfinite(timeout) or age < 0 or (timeout > 0 and age > timeout):
            raise MissingInput(f'{topic} 的记录 header 距指定时刻 {age:.6f}s（上限 {timeout}s）')
        selected[key] = {'topic': topic, 'record_ns': item.log_time_ns,
                         'arrival_clock_ns': arrival_ns, 'header_ns': header_ns}
    grid_file, output = scratch / 'planner_grid.txt', scratch / 'planner.json'
    gx, gy = goal.pose.position.x, goal.pose.position.y
    speed = odom.twist.twist.linear.x
    if not all(math.isfinite(v) for v in (gx, gy, speed)):
        raise MissingInput('目标或里程计速度非有限')
    save_grid(grid_file, grid, pose_xyyaw(odom.pose.pose), (gx, gy))
    binary = executable('agc_ground', 'planner_replay', args.replay_bin)
    applied = {'planner_algorithm': params.get('planner_algorithm', 'hybrid_astar_se2'),
               'goal_projection_max_m': params.get('goal_projection_max_m', 3.0),
               'goal_reached_tol_m': params.get('goal_reached_tol_m', 0.3)}
    cmd = [binary, str(grid_file), '--planner', str(applied['planner_algorithm']), '--start-speed',
           str(max(0.0, speed)), '--project-goal', str(applied['goal_projection_max_m']),
           str(applied['goal_reached_tol_m']), '--benchmark-json', str(output)]
    for key, flag in [('corridor_enabled', '--no-corridor'), ('optimization_enabled', '--no-optimization')]:
        if params.get(key) is False:
            applied[key] = False
            cmd.append(flag)
    for key, flag in [('search_time_budget_s', '--budget'), ('smoothing_window_m', '--smooth-window'),
                      ('kappa_max', '--kappa-max'), ('w_acc_max', '--w-acc-max')]:
        if key in params:
            value = float(params[key])
            if not math.isfinite(value):
                raise MissingInput(f'规划参数 {key} 非有限')
            applied[key] = value
            cmd += [flag, str(value)]
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=30, check=False)
    planner = json.loads(output.read_text()) if output.is_file() else None
    baseline = {'status': 'missing_online_path'}
    if PATH in rows and planner is not None:
        old = rows[PATH][0].msg
        require_frame(PATH, old)
        baseline = {'status': 'contextual_index_diff', 'header_ns': stamp_ns(old.header.stamp),
                    **path_diff([list(pose_xyyaw(p.pose)) for p in old.poses], planner['poses'])}
    return result.returncode, {
        'status': 'snapshot_replay' if planner is not None else 'planner_error', 'bag': str(bag),
        'sim_time_ns': target, 'selected': selected, 'parameter_source': str(source) if params else None,
        'applied_values': applied, 'baseline': baseline, 'planner': planner, 'diagnostic': result.stderr,
        'raw_grid_only': True, 'self_mask_count': len(snapshot.coarse_indices) if snapshot else None,
        'limitations': ['单次生产纯核；不是线上某个已提交 tick 的输入 trace',
                        '未复现自车清格、旧路径/粘滞目标、回调时间与外层规划/提交预算',
                        '在线路径只作上下文差异；未声称同一请求或逐点等价'],
    }
