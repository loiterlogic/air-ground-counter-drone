"""R2 node-level test for the production run_logger FCO recorder.。
Drives the real `run_logger` executable over synthetic /clock + state + target +。
"""

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
LOGGER = ROOT / 'install/agc_task/lib/agc_task/run_logger'


def _dds_env():
    """DDS 发现范围 / 传输的**单一来源**（与 run_demo.sh / episode_runner 同源）。

 本测试原先写死 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。在 `lo` 无 IFF_MULTICAST
 的机器上（本机 WSL2 即如此）该值让发现 1:1 拓扑稳定零送达——**13 个话题全 0 匹配**，测试必挂，
 却看起来像"记录器逻辑错"。改为按能力探测：能 LOCALHOST 就用 LOCALHOST（原生 Linux
 行为不变），不能则退 `SUBNET`+`SHM`。判据见 docs/conventions/整链排障速查.md#dds-transport。
    """
    sys.path.insert(0, str(ROOT / 'scripts' / 'demo'))
    import dds_transport as sel
    env = {}
    for key, value in sel.env_for().items():
        if value is not None:
            env[key] = value
    return env


def _stamp(t):
    from builtin_interfaces.msg import Time
    sec = int(t)
    return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)))


def _wait_for_dir(path, timeout=8.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if path.is_dir():
            return True
        time.sleep(0.05)
    return False


def _run_logger(tmp_path):
    assert LOGGER.is_file(), 'run_logger executable missing; build agc_task first'
    root = Path(os.environ.get('AGC_TEST_EXPERIMENTS_ROOT', str(tmp_path)))
    run_id = 'node-fco-%d' % os.getpid()
    run_dir = root / 'node-fco-budget' / run_id
    if run_dir.exists():
        pytest.skip('run dir already exists: %s' % run_dir)

    args = [
        str(LOGGER), '--ros-args', '-p', 'use_sim_time:=true',
        '-p', 'experiments_root:=%s' % root,
        '-p', 'campaign:=node-fco-budget',
        '-p', 'scenario:=synthetic',
        '-p', 'seed:=7',
        '-p', 'run_id_override:=%s' % run_id,
        '-p', 'state_topic:=/agc_test/state',
        '-p', 'target_topic:=/agc_test/targets',
        '-p', 'envelope_topic:=/agc_test/envelope',
        '-p', 'ground_odom_topic:=/agc_test/odom',
        '-p', 'odom_valid_topic:=/agc_test/odom_valid',
        '-p', 'scan_topic:=/agc_test/scan',
        '-p', 'safety_status_topic:=/agc_test/safety_status',
        '-p', 'cmd_topic:=/agc_test/cmd',
        '-p', 'cmd_raw_topic:=/agc_test/cmd_raw',
        '-p', 'episode_topic:=/agc_test/episode',
        '-p', 'reset_retries_topic:=/agc_test/reset_retries',
        '-p', 'reset_failed_topic:=/agc_test/reset_failed',
        '-p', 'contact_topic:=/agc_test/contact',
        '-p', 'planner_status_topic:=/agc_test/planner_status',
        '-p', 'ground_path_topic:=/agc_test/path',
        '-p', 'lateral_sample_cap:=8',
        '-p', 'mission_fco_budget_s:=60.0',
        '-p', 'mission_fco_max_gap_s:=1.0',
    ]
    env = dict(os.environ)
    # 子进程与发布侧必须用**同一**发现范围 / 传输，否则两端互相看不见。
    env.update(_dds_env())
    env.setdefault('ROS_DOMAIN_ID', '0')
    log_path = tmp_path / 'run_logger.log'
    with open(log_path, 'w', encoding='utf-8') as log_file:
        proc = subprocess.Popen(args, env=env, stdout=log_file, stderr=subprocess.STDOUT)
    if not _wait_for_dir(run_dir):
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        pytest.fail('run_logger did not create %s\n%s' % (run_dir, log_path.read_text()))
    return proc, run_dir, log_path


def _publish_case():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool, Int32
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from geometry_msgs.msg import TwistStamped, PoseStamped
    from nav_msgs.msg import Path
    from agc_msgs.msg import AgcTaskState, TargetTrackArray, TargetTrack

    # 必须在 rclpy.init **之前**设好：发现范围在 init 时读取，之后再改无效。
    os.environ.update(_dds_env())
    if not rclpy.ok():
        rclpy.init()
    node = Node('agc_test_publisher_%d' % os.getpid())
    pubs = {
        'clock': node.create_publisher(Clock, '/clock', 10),
        'state': node.create_publisher(AgcTaskState, '/agc_test/state', 10),
        'targets': node.create_publisher(TargetTrackArray, '/agc_test/targets', 20),
        'envelope': node.create_publisher(Bool, '/agc_test/envelope', 10),
        'odom': node.create_publisher(Odometry, '/agc_test/odom', 50),
        'odom_valid': node.create_publisher(Bool, '/agc_test/odom_valid', 10),
        'scan': node.create_publisher(LaserScan, '/agc_test/scan', 10),
        # 安全层状态：自研层发布**逐拍心跳**的 JSON（std_msgs/String）。
        'safety_status': node.create_publisher(String, '/agc_test/safety_status', 20),
        'cmd': node.create_publisher(TwistStamped, '/agc_test/cmd', 50),
        'cmd_raw': node.create_publisher(TwistStamped, '/agc_test/cmd_raw', 50),
        'episode': node.create_publisher(
            Int32, '/agc_test/episode', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        'reset_retries': node.create_publisher(
            Int32, '/agc_test/reset_retries', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        'reset_failed': node.create_publisher(
            Bool, '/agc_test/reset_failed', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        'planner_status': node.create_publisher(
            String, '/agc_test/planner_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        'path': node.create_publisher(Path, '/agc_test/path', 5),
    }

    def state(t, code, name, reason):
        msg = AgcTaskState()
        msg.header.stamp = _stamp(t)
        msg.header.frame_id = 'world'
        msg.state = code
        msg.state_name = name
        msg.reason_code = reason
        msg.target_id = 'intruder_uav'
        pubs['state'].publish(msg)

    def target(t):
        arr = TargetTrackArray()
        arr.header.stamp = _stamp(t)
        arr.header.frame_id = 'world'
        track = TargetTrack()
        track.header.stamp = _stamp(t)
        track.header.frame_id = 'world'
        track.target_id = 'intruder_uav'
        track.confidence = 0.9
        track.pose.pose.position.x = 1.0
        track.pose.pose.position.y = 0.5
        arr.tracks = [track]
        pubs['targets'].publish(arr)

    def odom(t):
        msg = Odometry()
        msg.header.stamp = _stamp(t)
        msg.twist.twist.linear.x = 0.0
        # 沿 x 匀速 0.5 m/s 前进：累计路程 = 0.5 * 覆盖时长（用于断言 travel_m 有源）。
        msg.pose.pose.position.x = 0.5 * t
        msg.pose.pose.position.y = 0.3 if t < 1.1 else 0.35
        msg.pose.pose.orientation.w = 1.0
        pubs['odom'].publish(msg)

    def scan(t):
        msg = LaserScan()
        msg.header.stamp = _stamp(t)
        msg.angle_min = -1.0
        msg.angle_max = 1.0
        msg.angle_increment = 0.1
        msg.range_min = 0.1
        msg.range_max = 20.0
        msg.ranges = [float('inf')] * 21
        pubs['scan'].publish(msg)

    safety_status_index = 0

    def safety_status():
        nonlocal safety_status_index
        msg = String()
        statuses = [
            '{"state":"PASS","driving":true,"reason":"clear","v_out":0.0}',
            '{"state":"SLOW","driving":true,"reason":"slow corridor d=3.2","v_out":0.2}',
            '{"state":"STOP_EMERGENCY","driving":false,"reason":"corridor emergency","v_out":0.0}',
            '{"state":"STOP_COLLISION","driving":false,"reason":"swept unknown","v_out":0.0}',
        ]
        msg.data = statuses[safety_status_index % len(statuses)]
        safety_status_index += 1
        pubs['safety_status'].publish(msg)

    def publish_path():
        # 直线路径使 |e_y| 等于 odom 的 y。
        msg = Path()
        msg.header.frame_id = 'world'
        for i in range(60):
            ps = PoseStamped()
            ps.pose.position.x = 0.25 * i
            ps.pose.position.y = 0.0
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        pubs['path'].publish(msg)

    def planner_status(t, failure, failed_attempts):
        msg = String()
        msg.data = ('{"success":%s,"failure":"%s","failed_attempts":%d}'
                    % ('true' if failure == 'none' else 'false', failure, failed_attempts))
        pubs['planner_status'].publish(msg)

    def twist(pub, t):
        msg = TwistStamped()
        msg.header.stamp = _stamp(t)
        pubs[pub].publish(msg)

    # 先等关键发布者被 run_logger 订阅，再开跑。t=0.05 的若干消息是**只发一次**的：
    # `odom_valid` 是 VOLATILE + depth=10 → 那一刻若还没匹配上就**永久丢失**，`odom_valid_ratio`
    # 的分母照常增长而分子永不增，指标静默变 0（不报错、难定位）。
    # 注：`episode` / `reset_retries` / `reset_failed` 是 TRANSIENT_LOCAL，晚订阅者仍能收到
    # 最后一次值，故它们不是丢失源；但同样等齐，保证本 60 s 预算账从
    # 完整匹配开始，避免把发现时延记进 mission 区间。
    # 只等**会真正发布**的关键话题；`contact` 本测试从不发布（run_logger 侧有
    # `if (!contact_topic_.empty)` 才订阅），等它必然超时。
    key_topics = ('clock', 'episode', 'state')
    deadline = time.monotonic() + 5.0
    matched = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)   # 不 spin，发现事件不会被处理
        if all(pubs[k].get_subscription_count() >= 1 for k in key_topics):
            matched = True
            break
    if not matched:
        # 超时只告警不 fail：环境慢不等于记录器逻辑错，别掩盖真正的断言失败位置。
        print('WARN: 关键发布者 5 s 内未全部匹配：%r'
              % {k: pubs[k].get_subscription_count() for k in key_topics})

    end_sim = 6.0
    step = 0.01
    start = time.monotonic()
    for i in range(int(end_sim / step) + 1):
        t = round(i * step, 6)
        pubs['clock'].publish(Clock(clock=_stamp(t)))

        if abs(t - 0.05) < 1e-6:
            pubs['episode'].publish(Int32(data=7))
            pubs['odom_valid'].publish(Bool(data=True))
            pubs['reset_retries'].publish(Int32(data=0))
            pubs['reset_failed'].publish(Bool(data=False))
        if abs(t - 0.2) < 1e-6 or abs(t - 0.25) < 1e-6:
            state(t, AgcTaskState.AIR_SEARCH, 'AIR_SEARCH', 'idle')
        if abs(t - 0.5) < 1e-6 or abs(t - 0.55) < 1e-6:
            state(t, AgcTaskState.TARGET_ACQUIRED, 'TARGET_ACQUIRED', 'target_acquired')
        if abs(t - 1.0) < 1e-6:
            # 诊断用快照。注意 `reset_retries`/`reset_failed` 的发布端在 t=0.05 已发过且此后
            # **不再重发**，所以这里读到 0 不代表链路坏；只有 `clock`/`episode`/`state` 等
            # 周期性或重复发布的话题为 0 才说明 DDS 没通。contact 无发布者，恒为 0 属预期。
            print('publisher matches:', {k: p.get_subscription_count() for k, p in pubs.items()})
        if 0.95 <= t <= 1.05:
            state(t, AgcTaskState.GROUND_APPROACH, 'GROUND_APPROACH', 'ground_approach')
        if 5.0 <= t <= 5.1:
            state(t, AgcTaskState.INTERCEPT_CONFIRMED, 'INTERCEPT_CONFIRMED', 'CAPTURE_NET')
        if 5.5 <= t <= 5.55:
            # 状态定时器会重复发布终态；记录器必须只认一次。
            state(t, AgcTaskState.INTERCEPT_CONFIRMED, 'INTERCEPT_CONFIRMED', 'CAPTURE_NET')

        if t >= 0.5 and t <= 5.0:
            target(t)
            pubs['envelope'].publish(Bool(data=True))

        if abs(t - 0.4) < 1e-6:
            publish_path()

        if abs(t - 2.0) < 1e-6:
            planner_status(t, 'start_collision', 2)
        if abs(t - 2.5) < 1e-6:
            planner_status(t, 'goal_collision', 3)
        if abs(t - 3.0) < 1e-6:
            planner_status(t, 'start_collision', 4)
        if abs(t - 3.5) < 1e-6:
            planner_status(t, 'dynamics_infeasible', 5)
        if abs(t - 4.0) < 1e-6:
            planner_status(t, 'none', 5)

        if abs((t / 0.05) - round(t / 0.05)) < 1e-9:
            odom(t)
            scan(t)
            safety_status()
            twist('cmd', t)
            twist('cmd_raw', t)

        rclpy.spin_once(node, timeout_sec=0)
        due = start + i * step
        sleep = due - time.monotonic()
        if sleep > 0:
            time.sleep(sleep)

    rclpy.spin_once(node, timeout_sec=0)
    node.destroy_node()
    rclpy.shutdown()


def test_run_logger_fixed_budget(tmp_path):
    proc, run_dir, log_path = _run_logger(tmp_path)
    try:
        _publish_case()
        time.sleep(0.5)
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
    log = log_path.read_text(encoding='utf-8', errors='replace')
    assert proc.returncode == 0, log

    summary = json.loads((run_dir / 'metrics' / 'summary.json').read_text())
    block = summary['mission_fco_fixed_budget_v1']
    assert block['definition_version'] == 'mission_fco_fixed_budget_v1'
    assert block['mission_count'] == 1
    mission = block['missions'][0]
    assert mission['t0_verified'] is True
    assert mission['episode_id'] == 7
    assert abs(mission['t0_s'] - 1.0) < 0.1
    assert mission['terminal_seen'] is True
    assert mission['terminal_state'] == 'INTERCEPT_CONFIRMED'
    assert mission['terminal_within_budget'] is True
    assert abs(mission['terminal_s'] - 5.0) < 0.1
    assert abs(mission['known_preterminal_s'] - 4.0) < 0.15
    assert abs(mission['fco_exposure_s'] - 4.0) < 0.15
    assert abs(mission['post_terminal_budget_s'] - 56.0) < 0.15
    assert mission['point_valid'] is True
    assert abs(mission['mission_fco_fraction'] - 4.0 / 60.0) < 0.003
    assert abs(mission['coverage_residual_s']) < 1e-6

    ledger = json.loads((run_dir / 'metrics' / 'mission_fco_intervals.json').read_text())
    assert ledger['definition_version'] == 'mission_fco_fixed_budget_v1'
    rec = ledger['missions'][0]
    intervals = rec['intervals']
    assert intervals[0]['start_s'] == pytest.approx(mission['t0_s'], abs=1e-9)
    assert intervals[-1]['end_s'] == pytest.approx(mission['t0_s'] + 60.0, abs=1e-6)
    known = sum(i['end_s'] - i['start_s'] for i in intervals if i['kind'] == 'known')
    missing = sum(i['end_s'] - i['start_s'] for i in intervals if i['kind'] == 'missing')
    post = sum(i['end_s'] - i['start_s'] for i in intervals if i['kind'] == 'post_terminal')
    fco = sum(i['end_s'] - i['start_s'] for i in intervals if i['kind'] == 'known' and i['fco'])
    assert known == pytest.approx(4.0, abs=0.15)
    assert missing == pytest.approx(0.0, abs=1e-6)
    assert post == pytest.approx(56.0, abs=0.15)
    assert fco == pytest.approx(4.0, abs=0.15)
    assert known + missing + post == pytest.approx(60.0, abs=1e-6)

    # 旧口径字段保留且未改语义。
    assert summary['visibility_metrics']['definition_version'] == 'window_fixed_v1'
    assert summary['visibility_metrics']['window_s'] == 60.0
    assert summary['episode_window_metrics']['window_count'] >= 1
    assert (run_dir / 'config' / 'episode_id.txt').read_text().strip() == '7'
    assert summary['seed'] == 7
    safety = summary['safety_diagnostics']
    assert safety['definition_version'] == 'safety_status_counts_v1'
    assert safety['parse_failures'] == 0
    assert safety['status_msgs'] == sum(safety['state_ticks'].values())
    assert safety['state_ticks']['PASS'] > 0
    assert safety['state_ticks']['SLOW'] > 0
    assert safety['state_ticks']['STOP_EMERGENCY'] > 0
    assert safety['state_ticks']['STOP_COLLISION'] > 0
    assert safety['reason_ticks']['clear'] > 0
    assert safety['reason_ticks']['swept unknown'] > 0

    # 地面运动里程与规划失败计数：ADR-0058 的整链结论依赖这两项，必须在产物里有源。
    motion = summary['ground_motion_metrics']
    assert motion['definition_version'] == 'travel_odom_xy_v1'
    # odom 从 t=0 起每 0.05 s 一拍、x = 0.5·t，累计路程 ≈ 0.5 × 5.95 s ≈ 2.97 m（首拍无增量）。
    assert motion['travel_m'] == pytest.approx(0.5 * 5.95, abs=0.1)
    # 两次 `failure=="start_collision"` 的 planner_status 必须各计一次，成功那次不计。
    assert motion['start_collision_attempts'] == 2
    assert motion['planner_failed_attempts'] == 5
    assert motion['planner_failure_counts'] == {
        'start_collision': 2, 'goal_collision': 1, 'dynamics_infeasible': 1,
    }
    lat = motion['lateral_error_m']
    assert lat['definition_version'] == 'ground_lateral_ey_v1'
    assert lat['n'] > 10, lat
    assert lat['n_total'] == lat['n']
    assert lat['sampled'] is True
    assert 0.3 < lat['mean'] < 0.35
    assert lat['max'] == pytest.approx(0.35)
    assert lat['p95'] == pytest.approx(0.35)
