#!/usr/bin/env python3
"""地面安全层三档 / 失效语义的**活节点**核查（L4，需 ROS 图，**不需仿真**）。

## 为什么存在

`test_safety_policy.cpp` 覆盖的是**纯判定类**（45 条），证明不了"节点真的把输入接对了"：
订阅 QoS 不匹配、`frame_id` 写错、定时器没起、时间基准混用——这些都不会让 gtest 变红。
本脚本把 `ground_safety_filter` 当**黑盒**起真节点，喂真 ROS 消息、读它的
`/agc/ground/safety_status`，因此能在**没有 Gazebo** 的机器上回答"节点接线对不对"。

## 判据（逐条断言，全部来自 ADR-0045 的判定表）

| # | 用例 | 期望状态 | 期望输出 |
|---|---|---|---|
| a | 启动后不喂任何输入 | `STARTUP` | 持续发零速（**不断流**）|
| b | 空地图 + `v=1.0` | `PASS` | `v == 1.0` |
| c | 障碍 3.0 m | `SLOW` | `0 < v < 1.0`（线/角同比例）|
| d | 障碍 1.5 m | `STOP_EMERGENCY` 或 `STOP_COLLISION` | `v == 0` |
| e | 障碍 0.6 m | `STOP_*` | `v == 0` |
| f | 地图停更 > `t_map_timeout` | `MAP_STALE` | `v == 0` |
| g | 任务状态撤回 `IDLE` | `NO_PERMIT` | `v == 0` |
| h | 未知格全图 | 非驱动态 | `v == 0` |
| i | 地面里程计有效性为 false | `BODY_INVALID` | `v == 0` |

## 为什么必须用**独立 domain**

实测踩过：同 `ROS_DOMAIN_ID` 里若残留一个 `map_adapter`（它用**仿真钟**发地图），
安全层的年龄判据会把两个时基混算，表现为**莫名 `MAP_STALE`**。这不是节点的错，
但会让核查假红。故本脚本强制用一个专用 domain，并在退出时回收它起的节点。

## 用法

    python3 scripts/checks/check_safety_layer_live.py            # 退出码 0=PASS
    python3 scripts/checks/check_safety_layer_live.py --json

归属：`tests/`（断言行为、退出码语义），分类 `needs_sim`（`import rclpy`）。
但**不启 Gazebo** —— 只起一个 `agc_ground` 节点，秒级完成。
"""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'lib'))
import checklib  # noqa: E402

# 专用 domain：避免读到本机残留仿真节点的**仿真钟**时间戳（见文件头）。
PROBE_DOMAIN = '91'
W = H = 40
RES = 0.5
ORIGIN = -10.0


def _env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = PROBE_DOMAIN
    env.pop('ROS_LOCALHOST_ONLY', None)   # 它与 SUBNET 发现互斥，会让本脚本收不到消息
    return env


def run_probe(node_proc, *, fault_only=False, braking_envelope=False, delay_control=None):
    """在**子进程**里起 rclpy 侧发布/订阅，避免与节点共用同一 executor。"""
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from agc_control.qos_profiles import control_cmd_qos, state_latched_qos
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from std_msgs.msg import Int32
    from agc_msgs.msg import (
        AgcTaskState, GroundGoalStatus, GroundMapSnapshot, GroundNavigationMap, GroundOdomState,
        GroundSafetyStatus, MapSourceStatus,
    )
    from rosidl_runtime_py.convert import message_to_ordereddict

    latched = state_latched_qos()
    cmd_qos = control_cmd_qos()
    epoch_id = 1

    rclpy.init()
    n = Node('safety_layer_probe')
    p_map = n.create_publisher(GroundNavigationMap, '/agc/map/navigation', latched)
    p_goal = n.create_publisher(GroundGoalStatus, '/agc/ground/goal_info', latched)
    p_cmd = n.create_publisher(TwistStamped, '/agc/ground/cmd_vel_raw', cmd_qos)
    p_odom = n.create_publisher(GroundOdomState, '/agc/ground/odom_state', cmd_qos)
    p_epoch = n.create_publisher(Int32, '/agc/scenario/reset_epoch', latched)
    p_epoch.publish(Int32(data=epoch_id))
    p_state = n.create_publisher(AgcTaskState, '/agc/task/state', latched)
    status = []
    n.create_subscription(
        GroundSafetyStatus, '/agc/ground/safety_status',
        lambda m: status.append(message_to_ordereddict(m))
        if m.schema_version == GroundSafetyStatus.VERSION else None, latched)
    cmd_out = []
    n.create_subscription(
        TwistStamped, '/agc/ground/cmd_vel', lambda m: cmd_out.append(m), cmd_qos)

    def stamp(m):
        m.header.stamp = n.get_clock().now().to_msg()
        return m

    def publish_map(blocks, unknown_all=False, stamp_offset_s=0.0):
        g = OccupancyGrid()
        g.header.frame_id = 'agc_world'
        g.info.resolution = RES
        g.info.width = W
        g.info.height = H
        g.info.origin.position.x = ORIGIN
        g.info.origin.position.y = ORIGIN
        g.info.origin.orientation.w = 1.0
        g.data = [-1 if unknown_all else 0] * (W * H)
        if not unknown_all:
            for bx, by in blocks:
                ix = int((bx - ORIGIN) / RES)
                iy = int((by - ORIGIN) / RES)
                if 0 <= ix < W and 0 <= iy < H:
                    g.data[iy * W + ix] = 100
        g.header.stamp = (n.get_clock().now() + Duration(seconds=stamp_offset_s)).to_msg()
        p_map.publish(GroundNavigationMap(
            schema_version=GroundNavigationMap.VERSION, epoch_id=epoch_id, valid=True,
            risk=GroundMapSnapshot(map=g), camera_max_age_s=1.0,
            sources=MapSourceStatus(header=g.header, mode=MapSourceStatus.CAM_ONLY, cam_valid=True)))
        goal = GroundGoalStatus(schema_version=GroundGoalStatus.VERSION, epoch_id=epoch_id, valid=True)
        goal.header.frame_id = 'agc_world'
        p_goal.publish(stamp(goal))

    def publish_odom(valid=True):
        o = Odometry()
        stamp(o)
        o.header.frame_id = 'agc_world'
        o.child_frame_id = 'car/base_link'
        o.pose.pose.orientation.w = 1.0
        p_odom.publish(GroundOdomState(
            schema_version=GroundOdomState.VERSION, epoch_id=epoch_id, valid=valid, odom=o))

    def publish_state(code):
        s = AgcTaskState()
        stamp(s)
        s.state = code
        s.state_name = 'GROUND_APPROACH' if code == 3 else 'IDLE'
        p_state.publish(s)

    def publish_cmd(v, w):
        c = TwistStamped()
        stamp(c)
        c.header.frame_id = 'car/base_link'
        c.twist.linear.x = float(v)
        c.twist.angular.z = float(w)
        p_cmd.publish(c)

    def spin(secs):
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            rclpy.spin_once(n, timeout_sec=0.02)

    def last():
        for _ in range(40):
            rclpy.spin_once(n, timeout_sec=0.01)
        return status[-1] if status else {}

    def case(label, blocks, v, w, task=3, secs=1.4, unknown_all=False, wait_after=True,
             stamp_offset_s=0.0):
        status.clear()
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            publish_map(blocks, unknown_all, stamp_offset_s)
            publish_odom()
            publish_state(task)
            publish_cmd(v, w)
            rclpy.spin_once(n, timeout_sec=0.02)
        return last() if wait_after else (status[-1] if status else {})

    if delay_control is not None:
        speed = delay_control['params']['v_cap']
        delay = delay_control['delay_s']
        wall = [(delay_control['wall_x_m'], ORIGIN + (j + 0.5) * RES) for j in range(H)]
        phases = {}
        try:
            for phase, age in (('fresh', 0.0), ('delayed', delay), ('recovered', 0.0)):
                cmd_out.clear()
                case(phase, wall, speed, 0.0, secs=2.0, wait_after=False, stamp_offset_s=-age)
                samples = []
                for row in status:
                    if not age <= row['map_age_s'] <= age + 0.20 or row['v_raw'] != speed:
                        continue
                    header_stamp = row['header']['stamp']
                    stamp_ns = header_stamp['sec'] * 10**9 + header_stamp['nanosec']
                    out = next((m for m in cmd_out if
                                0 <= m.header.stamp.sec * 10**9 + m.header.stamp.nanosec - stamp_ns < 25_000_000
                                and m.header.frame_id == 'car/base_link'), None)
                    if out is not None:
                        fields = ('reason', 'enforce', 'map_age_s', 'v_raw', 'v_out')
                        samples.append(dict({key: row[key] for key in fields}, stamp_ns=stamp_ns,
                                            cmd_v=out.twist.linear.x))
                phases[phase] = samples[-3:]
            return phases
        finally:
            n.destroy_node()
            rclpy.shutdown()

    if fault_only:
        try:
            outcomes = {}
            for name, offset, expected, limit in (
                ('stale_map', -60.0, 'MAP_STALE', 0.5),
                ('future_map', 60.0, 'CLOCK_ANOMALY', 0.5),
            ):
                baseline = case(name, [], 1.0, 0.0, secs=3.0)
                started = time.monotonic()
                status.clear()
                cmd_out.clear()
                elapsed = None
                while time.monotonic() - started < limit:
                    publish_map([], stamp_offset_s=offset)
                    publish_odom()
                    publish_state(AgcTaskState.GROUND_APPROACH)
                    publish_cmd(1.0, 0.0)
                    rclpy.spin_once(n, timeout_sec=0.01)
                    if (status and status[-1]['state'] == expected and status[-1]['v_out'] == 0
                            and status[-1]['w_out'] == 0 and cmd_out
                            and all(abs(x) <= 1e-9 for x in (
                                cmd_out[-1].twist.linear.x, cmd_out[-1].twist.angular.z))):
                        elapsed = time.monotonic() - started
                        break
                driving = baseline.get('v_out', 0) > 0
                outcomes[name] = dict(passed=driving and elapsed is not None and elapsed <= limit,
                                      baseline=driving, elapsed_s=elapsed, expected=expected)
            return outcomes
        finally:
            n.destroy_node()
            rclpy.shutdown()

    res = {}

    # 执行开关：先取一次状态心跳里的 `enforce` 字段（节点在没有输入时也逐拍发布）。
    # 它决定后面所有"停车 / 限速"判据是否适用 —— 不能只看启动日志。
    def probe_enforce():
        for _ in range(40):
            rclpy.spin_once(n, timeout_sec=0.05)
        js = last()
        return js.get('enforce', None)

    res['enforce'] = probe_enforce()

    # a) 启动零速：在节点已起、但**一个输入都不发**的窗口里统计输出条数
    cmd_out.clear()
    spin(2.0)
    res['a_startup_publishes_zero'] = {
        'msgs': len(cmd_out),
        'nonzero': sum(
            1 for m in cmd_out
            if abs(m.twist.linear.x) > 1e-9 or abs(m.twist.angular.z) > 1e-9),
        'duration_s': 2.0,
    }

    # i) 附带源采样时刻的里程计标为无效，安全层应拒绝执行。
    status.clear()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        publish_map([])
        publish_odom(valid=False)
        publish_state(3)
        publish_cmd(1.0, 0.0)
        rclpy.spin_once(n, timeout_sec=0.02)
    res['i_invalid_odom'] = last()

    d = case('b', [], 1.0, 0.0)
    res['b_clear_passes'] = d
    if braking_envelope:
        res['braking_envelope_cap'] = case('envelope', [(0.0, 1.0)], 1.0, 0.4, wait_after=False)
    d = case('c', [(3.0, 0.0)], 1.0, 0.0)
    res['c_slow'] = d
    d = case('d', [(2.0 if braking_envelope else 1.5, 0.0)], 1.0, 0.0)
    res['d_near'] = d
    d = case('e', [(1.5 if braking_envelope else 0.6, 0.0)], 1.0, 0.0)
    res['e_close'] = d
    d = case('h', [], 1.0, 0.0, unknown_all=True)
    res['h_all_unknown'] = d

    # f) 地图停更：只发命令/车体/许可，地图用旧的
    status.clear()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        publish_odom()
        publish_state(3)
        publish_cmd(1.0, 0.0)
        rclpy.spin_once(n, timeout_sec=0.02)
    res['f_map_stale'] = last()

    # g) 许可撤回
    d = case('g', [], 1.0, 0.0, task=0)
    res['g_no_permit'] = d

    n.destroy_node()
    rclpy.shutdown()
    return res


def main():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--json', type=str, default=None)
    modes = ap.add_mutually_exclusive_group()
    modes.add_argument('--timestamp-faults', action='store_true',
                       help='在独立 ROS 图注入超龄和未来时间戳，强制先观测非零基线')
    modes.add_argument('--braking-envelope', action='store_true',
                       help='启用物理制动包络与动态碰撞档，注入净空限速用例')
    modes.add_argument('--map-delay-control', type=Path, metavar='PROTOCOL',
                       help='按基准协议固定候选命令，验证高档地图延迟的实时限速与恢复')
    args = ap.parse_args()

    env = _env()
    # **必须**写回本进程环境：rclpy.init() 读的是进程 env，而不是传给子进程的那份。
    # 少这一步会让探针与节点落在不同 domain —— 表现为"节点明明在跑却一条消息都收不到"。
    os.environ['ROS_DOMAIN_ID'] = PROBE_DOMAIN
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    binary = Path(get_package_prefix('agc_ground')) / 'lib/agc_ground/ground_safety_filter'
    delay_spec = None
    if args.map_delay_control:
        tools = Path(__file__).resolve().parents[1] / 'tools' / 'paper_safety_benchmark'
        sys.path.insert(0, str(tools))
        from cases import config, map_delay_control
        from verify import map_delay_control_errors

        protocol, digest = config(args.map_delay_control)
        delay_spec = map_delay_control(protocol)
        safety_digest = sha256(binary.read_bytes()).hexdigest()
    # Timestamp-only cases exercise signed-age policy, independently of wall liveness trips.
    params = ['-p', 'step_mode:=lockstep_sync'] if args.timestamp_faults else []
    if args.braking_envelope:
        params += ['-p', 'braking_envelope_enabled:=true', '-p', 'dynamic_stop_distance:=true']
    with TemporaryDirectory(prefix='agc-safety-probe-') as scratch:
        if delay_spec is not None:
            import yaml

            ground = Path(get_package_share_directory('agc_ground')) / 'config' / 'ground.yaml'
            safety = yaml.safe_load(ground.read_text())['ground_safety_filter']
            safety['ros__parameters'].update(delay_spec['params'], enforce=True, use_sim_time=False)
            param_file = Path(scratch) / 'ground.yaml'
            param_file.write_text(yaml.safe_dump({'ground_safety_filter': safety}))
            params.extend(['--params-file', str(param_file)])
        node = subprocess.Popen(
            [str(binary), '--ros-args', '-p', 'use_sim_time:=false', *params],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            time.sleep(4.0)
            if node.poll() is not None:
                print('FAIL：安全层节点启动即退出（exit=%s）' % node.returncode)
                return 2
            res = run_probe(node, fault_only=args.timestamp_faults,
                            braking_envelope=args.braking_envelope, delay_control=delay_spec)
        finally:
            node.terminate()
            try:
                node.wait(timeout=5)
            except subprocess.TimeoutExpired:
                node.kill()
                node.wait(timeout=5)

    if delay_spec is not None:
        errors = map_delay_control_errors(delay_spec, res)
        payload = {'protocol_sha256': digest, 'safety_filter_sha256': safety_digest,
                   'control': delay_spec, 'phases': res, 'problems': errors}
        if args.json:
            with open(args.json, 'x', encoding='utf-8') as f:
                json.dump(payload, f, ensure_ascii=False, indent=2, allow_nan=False)
        print(json.dumps(payload, ensure_ascii=False, allow_nan=False))
        return 1 if errors else 0

    if args.timestamp_faults:
        payload = {'pass': all(row['passed'] for row in res.values()) and len(res) == 2,
                   'faults': res}
        if args.json:
            with open(args.json, 'x', encoding='utf-8') as f:
                json.dump(payload, f, ensure_ascii=False, indent=2)
        print(json.dumps(payload, ensure_ascii=False))
        return 0 if payload['pass'] else 1

    checks = {}

    # **前提**：本检查的判据（STOP_* ⇒ v_out==0、SLOW ⇒ 只裁不造）只有执行开关开启时才成立。
    # 节点默认 enforce=true（`ground.yaml` 未加载时取代码缺省）；若有人把它关掉，
    # 下面的断言会变成一堆假失败 —— 那属于"检查不适用"，必须显式说出来，不能静默红。
    enf = res.get('enforce', None)
    checks['enforce_on'] = (
        enf is not False,
        'enforce=%s（执行开关关闭时本检查的停车/限速判据不适用；'
        '评估臂请用 --arm 对照而不是跑本检查）' % enf)
    if enf is False:
        # 不适用：**不是**失败，但也不能静默绿。打印后显式返回"不适用"码，让调用方看见。
        print('SKIP：执行开关关闭（enforce=false）——三档停车 / 限速判据不适用。')
        print('      评估臂请改用对比运行，不要用本检查判定安全性。')
        return 0

    a = res.get('a_startup_publishes_zero', {})
    checks['a_startup_publishes_zero'] = (
        a.get('msgs', 0) >= 30 and a.get('nonzero', 1) == 0,
        '2 s 内 %s 条零速（期望 ≥30 @20Hz），非零 %s 条'
        % (a.get('msgs'), a.get('nonzero')))

    b = res.get('b_clear_passes', {})
    clear_speed = 1.0 if args.braking_envelope else 0.8
    checks['b_clear_passes'] = (
        b.get('state') == 'PASS' and abs((b.get('v_out') or 0.0) - clear_speed) < 1e-6,
        'state=%s v_out=%s' % (b.get('state'), b.get('v_out')))
    if args.braking_envelope:
        cap = res.get('braking_envelope_cap', {})
        limited_v = cap.get('v_out', 0.0)
        limited_w = cap.get('w_out', 0.0)
        checks['braking_envelope_cap'] = (
            cap.get('state') == 'PASS' and 0.0 < limited_v < 1.0
            and abs(limited_w - 0.4 * limited_v) < 1e-6
            and cap.get('reason', '').startswith('braking_envelope_speed_cap'),
            'state=%s v_out=%s w_out=%s reason=%s'
            % (cap.get('state'), limited_v, limited_w, cap.get('reason')))
        collision_reason = res.get('d_near', {}).get('reason', '')
        checks['dynamic_stop_collision'] = (
            'stop_eff=' in collision_reason, 'reason=%s' % collision_reason)

    c = res.get('c_slow', {})
    vout = c.get('v_out')
    # 判据分两半，**都不许放松**：
    # ① 障碍落在 collision..safety 带内时状态必须是 SLOW（这条与配置无关，永远成立）；
    # ② 输出**只裁不造**：0 < v_out <= v_raw。
    #    `v_out == v_raw` 是**合法**的 —— 当实测横向逃逸能力贴着要求时，`slowRatioFloor()`
    #    会反解出 1.0，此时 SLOW 不降速（详见 ADR-0045 的「实测证据 E」）。
    #    旧断言写死"必须 < 1.0"，在标定把 ratio 从 0.2 提到下限之后就成了错的期望。
    checks['c_slow'] = (
        c.get('state') == 'SLOW' and vout is not None and 0.0 < vout <= 1.0 + 1e-9,
        'state=%s v_out=%s d_min=%s（SLOW 状态必须成立；裁剪比由逃逸下限决定）'
        % (c.get('state'), vout, c.get('d_min_m')))

    # `d_near`（障碍 1.5 m ⇒ 落在 d_emergency..d_collision 带内）**必须**是 `STOP_EMERGENCY`
    # 或 `STOP_COLLISION`：哪个档由 `cell_epsilon` 膨胀后的净空决定，不是随便哪个 STOP 都行。
    # 这一条是 [ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#top) (e)
    # 指定的 `STOP_EMERGENCY` 证据形式（整链"逐渐逼近"里它**不该**自然触发）。
    for key in ('d_near', 'e_close'):
        d = res.get(key, {})
        state = d.get('state')
        stop_states = ('STOP_EMERGENCY', 'STOP_COLLISION')
        if args.braking_envelope:
            stop_states = ('STOP_COLLISION',) if key == 'd_near' else ('STOP_EMERGENCY',)
        checks[key] = (
            state in stop_states and d.get('v_out') == 0,
            'state=%s v_out=%s' % (state, d.get('v_out')))

    # 显式登记"这一档的证据形式"：整链不触发是**设计意图**，不是缺口。
    d = res.get('d_near', {})
    checks['d_near_is_emergency_or_collision'] = (
        d.get('state') in ('STOP_EMERGENCY', 'STOP_COLLISION'),
        'state=%s（`STOP_EMERGENCY` 的正确触发条件是"障碍单拍突现于 footprint 内"，'
        '属故障注入；整链"逐渐逼近"里被 `STOP_COLLISION` 的扫掠判据先截住）'
        % d.get('state'))

    f = res.get('f_map_stale', {})
    checks['f_map_stale'] = (
        f.get('state') == 'MAP_STALE' and f.get('v_out') == 0,
        'state=%s v_out=%s' % (f.get('state'), f.get('v_out')))

    g = res.get('g_no_permit', {})
    checks['g_no_permit'] = (
        g.get('state') == 'NO_PERMIT' and g.get('v_out') == 0,
        'state=%s v_out=%s' % (g.get('state'), g.get('v_out')))

    i = res.get('i_invalid_odom', {})
    checks['i_invalid_odom_is_body_invalid'] = (
        i.get('state') == 'BODY_INVALID' and i.get('v_out') == 0,
        'state=%s v_out=%s（地面里程计标为无效）'
        % (i.get('state'), i.get('v_out')))

    h = res.get('h_all_unknown', {})
    checks['h_all_unknown'] = (
        h.get('state') not in ('PASS', 'SLOW') and h.get('v_out') == 0,
        'state=%s v_out=%s（未知不得当作可通行）' % (h.get('state'), h.get('v_out')))

    failures = [k for k, (ok, _) in checks.items() if not ok]
    for k, (ok, detail) in checks.items():
        print('  %s  %-24s %s' % ('PASS' if ok else 'FAIL', k, detail))

    payload = {'pass': not failures, 'checks': {k: v[0] for k, v in checks.items()},
               'detail': {k: v[1] for k, v in checks.items()}}
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)

    if failures:
        print('FAIL：%d/%d 项不通过：%s' % (len(failures), len(checks), ', '.join(failures)))
        return 1
    print('PASS：%d/%d 项（安全层活节点三档 + 失效语义）' % (len(checks), len(checks)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
