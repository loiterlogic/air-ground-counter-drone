"""G2 判据：路径消费的五类质量门、限界最近点与前视参考（golden tests）。
五类质量门（从未收到 / 空 / 单点 / 帧不一致 / 过期）各自独立拒绝，不得合并成一句"无效"。 见 ADR-0013。
"""

from agc_rl import path_consumer as pc


class _Pose:
    def __init__(self, x, y):
        self.position = type('P', (), {'x': x, 'y': y})()


class _PoseStamped:
    def __init__(self, x, y):
        self.pose = _Pose(x, y)


class _Stamp:
    def __init__(self, sec=0, nanosec=0):
        self.sec = sec
        self.nanosec = nanosec


class _Header:
    def __init__(self, frame_id, sec=0, nanosec=0):
        self.frame_id = frame_id
        self.stamp = _Stamp(sec, nanosec)


class _Path:
    def __init__(self, pts, frame_id='agc_world', stamp_ns=0):
        self.header = _Header(frame_id, stamp_ns // 10**9, stamp_ns % 10**9)
        self.poses = [_PoseStamped(x, y) for x, y in pts]


WORLD = 'agc_world'
PARAMS = {'search_dist_m': 0.0, 'lookahead_m': 1.0, 'goal_tol_m': 0.3}


# ----------------------------------------------------------------------------- 五类质量门
def test_gate_never_received():
    r = pc.check_path_gate(None, WORLD, None, 5.0, ever_received=False)
    assert r == pc.PathGateResult(False, pc.NEVER_RECEIVED)


def test_gate_empty():
    r = pc.check_path_gate(_Path([]), WORLD, 0.0, 5.0, ever_received=True)
    assert r.reason == pc.EMPTY


def test_gate_too_short():
    r = pc.check_path_gate(_Path([(0.0, 0.0)]), WORLD, 0.0, 5.0, True)
    assert r.reason == pc.TOO_SHORT


def test_gate_frame_mismatch():
    r = pc.check_path_gate(_Path([(0, 0), (1, 0)], frame_id='world'), WORLD, 0.0, 5.0, True)
    assert r.reason == pc.FRAME_MISMATCH


def test_gate_stale():
    r = pc.check_path_gate(_Path([(0, 0), (1, 0)]), WORLD, 6.0, 5.0, True)
    assert r.reason == pc.STALE


def test_gate_stale_when_age_uncomputable():
    """无可用 stamp → 无法证明新鲜 → 按过期拒绝（宁停不走）。"""
    r = pc.check_path_gate(_Path([(0, 0), (1, 0)]), WORLD, None, 5.0, True)
    assert r.reason == pc.STALE


def test_gate_stale_on_negative_age_after_reset():
    """仿真 reset 导致 stamp 在"未来"：不可信，必须拒绝而不是当成 0 岁。"""
    r = pc.check_path_gate(_Path([(0, 0), (1, 0)]), WORLD, -3.0, 5.0, True)
    assert r.reason == pc.STALE


def test_gate_accepts_valid_path():
    r = pc.check_path_gate(_Path([(0, 0), (1, 0)]), WORLD, 1.0, 5.0, True)
    assert r.ok and r.reason == ''


def test_gate_age_check_disabled_when_max_age_non_positive():
    r = pc.check_path_gate(_Path([(0, 0), (1, 0)]), WORLD, 999.0, 0.0, True)
    assert r.ok


def test_gate_never_received_takes_precedence_over_stale():
    """从未收到与"曾收到但已无路径"必须可区分（对应 G2 启动证据 ① 与 ②）。"""
    r1 = pc.check_path_gate(None, WORLD, None, 5.0, ever_received=False)
    r2 = pc.check_path_gate(None, WORLD, None, 5.0, ever_received=True)
    assert r1.reason == pc.NEVER_RECEIVED
    assert r2.reason == pc.STALE


# ----------------------------------------------------------------- 限界最近点（折返路径）
def _out_and_back():
    """沿 +x 走 10 m 再原路折返 10 m：几何上前后两段完全重合。"""
    fwd = [(float(i), 0.0) for i in range(11)]
    back = [(float(i), 0.0) for i in range(9, -1, -1)]
    return fwd + back


def test_nearest_bounded_search_stays_in_near_window():
    """限界窗口内的最近点；折返路径上"哪一段"由弧长窗口决定，而非几何重合。"""
    path = _Path(_out_and_back(), frame_id=WORLD)
    ref = pc.tracking_reference(path, (0.5, 0.0), dict(PARAMS, search_dist_m=2.0))
    # 窗口 [0, 2] m 内最近的是起点 (0,0)；序号必落在前 3 个点内
    assert ref['nearest_idx'] <= 3
    assert ref['nearest'] == (0.0, 0.0)


def test_nearest_unbounded_would_pick_later_segment():
    """反证：不限界时，几何上更近的后段会被选中——说明限界不是装饰。

 折返路径（同一条直线往返）两段**几何完全重合**，最近点序号取决于扫描顺序，
 不能作为判据；这里用"绕远后回到起点附近"的路径做反证，后段确实几何更近。
    """
    path = _Path([(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (0.3, 0.05)], frame_id=WORLD)
    bounded = pc.tracking_reference(path, (0.3, 0.0), dict(PARAMS, search_dist_m=2.0))
    unbounded = pc.tracking_reference(path, (0.3, 0.0), dict(PARAMS, search_dist_m=0.0))
    assert bounded['nearest_idx'] == 0
    assert unbounded['nearest_idx'] == 3


def test_lookahead_advances_by_arclength():
    path = _Path([(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)], frame_id=WORLD)
    ref = pc.tracking_reference(path, (0.0, 0.0), dict(PARAMS, lookahead_m=3.0))
    assert ref['point'] == (3.0, 0.0)


def test_lookahead_does_not_pass_end():
    """前视点夹在末端，但**车还没到**时不得判 finished（否则会提前停车）。"""
    path = _Path([(0.0, 0.0), (1.0, 0.0)], frame_id=WORLD)
    ref = pc.tracking_reference(path, (0.0, 0.0), dict(PARAMS, lookahead_m=99.0))
    assert ref['point'] == (1.0, 0.0)
    assert ref['finished'] is False, '车距末端 1.0 m > goal_tol 0.3 m，不得判已到位'


def test_finished_requires_car_within_tolerance():
    """finished 的判据是**车**到末端在容差内，而不是前视点到达末端。"""
    path = _Path([(0.0, 0.0), (1.0, 0.0)], frame_id=WORLD)
    far = pc.tracking_reference(path, (0.0, 0.0), dict(PARAMS, lookahead_m=99.0))
    near = pc.tracking_reference(path, (0.85, 0.0), dict(PARAMS, lookahead_m=99.0))
    assert far['finished'] is False
    assert near['finished'] is True


def test_degenerate_two_identical_points_finished_when_at_goal():
    """退化到位路径（两点重合）：车在末端容差内 → finished=True（本轮返工 B2）。

 修复前：累计弧长全 0 → `_advance_index` 只能停在 index 0 → finished 永假 → 到点后不零速。
    """
    path = _Path([(5.0, 3.0), (5.0, 3.0)], frame_id=WORLD)
    ref = pc.tracking_reference(path, (5.0, 3.0), dict(PARAMS, lookahead_m=1.0))
    assert ref['finished'] is True
    assert ref['point'] == (5.0, 3.0)


def test_degenerate_two_identical_points_not_finished_when_far():
    """退化路径但车距离末端很远 → 不得判 finished（防止"任意退化路径都算到位"）。"""
    path = _Path([(5.0, 3.0), (5.0, 3.0)], frame_id=WORLD)
    ref = pc.tracking_reference(path, (0.0, 0.0), dict(PARAMS, lookahead_m=1.0))
    assert ref['finished'] is False


def test_reference_is_interpolated_not_quantized_to_vertices():
    """前视落在两点之间时必须插值，否则参考会跳变。"""
    path = _Path([(0.0, 0.0), (10.0, 0.0)], frame_id=WORLD)
    ref = pc.tracking_reference(path, (0.0, 0.0), dict(PARAMS, lookahead_m=2.5))
    assert abs(ref['point'][0] - 2.5) < 1e-9


def test_diagonal_arclength_uses_euclidean():
    path = _Path([(0.0, 0.0), (3.0, 4.0)], frame_id=WORLD)
    ref = pc.tracking_reference(path, (0.0, 0.0), dict(PARAMS, lookahead_m=2.5))
    # 3-4-5 三角形：前视 2.5 → (1.5, 2.0)
    assert abs(ref['point'][0] - 1.5) < 1e-9
    assert abs(ref['point'][1] - 2.0) < 1e-9


# -------------------------------------------------------------- goal 一致性与直连点生成
def test_goal_consistency_rejects_mismatched_end():
    path = _Path([(0.0, 0.0), (5.0, 0.0)], frame_id=WORLD)
    assert pc.goal_consistent_with_path(path, (5.0, 0.0), 0.3) is True
    assert pc.goal_consistent_with_path(path, (9.0, 0.0), 0.3) is False


def test_goal_consistency_false_without_path():
    assert pc.goal_consistent_with_path(None, (0.0, 0.0), 0.3) is False


def test_straight_path_points_endpoints_and_spacing():
    pts = pc.straight_path_points((0.0, 0.0), (10.0, 0.0), 1.0)
    assert pts[0] == (0.0, 0.0)
    assert pts[-1] == (10.0, 0.0)
    assert len(pts) == 11
    for (x0, _), (x1, _) in zip(pts, pts[1:], strict=False):
        assert abs((x1 - x0) - 1.0) < 1e-9


def test_straight_path_points_degenerate_zero_length():
    """起点==目标时也必须给至少 2 个点，否则会被 TOO_SHORT 拒掉。"""
    pts = pc.straight_path_points((1.0, 2.0), (1.0, 2.0), 1.0)
    assert len(pts) >= 2


def test_reason_text_covers_all_gate_reasons():
    for reason in (pc.NEVER_RECEIVED, pc.EMPTY, pc.TOO_SHORT, pc.FRAME_MISMATCH, pc.STALE):
        assert reason in pc.REASON_TEXT


# --------------------------------------------------- 寿命限速与领航点绑定（ADR-0057）
def test_life_speed_limit_matches_braking_model():
    """`v·τ + v²/(2a) + margin = 剩余寿命` 时返回的速度必须正好用完剩余距离。"""
    # 取一个**未被标称速度夹住**的年龄（age=7.6 → 剩余 1.2 m 的解约 1.33 m/s < 1.5）
    a, tau, margin = 1.0, 0.2341, 0.20
    v = pc.path_life_speed_limit(7.6, 9.0, 1.5, tau, a, margin)
    used = v * tau + v * v / (2.0 * a) + margin
    assert abs(used - (9.0 - 7.6)) < 1e-9
    assert v < 1.5


def test_life_speed_limit_is_monotone_in_age():
    """越接近寿命截止，允许速度越低（不得随年龄上升）。"""
    a, tau, margin = 1.0, 0.2341, 0.20
    speeds = [pc.path_life_speed_limit(age, 9.0, 1.5, tau, a, margin)
              for age in (0.0, 2.0, 4.0, 6.0, 7.5)]
    assert speeds == sorted(speeds, reverse=True)


def test_life_speed_limit_zero_when_remaining_below_margin():
    """剩余寿命不足以覆盖裕量 → 0（调用方零速），不是负数、不是继续跑。"""
    assert pc.path_life_speed_limit(8.9, 9.0, 1.5, 0.2341, 1.0, 0.20) == 0.0


def test_life_speed_limit_disabled_and_unknown_age():
    """`max_age_s<=0`（显式关闭）或 age 不可算 → 原样返回标称速度。"""
    assert pc.path_life_speed_limit(5.0, 0.0, 1.2, 0.2341, 1.0, 0.20) == 1.2
    assert pc.path_life_speed_limit(None, 9.0, 1.2, 0.2341, 1.0, 0.20) == 1.2


def test_life_speed_limit_caps_at_nominal():
    """寿命充裕时不得把速度抬到标称之上。"""
    v = pc.path_life_speed_limit(0.0, 9.0, 0.4, 0.2341, 1.0, 0.20)
    assert v == 0.4


def test_pilot_binding_accepts_path_ending_at_bound_pilot():
    """路径末端 == 接收时绑定的领航点 → 放行（即使实时目标已经移动）。"""
    path = _Path([(0.0, 0.0), (5.0, 0.0)], frame_id=WORLD)
    assert pc.pilot_binding_ok(3, (5.0, 0.0), path, 1.0) is True


def test_pilot_binding_rejects_path_to_another_revision_point():
    """路径末端离绑定的领航点超过容差 → 判不一致（指向别的目标）。"""
    path = _Path([(0.0, 0.0), (5.0, 0.0)], frame_id=WORLD)
    assert pc.pilot_binding_ok(3, (9.0, 0.0), path, 1.0) is False


def test_pilot_binding_falls_back_when_no_revision():
    """旧发布者不带 `rev`（None）→ 退化为无绑定、放行，不制造新的失效源。"""
    path = _Path([(0.0, 0.0), (5.0, 0.0)], frame_id=WORLD)
    assert pc.pilot_binding_ok(None, (99.0, 0.0), path, 1.0) is True


def test_pilot_binding_rejects_missing_path():
    assert pc.pilot_binding_ok(1, (0.0, 0.0), None, 1.0) is False


def test_pilot_binding_keeps_approach_mode_for_best_approach_paths():
    """目标在障碍上方时规划器只能给 `best_approach`（末端到不了领航点）：
    接近模式必须仍然放行，否则整条接近语义被绑定判据废掉（实测 61 次零速）。"""
    # 起点距领航点 30 m、末端距 12 m（末端比起点更近）→ approach_allow_m 放行
    path = _Path([(0.0, 0.0), (18.0, 0.0)], frame_id=WORLD)
    assert pc.pilot_binding_ok(3, (30.0, 0.0), path, 1.0, 30.0) is True
    # 关闭接近模式时按精确容差判 → 拒绝（旧行为逐值不变）
    assert pc.pilot_binding_ok(3, (30.0, 0.0), path, 1.0, 0.0) is False


def test_pilot_binding_allows_far_lidar_frontier_only_with_forward_progress():
    pilot = (35.0, 0.0)
    frontier = _Path([(0.0, 0.0), (2.0, 0.0)], frame_id=WORLD)
    retreat = _Path([(0.0, 0.0), (-2.0, 0.0)], frame_id=WORLD)
    assert not pc.pilot_binding_ok(3, pilot, frontier, 1.0, 30.0)
    assert pc.pilot_binding_ok(3, pilot, frontier, 1.0, float('inf'))
    assert not pc.pilot_binding_ok(3, pilot, retreat, 1.0, float('inf'))


def test_pilot_binding_approach_still_rejects_reverse_paths():
    """接近模式不得放行朝反方向走的路径（防退化条件仍在）。"""
    path = _Path([(0.0, 0.0), (-5.0, 0.0)], frame_id=WORLD)   # 远离领航点
    assert pc.pilot_binding_ok(3, (10.0, 0.0), path, 1.0, 30.0) is False


def test_rl_yaml_approach_allow_covers_yard_long_range_frontier():
    """100x100 m yard 远距起步（如 (-19,1)->(27.5,-21)，首段前沿 12 m、剩余 41 m）在 FULL 下须放行。"""
    import pathlib
    import yaml
    cfg = yaml.safe_load(
        (pathlib.Path(__file__).resolve().parents[1] / 'config/rl.yaml').read_text(encoding='utf-8'))
    allow = float(cfg['ground_policy_rl']['ros__parameters']['path']['approach_allow_m'])
    pilot = (27.5, -21.0)
    frontier = _Path([(-19.0, 1.0), (-8.5, -4.0)], frame_id=WORLD)   # end_gap ≈ 40.0 m < start_gap 51.5 m
    retreat = _Path([(-19.0, 1.0), (-25.0, 4.0)], frame_id=WORLD)
    assert pc.pilot_binding_ok(1, pilot, frontier, 1.0, allow) is True
    assert pc.pilot_binding_ok(1, pilot, retreat, 1.0, allow) is False


def test_certified_frontier_detour_allows_obstacle_escape_and_rejects_mismatch():
    """未知目标绕障前沿证明：精确匹配 stamp + goal 且有明确位移才放行，旧目标/错戳/原地一律拒绝。"""
    pilot = (9.6, -36.18)
    stamp_ns = 40_500_000_000
    detour = _Path([(16.96, -18.85), (21.75, -20.25)], frame_id=WORLD, stamp_ns=stamp_ns)
    degenerate = _Path([(16.96, -18.85), (17.05, -18.85)], frame_id=WORLD, stamp_ns=stamp_ns)
    cert = (stamp_ns, pilot[0], pilot[1])

    # 未认证时绕障路径（末端欧氏距目标更大）仍被默认判据拒绝
    assert pc.pilot_binding_ok(5, pilot, detour, 1.0, float('inf')) is False

    # 精确匹配证明 → 放行
    assert pc.frontier_detour_certified(cert, detour, pilot, 1.0, 0.3) is True
    assert pc.pilot_binding_ok(5, pilot, detour, 1.0, float('inf'), allow_detour=True) is True

    # 错 stamp / 错目标（旧目标） / 零位移退化路径 → 一律拒绝认证
    assert pc.frontier_detour_certified((stamp_ns + 1, pilot[0], pilot[1]), detour, pilot, 1.0, 0.3) is False
    assert pc.frontier_detour_certified((stamp_ns, 0.0, 0.0), detour, pilot, 1.0, 0.3) is False
    assert pc.frontier_detour_certified(cert, degenerate, pilot, 1.0, 0.3) is False
    assert pc.frontier_detour_certified(None, detour, pilot, 1.0, 0.3) is False
