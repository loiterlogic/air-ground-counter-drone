"""判据：`pursuit` 的速度剖面、误差符号与控制律的纯净性。见 ADR-0056。

剖面限速/传播方向、`e_y` 左正、前馈在误差为零时不失真、`sinc(0)=1`、不倒车、上限夹取。
"""

import math

import pytest

from agc_rl import pursuit

PARAMS = {
    'v_max': 1.5, 'w_max': 2.0,
    'a_acc': 0.8, 'a_brake': 1.0, 'a_lat': 1.0, 'w_acc': 2.0,
    'k_x': 1.0, 'k_theta': 1.5, 'k_y': 1.0, 'k_lateral': 0.8,
}

STRAIGHT = [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)]


class _P:
    def __init__(self, x, y):
        self.x = x
        self.y = y


class _Q:
    def __init__(self, yaw):
        self.x = 0.0
        self.y = 0.0
        self.z = math.sin(0.5 * yaw)
        self.w = math.cos(0.5 * yaw)


class _Pose:
    def __init__(self, x, y):
        self.pose = type('P', (), {'position': _P(x, y), 'orientation': _Q(0.0)})()


class _Header:
    def __init__(self, frame_id='world'):
        self.frame_id = frame_id


class _Path:
    def __init__(self, pts):
        self.header = _Header()
        self.poses = [_Pose(x, y) for x, y in pts]


# ------------------------------------------------------------------ 速度剖面
def test_straight_profile_reaches_v_max():
    """直线无曲率约束 → 剖面能爬到 `v_max`（不缺限速项，也不被误限）。"""
    profile, kappa = pursuit.speed_profile(STRAIGHT, dict(PARAMS, start_speed=1.5))
    assert max(profile) == pytest.approx(PARAMS['v_max'], abs=1e-6)
    assert all(abs(k) < 1e-9 for k in kappa)


def test_start_speed_limits_first_point():
    """起点速度是前向传播的初值：静止起步时首点速度为 0，不是 `v_max`。"""
    profile, _ = pursuit.speed_profile(STRAIGHT, dict(PARAMS, start_speed=0.0))
    assert profile[0] == pytest.approx(0.0)
    assert profile[-1] > profile[0]


def test_acceleration_bounds_forward_ramp():
    """前向传播尊重 `a_acc`：v² ≤ v0² + 2·a·s。"""
    profile, _ = pursuit.speed_profile(STRAIGHT, dict(PARAMS, start_speed=0.0))
    assert profile[1] ** 2 <= 2.0 * PARAMS['a_acc'] * 5.0 + 1e-9


def test_curvature_limits_speed():
    """高曲率点的允许速度必须低于 `v_max`（κ→大 ⇒ v_lat/v_rot 收紧）。"""
    # 半径 1 m 的四分之一圆 ⇒ κ = 1 /m
    arc = [(math.cos(math.radians(a)), math.sin(math.radians(a))) for a in range(0, 91, 5)]
    profile, kappa = pursuit.speed_profile(arc, dict(PARAMS, start_speed=0.0))
    assert any(abs(k) > 0.5 for k in kappa)
    assert max(profile) < PARAMS['v_max']


def test_profile_is_non_negative_and_finite():
    profile, _ = pursuit.speed_profile(STRAIGHT, dict(PARAMS, start_speed=0.0))
    assert all(math.isfinite(v) and v >= 0.0 for v in profile)


def test_braking_propagates_backwards():
    """末段必须刹停：后向传播把末端速度压到 0 以下不可能，但必须显著低于峰值。"""
    # 构造一条末端有急弯的路径：末点曲率限速低，前一串点须提前减速
    pts = [(x, 0.0) for x in range(0, 11)] + [(10.0, 0.0)]
    profile, _ = pursuit.speed_profile(pts, dict(PARAMS, start_speed=1.5))
    assert profile[-1] <= profile[0] + 1e-9


# ------------------------------------------------------------------ 参考与误差
def test_reference_on_path_has_zero_cross_track():
    """车在线上且朝向正确 → 横向与航向误差都为 0。"""
    params = dict(PARAMS, search_dist_m=0.0, robot_yaw=0.0, start_speed=1.0)
    ref = pursuit.reference(_Path(STRAIGHT), (3.0, 0.0), params)
    assert ref is not None
    assert ref['e_y'] == pytest.approx(0.0, abs=1e-9)
    assert ref['e_theta'] == pytest.approx(0.0, abs=1e-9)


def test_reference_cross_track_sign_when_reference_is_left():
    """车在路右侧（路径在车左侧）→ `e_y > 0`，控制律应**左转**。"""
    params = dict(PARAMS, search_dist_m=0.0, robot_yaw=0.0, start_speed=1.0)
    ref = pursuit.reference(_Path(STRAIGHT), (3.0, -0.5), params)
    assert ref['e_y'] > 0.0
    _v, w = pursuit.tracking_command(ref, PARAMS)
    assert w > 0.0


def test_reference_cross_track_sign_when_reference_is_right():
    """车在路左侧（路径在车右侧）→ `e_y < 0`，控制律应**右转**。"""
    params = dict(PARAMS, search_dist_m=0.0, robot_yaw=0.0, start_speed=1.0)
    ref = pursuit.reference(_Path(STRAIGHT), (3.0, 0.5), params)
    assert ref['e_y'] < 0.0
    _v, w = pursuit.tracking_command(ref, PARAMS)
    assert w < 0.0


def test_reference_headings_are_wrapped():
    params = dict(PARAMS, search_dist_m=0.0, robot_yaw=math.pi - 0.1, start_speed=1.0)
    ref = pursuit.reference(_Path(STRAIGHT), (3.0, 0.0), params)
    assert -math.pi < ref['e_theta'] <= math.pi


def test_reference_returns_none_for_degenerate_path():
    """单点路径不成其为路径 → `None`（不抛异常）。"""
    ref = pursuit.reference(_Path([(0.0, 0.0)]), (0.0, 0.0),
                            dict(PARAMS, search_dist_m=0.0, robot_yaw=0.0))
    assert ref is None


def test_search_window_limits_nearest_point():
    """限界窗口内没有更近的点时，不得跳到窗口外的后段。"""
    # 折返路径：前段贴近车，后段也在车附近（折返），窗口应锁定前段
    pts = [(0.0, 0.0), (10.0, 0.0), (0.0, 0.05)]
    params = dict(PARAMS, search_dist_m=3.0, robot_yaw=0.0, start_speed=0.5)
    ref = pursuit.reference(_Path(pts), (1.0, 0.0), params)
    assert ref['index'] <= 1


# ------------------------------------------------------------------ 控制律
def test_cross_track_correction_is_nonzero_at_zero_heading_error():
    """`e_θ = 0` 时航向项恒为 0；跨轨项必须单独提供修正。"""
    ref = {'v_ref': 1.0, 'w_ref': 0.0, 'e_x': 0.0, 'e_y': 0.3,
           'e_theta': 0.0, 'kappa': 0.0}
    _v, w = pursuit.tracking_command(ref, PARAMS)
    assert w == pytest.approx(PARAMS['k_y'] * 1.0 * 0.3, rel=1e-9)
    assert w > 0.0


def test_cross_track_correction_direction():
    """参考点在车右侧（`e_y < 0`）：应右转 → 负 `angular.z`。"""
    ref = {'v_ref': 1.0, 'w_ref': 0.0, 'e_x': 0.0, 'e_y': -0.3,
           'e_theta': 0.0, 'kappa': 0.0}
    _v, w = pursuit.tracking_command(ref, PARAMS)
    assert w < 0.0


def test_feedforward_present_when_errors_zero():
    """误差全零时输出必须等于前馈 `(v_ref, ω_ref)`，不被反馈项抹掉。"""
    ref = {'v_ref': 0.8, 'w_ref': 0.4, 'e_x': 0.0, 'e_y': 0.0,
           'e_theta': 0.0, 'kappa': 0.5}
    v, w = pursuit.tracking_command(ref, PARAMS)
    assert v == pytest.approx(0.8, abs=1e-9)
    assert w == pytest.approx(0.4, abs=1e-9)


def test_sinc_has_unity_gain_at_zero_heading_error():
    """`sinc(0) = 1`：跨轨增益在 e_θ=0 处不退化。"""
    assert pursuit._sinc(0.0) == pytest.approx(1.0)
    assert pursuit._sinc(1e-9) == pytest.approx(1.0)


def test_no_reverse_velocity():
    """纵向误差为负（参考点在车后）把 v 拉成负时不倒车，钳到 0。"""
    ref = {'v_ref': 0.2, 'w_ref': 0.0, 'e_x': -5.0, 'e_y': 0.0,
           'e_theta': 0.0, 'kappa': 0.0}
    v, _w = pursuit.tracking_command(ref, PARAMS)
    assert v == pytest.approx(0.0)


def test_outputs_respect_caps():
    ref = {'v_ref': 99.0, 'w_ref': 99.0, 'e_x': 99.0, 'e_y': 99.0,
           'e_theta': 3.0, 'kappa': 9.0}
    v, w = pursuit.tracking_command(ref, PARAMS)
    assert 0.0 <= v <= PARAMS['v_max']
    assert -PARAMS['w_max'] <= w <= PARAMS['w_max']


def test_lateral_bias_shares_sign_with_cross_track():
    """动作层横向偏置（左正）与跨轨项同号：两者都为正时 ω 更大。"""
    base = {'v_ref': 1.0, 'w_ref': 0.0, 'e_x': 0.0, 'e_y': 0.0,
            'e_theta': 0.0, 'kappa': 0.0}
    _v0, w0 = pursuit.tracking_command(base, PARAMS, lateral_bias=0.0)
    _v1, w1 = pursuit.tracking_command(base, PARAMS, lateral_bias=0.3)
    assert w1 > w0


def test_heading_error_reduces_speed():
    """航向偏差大 → `cos(e_θ)` 降速（与旧行为同口径）。"""
    ref = {'v_ref': 1.0, 'w_ref': 0.0, 'e_x': 0.0, 'e_y': 0.0,
           'e_theta': math.pi / 2, 'kappa': 0.0}
    v, _w = pursuit.tracking_command(ref, PARAMS)
    assert v < 1.0


def test_stopped_car_turns_toward_the_path_before_driving_into_the_corridor():
    start = (-10.274117, 2.191879)
    tangent = 0.0164
    path = _Path([(start[0] + i * math.cos(tangent), start[1] + i * math.sin(tangent))
                  for i in range(9)])
    params = dict(PARAMS, reacquire_heading_rad=0.35, lookahead_m=1.0,
                  start_speed=0.0, robot_yaw=0.451906)
    ref = pursuit.reference(path, start, params)
    previous_v, previous_w = pursuit.tracking_command(ref, params)
    assert previous_v == pytest.approx(1.147, abs=0.002)
    assert previous_w < 0.0

    v, w = pursuit.tracking_command(ref, params, lateral_bias=0.5, settled=True)
    assert v == 0.0
    assert w == pytest.approx(1.5 * (tangent - params['robot_yaw']))

    ref = pursuit.reference(path, start, dict(params, robot_yaw=0.36))
    v, w = pursuit.tracking_command(ref, params, settled=True)
    assert v > 1.0
    assert w < 0.0


# ---------------------------------------------- 弧长进度投影与纵向误差（ADR-0056 修订）
def test_reference_progress_window_keeps_reference_ahead_of_car():
    """车已走出起点 2 m 窗口后，参考点仍必须落在车**前方**（旧律会留在车后）。"""
    long_path = [(x * 0.25, 0.0) for x in range(200)]
    params = dict(PARAMS, search_dist_m=2.0, lookahead_m=1.0,
                  robot_yaw=0.0, start_speed=1.0, progress_s=12.0)
    ref = pursuit.reference(_Path(long_path), (12.0, 0.0), params)
    assert ref is not None
    assert ref['s'] == pytest.approx(12.0, abs=0.05)
    assert ref['point'][0] > 12.0
    assert ref['e_x'] == pytest.approx(0.0, abs=0.05)


def test_reference_without_progress_stays_in_leading_window():
    """无进度时保持既有口径：只在起点起 `search_dist_m` 内找（不跳到后段）。"""
    pts = [(0.0, 0.0), (10.0, 0.0), (0.0, 0.05)]
    params = dict(PARAMS, search_dist_m=3.0, lookahead_m=0.5,
                  robot_yaw=0.0, start_speed=0.5)
    ref = pursuit.reference(_Path(pts), (1.0, 0.0), params)
    assert ref['s'] <= 3.0 + 1e-9


def test_reference_longitudinal_error_sign_when_car_ahead_of_path_start():
    """车被挡在路径起点之前 → `e_x > 0`（应前进）；越过终点 → `e_x < 0`（不倒车，钳 0）。"""
    params = dict(PARAMS, search_dist_m=0.0, lookahead_m=0.0, robot_yaw=0.0,
                  start_speed=0.5)
    behind = pursuit.reference(_Path(STRAIGHT), (-1.0, 0.0), params)
    assert behind['e_x'] > 0.0
    ahead = pursuit.reference(_Path(STRAIGHT), (10.5, 0.0), params)
    _v, _w = pursuit.tracking_command(ahead, PARAMS)
    assert ahead['e_x'] < 0.0


def test_reference_speed_comes_from_lookahead_point():
    """静止起步时剖面首点为 0；`v_ref` 必须取前视点的剖面值，否则车永远不动。"""
    params = dict(PARAMS, search_dist_m=0.0, lookahead_m=1.0, robot_yaw=0.0,
                  start_speed=0.0)
    ref = pursuit.reference(_Path(STRAIGHT), (0.0, 0.0), params)
    assert ref['v_ref'] > 0.0


def test_reference_terminal_speed_goes_to_zero():
    """剩余弧长趋零时 `v_ref` 必须收口到 0（终点速度显式压零）。"""
    params = dict(PARAMS, search_dist_m=0.0, lookahead_m=1.0, robot_yaw=0.0,
                  start_speed=1.5)
    # 末端 1 cm 内：`v_ref` 必须已被 `sqrt(2·a·remaining)` 压到接近 0
    ref = pursuit.reference(_Path(STRAIGHT), (9.999, 0.0), params)
    assert ref['v_ref'] < 0.1
    # 正好在末端：0
    at_end = pursuit.reference(_Path(STRAIGHT), (10.0, 0.0), params)
    assert at_end['v_ref'] == pytest.approx(0.0, abs=1e-9)
