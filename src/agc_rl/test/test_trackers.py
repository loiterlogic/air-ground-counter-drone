"""判据：地面轨迹跟踪器注册表、Samson 等价性与宿主守卫（ADR-0056）。
"""

import math

import pytest

from agc_rl import path_consumer
from agc_rl import pursuit
from agc_rl.trackers import (
    DEFAULT_TRACKER_ID,
    ITrajectoryTracker,
    TrackerInput,
    TrackerOutput,
    VehicleLimits,
    create_tracker,
    guard_tracker_output,
    registered_trackers,
    scoped_tracker_registration,
)

PARAMS = {
    'v_max': 1.5, 'w_max': 2.0,
    'a_acc': 0.8, 'a_brake': 1.0, 'a_lat': 1.0, 'w_acc': 2.0,
    'k_x': 1.0, 'k_theta': 1.5, 'k_y': 1.0, 'k_lateral': 0.8,
    'reacquire_heading_rad': 0.35,
    'curvature_window_m': 0.0,
    'rotation_deadband_rad': 0.05,
    'rotation_window_m': 0.3,
}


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
    def __init__(self, x, y, yaw=0.0):
        self.pose = type('P', (), {'position': _P(x, y), 'orientation': _Q(yaw)})()


class _Header:
    def __init__(self, frame_id='agc_world'):
        self.frame_id = frame_id


class _Path:
    def __init__(self, pts):
        self.header = _Header()
        self.poses = [_Pose(*p) for p in pts]


def _limits():
    return VehicleLimits(
        v_max=PARAMS['v_max'], w_max=PARAMS['w_max'],
        a_acc=PARAMS['a_acc'], a_brake=PARAMS['a_brake'],
        a_lat=PARAMS['a_lat'], w_acc=PARAMS['w_acc'])


def test_registry_lists_default_and_rejects_unknown():
    assert DEFAULT_TRACKER_ID in registered_trackers()
    tracker = create_tracker('', PARAMS)
    assert tracker.name == DEFAULT_TRACKER_ID
    with pytest.raises(ValueError, match='未知地面轨迹跟踪算法'):
        create_tracker('nonexistent_tracker', PARAMS)


def test_samson_tracker_rejects_invalid_reacquire_heading():
    with pytest.raises(ValueError, match='reacquire_heading_rad'):
        create_tracker('samson', dict(PARAMS, reacquire_heading_rad=2.5))


def test_samson_tracker_matches_pursuit_numerically():
    path = _Path([(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (4.0, 1.0, 0.46), (6.0, 2.0, 0.46)])
    robot_xy = (1.2, -0.25)
    robot_yaw = 0.12
    odom_v = 0.7
    lateral_bias = 0.15

    ref = path_consumer.tracking_reference(
        path, robot_xy, {'search_dist_m': 2.0, 'lookahead_m': 1.0, 'goal_tol_m': 0.3})
    track = pursuit.reference(
        path, robot_xy,
        dict(PARAMS, search_dist_m=2.0, lookahead_m=1.0,
             robot_yaw=robot_yaw, start_speed=odom_v, progress_s=0.5))
    v_exp, w_exp = pursuit.tracking_command(track, PARAMS, lateral_bias, settled=False)

    tracker = create_tracker('samson', PARAMS)
    tracker.on_path_changed('1.000000000', path)
    out = tracker.compute(TrackerInput(
        path=path, path_id='1.000000000',
        robot_xy=robot_xy, robot_yaw=robot_yaw,
        odom_v=odom_v, odom_w=0.0, progress_s=0.5,
        search_dist_m=2.0, lookahead_m=1.0, goal_tol_m=0.3,
        lateral_bias=lateral_bias, settled=False, dt=0.05, limits=_limits()))
    assert out.valid is True
    assert out.finished == ref['finished']
    assert out.v == pytest.approx(v_exp, abs=1e-12)
    assert out.w == pytest.approx(w_exp, abs=1e-12)
    assert out.progress_s == pytest.approx(max(0.5, track['s']), abs=1e-12)
    assert 'v_ref' in out.diagnostics


def test_scoped_registration_supports_custom_tracker_and_lifecycle():
    events = []

    class MockTracker(ITrajectoryTracker):
        name = 'mock_tracker'

        def configure(self, params):
            self.gain = float(params.get('gain', 1.0))

        def reset(self, reason=''):
            events.append(('reset', reason))

        def on_path_changed(self, path_id, path):
            events.append(('path', path_id, len(path.poses)))

        def compute(self, inp):
            return TrackerOutput(
                v=0.5 * self.gain, w=0.2, progress_s=inp.progress_s + 0.1,
                aim_xy=(1.0, 0.0), heading_err=0.0, finished=False)

    path = _Path([(0.0, 0.0), (5.0, 0.0)])
    with scoped_tracker_registration('mock_tracker', MockTracker):
        tracker = create_tracker('mock_tracker', {'gain': 2.0})
        tracker.reset('episode')
        tracker.on_path_changed('2.0', path)
        out = tracker.compute(TrackerInput(
            path=path, path_id='2.0', robot_xy=(0.0, 0.0), robot_yaw=0.0,
            odom_v=0.0, odom_w=0.0, progress_s=0.0,
            search_dist_m=2.0, lookahead_m=1.0, goal_tol_m=0.3,
            lateral_bias=0.0, settled=True, dt=0.05, limits=_limits()))
        assert out.v == pytest.approx(1.0)
        assert out.w == pytest.approx(0.2)
        assert events == [('reset', 'episode'), ('path', '2.0', 2)]

    with pytest.raises(ValueError):
        create_tracker('mock_tracker', {})


def test_host_guard_blocks_non_finite_and_clamps_limits():
    limits = _limits()
    v, w, fault = guard_tracker_output(float('nan'), 0.5, limits)
    assert (v, w, fault) == (0.0, 0.0, 'non_finite')

    v, w, fault = guard_tracker_output(float('inf'), -0.5, limits)
    assert (v, w, fault) == (0.0, 0.0, 'non_finite')

    v, w, fault = guard_tracker_output(5.0, -9.0, limits)
    assert fault == ''
    assert v == pytest.approx(limits.v_max)
    assert w == pytest.approx(-limits.w_max)

    # 接近路径寿命上限时，宿主寿命限速必须压低跟踪器输出速度。
    v_lim, w_lim, fault = guard_tracker_output(
        1.5, 0.3, limits, path_age_s=8.5, path_max_age_s=9.0,
        life_react_s=0.2341, life_brake_accel=1.0, life_margin_m=0.20)
    assert fault == ''
    assert 0.0 <= v_lim < 1.5
    assert w_lim == pytest.approx(0.3)
