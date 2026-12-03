"""Samson 前馈-反馈轨迹跟踪器实现（封装 pursuit.py）。见 ADR-0056。
"""

import math

from agc_rl import path_consumer
from agc_rl import pursuit
from agc_rl.trackers.base import ITrajectoryTracker, TrackerOutput


def _wrap_pi(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class SamsonTracker(ITrajectoryTracker):
    """消费端现算速度剖面 + Samson 前馈-反馈跟踪律。"""

    name = 'samson'

    def __init__(self, params=None):
        self.params = {}
        self._last_path_id = ''
        if params is not None:
            self.configure(params)

    def configure(self, params):
        cfg = dict(params or {})
        reacquire = float(cfg.get('reacquire_heading_rad', 0.35))
        if not 0.0 < reacquire <= math.pi / 2.0:
            raise ValueError('tracking.reacquire_heading_rad must be in (0, pi/2]')
        self.params = cfg

    def reset(self, reason=''):
        _ = reason
        self._last_path_id = ''

    def on_path_changed(self, path_id, path):
        _ = path
        self._last_path_id = str(path_id or '')

    def compute(self, inp):
        ref = path_consumer.tracking_reference(
            inp.path, inp.robot_xy,
            {'search_dist_m': inp.search_dist_m,
             'lookahead_m': inp.lookahead_m,
             'goal_tol_m': inp.goal_tol_m})
        ax, ay = ref['point']
        rx, ry = inp.robot_xy
        heading_err = _wrap_pi(math.atan2(ay - ry, ax - rx) - inp.robot_yaw)

        merged = dict(
            self.params,
            v_max=inp.limits.v_max,
            w_max=inp.limits.w_max,
            a_acc=inp.limits.a_acc,
            a_brake=inp.limits.a_brake,
            a_lat=inp.limits.a_lat,
            w_acc=inp.limits.w_acc,
            search_dist_m=inp.search_dist_m,
            lookahead_m=inp.lookahead_m,
            robot_yaw=inp.robot_yaw,
            start_speed=inp.odom_v,
            progress_s=inp.progress_s,
        )
        track = pursuit.reference(inp.path, inp.robot_xy, merged)
        if track is None:
            return TrackerOutput(
                v=0.0, w=0.0, progress_s=inp.progress_s,
                aim_xy=(ax, ay), heading_err=heading_err,
                finished=bool(ref['finished']), valid=False, diagnostics={})

        next_s = max(float(inp.progress_s), float(track['s']))
        v, w = pursuit.tracking_command(
            track, merged, inp.lateral_bias, settled=inp.settled)
        diag = {
            's': round(float(track['s']), 3),
            'v_ref': round(float(track['v_ref']), 3),
            'w_ref': round(float(track['w_ref']), 3),
            'e_x': round(float(track['e_x']), 4),
            'e_y': round(float(track['e_y']), 4),
            'e_theta': round(float(track['e_theta']), 4),
            'rotating': bool(track.get('rotating', False)),
            'reference': track,
            'parameters': merged,
            'lateral_bias': inp.lateral_bias,
            'settled': inp.settled,
        }
        return TrackerOutput(
            v=float(v), w=float(w), progress_s=next_s,
            aim_xy=(ax, ay), heading_err=heading_err,
            finished=bool(ref['finished']), valid=True, diagnostics=diag)
