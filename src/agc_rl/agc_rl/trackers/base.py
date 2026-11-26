"""地面轨迹跟踪器抽象接口与宿主输出守卫（纯逻辑，不依赖 ROS）。见 ADR-0056。
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import math

from agc_rl import path_consumer


@dataclass(frozen=True)
class VehicleLimits:
    """差速车动力学配额（与规划器同源）。"""

    v_max: float = 1.5
    w_max: float = 2.0
    a_acc: float = 0.8
    a_brake: float = 1.0
    a_lat: float = 1.0
    w_acc: float = 2.0


@dataclass
class TrackerInput:
    """单拍轨迹跟踪输入（算法无关）。"""

    path: object
    path_id: str
    robot_xy: tuple
    robot_yaw: float
    odom_v: float
    odom_w: float
    progress_s: float
    search_dist_m: float
    lookahead_m: float
    goal_tol_m: float
    lateral_bias: float
    settled: bool
    dt: float
    limits: VehicleLimits


@dataclass
class TrackerOutput:
    """单拍轨迹跟踪输出（进入宿主守卫与恢复 FSM 前）。"""

    v: float
    w: float
    progress_s: float
    aim_xy: tuple
    heading_err: float
    finished: bool
    valid: bool = True
    diagnostics: dict = field(default_factory=dict)


class ITrajectoryTracker(ABC):
    """地面轨迹跟踪器基类；只计算控制律，不处理 ROS 话题与安全层。"""

    name = 'base'

    def configure(self, params):
        """校验并加载算法参数；非法值须抛出 ValueError。"""
        _ = params

    def reset(self, reason=''):
        """在 episode 切换或路径清空时重置内部状态。"""
        _ = reason

    def on_path_changed(self, path_id, path):
        """新路径通过质量门并替换缓存时触发。"""
        _ = (path_id, path)

    @abstractmethod
    def compute(self, inp):
        """给定 TrackerInput 返回 TrackerOutput。"""


def guard_tracker_output(v, w, limits, path_age_s=None, path_max_age_s=None,
                         life_react_s=0.2341, life_brake_accel=1.0, life_margin_m=0.20):
    """宿主后置守卫：拦截 NaN/Inf、施加路径寿命限速并按车辆上限裁剪。"""
    try:
        vf = float(v)
        wf = float(w)
    except (TypeError, ValueError):
        return 0.0, 0.0, 'non_numeric'
    if not (math.isfinite(vf) and math.isfinite(wf)):
        return 0.0, 0.0, 'non_finite'

    if path_age_s is not None and path_max_age_s is not None and vf > 0.0:
        v_life = path_consumer.path_life_speed_limit(
            path_age_s, path_max_age_s, vf,
            life_react_s, life_brake_accel, life_margin_m)
        if v_life < vf:
            vf = v_life

    v_cap = max(float(limits.v_max), 0.0)
    w_cap = max(float(limits.w_max), 0.0)
    vf = max(-v_cap, min(v_cap, vf))
    wf = max(-w_cap, min(w_cap, wf))
    return vf, wf, ''
