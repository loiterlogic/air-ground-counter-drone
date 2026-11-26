"""地面轨迹跟踪器按名注册表（纯逻辑，不依赖 ROS）。见 ADR-0056。
"""

from contextlib import contextmanager

from agc_rl.trackers.base import (
    ITrajectoryTracker,
    TrackerInput,
    TrackerOutput,
    VehicleLimits,
    guard_tracker_output,
)
from agc_rl.trackers.samson import SamsonTracker

DEFAULT_TRACKER_ID = 'samson'

_REGISTRY = {
    DEFAULT_TRACKER_ID: SamsonTracker,
}


def register_tracker(name, factory, *, allow_override=False):
    """注册跟踪器构造器（类或无参/单参可调用对象）。"""
    key = (name or '').strip()
    if not key or not callable(factory):
        raise ValueError(f'非法跟踪器注册：{name!r}')
    if not allow_override and key in _REGISTRY:
        raise ValueError(f'跟踪器已注册：{key!r}')
    _REGISTRY[key] = factory


def unregister_tracker(name):
    """反注册跟踪器（供单测清理）。"""
    return _REGISTRY.pop(name, None) is not None


def registered_trackers():
    """返回已注册跟踪器名称列表（排序稳定）。"""
    return sorted(_REGISTRY)


def create_tracker(name='', params=None):
    """按名创建并配置跟踪器；未知名称立即报错，不静默回退。"""
    key = (name or '').strip() or DEFAULT_TRACKER_ID
    factory = _REGISTRY.get(key)
    if factory is None:
        raise ValueError(
            '未知地面轨迹跟踪算法：%r（已注册：%s）'
            % (key, ', '.join(registered_trackers())))
    tracker = factory()
    if not isinstance(tracker, ITrajectoryTracker):
        raise TypeError(f'跟踪器 {key!r} 未继承 ITrajectoryTracker')
    tracker.configure(params or {})
    return tracker


@contextmanager
def scoped_tracker_registration(name, factory):
    """单测用临时注册上下文，退出时自动清理。"""
    register_tracker(name, factory, allow_override=False)
    try:
        yield name
    finally:
        unregister_tracker(name)


__all__ = [
    'DEFAULT_TRACKER_ID',
    'ITrajectoryTracker',
    'SamsonTracker',
    'TrackerInput',
    'TrackerOutput',
    'VehicleLimits',
    'create_tracker',
    'guard_tracker_output',
    'register_tracker',
    'registered_trackers',
    'scoped_tracker_registration',
    'unregister_tracker',
]
