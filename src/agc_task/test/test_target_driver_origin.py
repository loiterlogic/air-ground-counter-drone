"""Unit tests for target_driver pre-arm origin tracking and arm-time locking."""

from __future__ import annotations

import importlib.util
import math
import sys
import types
from pathlib import Path

import pytest

DRIVER_PATH = Path(__file__).resolve().parents[1] / 'scripts' / 'target_driver.py'


class _Stub:
    def __init__(self, *args, **kwargs):
        pass

    def __call__(self, *args, **kwargs):
        return _Stub()

    def __getattr__(self, name):
        return _Stub()

    def __getitem__(self, key):
        return _Stub()


def _load_driver():
    stub_names = (
        'rclpy', 'rclpy.executors', 'rclpy.node', 'rclpy.qos',
        'agc_control', 'agc_control.qos_profiles',
        'px4_msgs', 'px4_msgs.msg', 'std_msgs', 'std_msgs.msg',
        'agc_msgs', 'agc_msgs.msg', 'nav_msgs', 'nav_msgs.msg',
    )
    saved = {name: sys.modules.get(name) for name in stub_names}
    try:
        for name in stub_names:
            mod = types.ModuleType(name)
            mod.__getattr__ = lambda _attr: _Stub()  # type: ignore[method-assign]
            sys.modules[name] = mod
        sys.modules['rclpy.node'].Node = object
        sys.modules['px4_msgs.msg'].VehicleStatus = types.SimpleNamespace(
            NAVIGATION_STATE_OFFBOARD=14)
        spec = importlib.util.spec_from_file_location('target_driver_origin_under_test', DRIVER_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        for name, old in saved.items():
            if old is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = old


_MOD = _load_driver()


def _make_driver():
    obj = _MOD.IntruderDriver.__new__(_MOD.IntruderDriver)
    obj.motion_ = 'static'
    obj.origins_ = None
    obj.origin_locked_ = False
    obj.last_epoch_ = None
    obj.armed_ = False
    obj.nav_state_ = 0
    obj.have_odom_ = False
    obj.pos_ = None
    obj.speed_ = None
    obj.t0_ = None
    obj.episode_armed_ = False
    obj.stable_since_ = None
    obj.terminated_ = False
    obj.link_lost_ = False
    obj.link_loss_on_us_ = None
    obj.gate_open_ = False
    obj.gate_t0_us_ = None
    obj.gate_warned_ = False
    obj.alt_m_ = 12.0
    obj.run_region_radius_m_ = 15.0
    obj.get_logger = lambda: _Stub()
    return obj


def _odom(x, y, z):
    return types.SimpleNamespace(position=(x, y, z), velocity=(0.0, 0.0, 0.0))


def _status(armed, nav_state=4):
    return types.SimpleNamespace(nav_state=nav_state, arming_state=2 if armed else 1)


def test_origin_tracks_pre_arm_ekf2_reset_and_locks_on_arm():
    """Replay case 10 EKF2 xy_reset (1->2) before arming: origin must lock at arm-time pose."""
    drv = _make_driver()

    # Pre-reset odom before epoch=1 must not anchor origins_.
    drv._on_odom(_odom(5.0, -5.0, 1.0))
    assert drv.origins_ is None
    assert not drv.origin_locked_

    # Epoch 1 committed, initial pre-GPS-lock odom arrives while disarmed.
    drv._on_epoch(types.SimpleNamespace(data=1))
    drv._on_odom(_odom(-0.00012, 0.00007, -0.01214))
    assert drv.origins_ == pytest.approx((-0.00012, 0.00007, -0.01214))
    assert not drv.origin_locked_

    # PX4 EKF2 GPS lock causes xy_reset 1->2 (+0.636, +0.198) then settles to (+0.451, +0.213)
    # while the drone is still disarmed on the ground.
    drv._on_odom(_odom(0.636, 0.198, -0.041))
    assert drv.origins_ == pytest.approx((0.636, 0.198, -0.041))
    drv._on_odom(_odom(0.451, 0.213, -0.040))
    assert drv.origins_ == pytest.approx((0.451, 0.213, -0.040))
    assert not drv.origin_locked_

    # Non-finite odom sample must not corrupt origins_.
    drv._on_odom(_odom(math.nan, 0.0, 0.0))
    assert drv.origins_ == pytest.approx((0.451, 0.213, -0.040))

    # PX4 arms -> origin locks permanently at the settled ground pose.
    drv._on_status(_status(armed=True, nav_state=14))
    assert drv.origin_locked_
    locked = drv.origins_
    assert locked == pytest.approx((0.451, 0.213, -0.040))
    assert drv._start_pose() == pytest.approx((0.451, 0.213, -12.040))

    # In-flight hover, repeat episode resets, and later disarm must never overwrite origins_.
    drv._on_odom(_odom(0.410, 0.198, -12.040))
    drv._on_epoch(types.SimpleNamespace(data=2))
    drv._on_odom(_odom(0.460, 0.220, -11.980))
    drv._on_epoch(types.SimpleNamespace(data=3))
    drv._on_status(_status(armed=False, nav_state=4))
    drv._on_odom(_odom(0.0, 0.0, 0.0))
    assert drv.origin_locked_
    assert drv.origins_ == locked
    assert drv._start_pose() == pytest.approx((0.451, 0.213, -12.040))


def test_origin_locks_immediately_when_armed_before_first_post_epoch_odom():
    """If VehicleStatus(armed=True) precedes the first post-epoch odom, lock on that odom."""
    drv = _make_driver()
    drv._on_status(_status(armed=True, nav_state=14))
    assert drv.origins_ is None
    assert not drv.origin_locked_

    drv._on_epoch(types.SimpleNamespace(data=1))
    drv._on_odom(_odom(0.25, -0.15, -0.02))
    assert drv.origin_locked_
    assert drv.origins_ == pytest.approx((0.25, -0.15, -0.02))

    drv._on_odom(_odom(0.80, -0.80, -12.0))
    assert drv.origins_ == pytest.approx((0.25, -0.15, -0.02))
