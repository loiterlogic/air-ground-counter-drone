"""Exercise benchmark recorder behavior without starting the simulator."""

from collections import deque
from functools import partial
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")

from cases import NS
from record import Recorder


@pytest.mark.parametrize(
    "event,trigger_ms,queued_ms,source_ms,early_delivery_ms,delay_ms",
    [
        # 742617-fixed (B2 order 11), run 20261203-162253-a3ef.
        ("map_delay", 31300, 32992, 33000, 34996, 2000),
        ("map_delay", 31300, 33992, 34000, 35992, 2000),
        ("map_delay", 31300, 35488, 35500, 37492, 2000),
        ("map_delay", 31300, 36496, 36500, 38496, 2000),
        # 743000-envelope (B2 order 17), run 20261203-195503-20ff.
        ("moving_obstacle", 41136, 41496, 41500, 41848, 350),
        ("moving_obstacle", 41136, 41988, 42000, 42344, 350),
        ("moving_obstacle", 41136, 42488, 42500, 42844, 350),
    ],
)
def test_relay_waits_for_source_age_from_formal_failure_evidence(
    event, trigger_ms, queued_ms, source_ms, early_delivery_ms, delay_ms,
):
    ms = NS // 1000
    fault = {"delay_s": delay_ms / 1000, "duration_s": 8.0} if event == "map_delay" else {
        "map_latency_s": delay_ms / 1000, "speed_mps": 0.9, "air_hold_s": 3.0,
    }
    recorder = SimpleNamespace(
        clock=queued_ms * ms, started=trigger_ms * ms, stopped=None, epoch=2,
        event=event, fault=fault, route={"obstacle_travel_m": 2.4}, spawn_at_trigger=False,
        delay_queue=deque(), map_pub=Mock(), write=Mock(),
    )
    recorder.active = partial(Recorder.active, recorder)
    recorder.holding_air_prior = partial(Recorder.holding_air_prior, recorder)
    recorder.record_forward = partial(Recorder.record_forward, recorder)
    sec, nanosec = divmod(source_ms * ms, NS)
    stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
    frame = SimpleNamespace(epoch_id=2, geometry=SimpleNamespace(header=SimpleNamespace(stamp=stamp)))
    Recorder.on_map(recorder, frame)

    recorder.clock = early_delivery_ms * ms
    Recorder.advance_event(recorder)
    recorder.map_pub.publish.assert_not_called()

    recorder.clock = (source_ms + delay_ms) * ms
    Recorder.advance_event(recorder)
    recorder.map_pub.publish.assert_called_once_with(frame)
    recorder.write.assert_called_with(
        "input", source="map", stamp_t=source_ms * ms, disposition="delayed", age_s=delay_ms / 1000,
    )


def repeat_recorder(terminal, stopped=None):
    return SimpleNamespace(
        clock=325 * NS, drain_truth=Mock(), approach=None, planned=None,
        active=lambda: False, first_finished=True, epoch=3, starting_epoch=2,
        terminal=terminal, last_truth=326 * NS, stopped=stopped,
        error=None, finished=False, write=Mock(),
    )


def test_repeat_terminal_before_release_fails_without_wall_watchdog():
    recorder = repeat_recorder(326 * NS)
    Recorder.on_clock(recorder, SimpleNamespace(clock=SimpleNamespace(sec=326, nanosec=0)))
    assert recorder.error == "epoch 3 terminated before the repeated obstacle event completed"
    assert not recorder.finished


def test_release_before_repeat_terminal_completes_successfully():
    recorder = repeat_recorder(326 * NS, stopped=325 * NS)
    Recorder.on_clock(recorder, SimpleNamespace(clock=SimpleNamespace(sec=326, nanosec=0)))
    assert recorder.error is None and recorder.finished
    recorder.write.assert_called_once_with("repeat_complete")


def test_release_after_repeat_terminal_does_not_count():
    recorder = repeat_recorder(325 * NS, stopped=326 * NS)
    Recorder.on_clock(recorder, SimpleNamespace(clock=SimpleNamespace(sec=326, nanosec=0)))
    assert recorder.error == "epoch 3 terminated before the repeated obstacle event completed"
    recorder.write.assert_not_called()


def test_repeat_map_records_only_occupied_cells_near_matched_pose():
    stamp = 21 * NS
    car = [0, 0, 0]
    recorder = SimpleNamespace(commit=20 * NS, recent_poses=[(stamp, car)], write=Mock())
    occupancy = [0.0] * 49
    sources = [0] * 49
    occupancy[0] = occupancy[24] = 1.0
    sources[0], sources[24] = 2, 1
    msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=21, nanosec=0)),
        width=7, height=7, resolution=1.0, origin_x=-3, origin_y=-3,
        occupancy_ratio=occupancy, evidence_sources=sources,
    )
    Recorder.record_repeat_cells(recorder, msg)
    recorder.write.assert_called_once_with(
        "repeat_map_cells", stamp, truth_t=stamp, car=car, origin=[-3, -3], resolution=1.0,
        occupied=[[3, 3, 1.0, 1]],
    )


def test_recorder_triggers_generalized_spatial_gate_for_map_delay():
    from cases import resolve_trigger_gate

    route = {
        "trigger_gate": {"type": "halfplane", "point": [-23.0, -37.2], "normal": [1.0, 0.0], "radius_m": 4.0},
    }
    recorder = SimpleNamespace(
        clock=None, approach=10 * NS, planned=None, started=None, stopped=None,
        terminal=None, last_truth=None, epoch=2, starting_epoch=1, first_finished=False,
        contact_continuous=True, error=None, finished=False,
        event="map_delay", fault={"delay_s": 1.2, "duration_s": 8.0}, route=route,
        spawn_at_trigger=False, trigger_gate=resolve_trigger_gate(route, "map_delay"),
        recent_poses=deque([(11 * NS, [-24.0, -37.2, 0.0], None, None, None)]),
        drain_truth=Mock(), count_publishers=Mock(return_value=1),
        active=lambda: False, write=Mock(),
    )
    # Before crossing x = -23.0 -> must not trigger.
    Recorder.on_clock(recorder, SimpleNamespace(clock=SimpleNamespace(sec=11, nanosec=0)))
    assert recorder.planned is None and recorder.started is None

    # Past x = -23.0 but far outside radius_m=4.0 -> still must not trigger.
    recorder.recent_poses.append((12 * NS, [-22.5, -20.0, 0.0], None, None, None))
    Recorder.on_clock(recorder, SimpleNamespace(clock=SimpleNamespace(sec=12, nanosec=0)))
    assert recorder.planned is None and recorder.started is None

    # Crossing inside the alley gate -> triggers cleanly at exact pose stamp.
    recorder.recent_poses.append((13 * NS, [-22.8, -37.2, 0.0], None, None, None))
    Recorder.on_clock(recorder, SimpleNamespace(clock=SimpleNamespace(sec=13, nanosec=0)))
    assert recorder.planned == 13 * NS and recorder.started == 13 * NS
    recorder.write.assert_any_call("trigger", planned_t=13 * NS, event="map_delay")


def test_obstacle_sdf_and_move_align_with_obstacle_direction():
    import math
    from record import obstacle_sdf, obstacle_yaw

    route = {
        "obstacle_start": [14.3, -0.35, 0.475],
        "obstacle_direction": [-0.88, 0.475],
        "obstacle_size": [0.7, 0.7, 0.9],
    }
    expected_yaw = math.atan2(0.475, -0.88)
    assert math.isclose(obstacle_yaw(route), expected_yaw, rel_tol=1e-9)
    sdf = obstacle_sdf(route)
    assert f"<pose>14.3 -0.35 0.475 0 0 {expected_yaw:.6f}</pose>" in sdf

    published = []
    recorder = SimpleNamespace(
        route=route,
        obstacle_cmd=SimpleNamespace(publish=lambda cmd: (published.append(cmd), True)[1]),
        error=None,
    )
    Recorder.move(recorder, 0.45)
    assert recorder.error is None
    assert len(published) == 1
    assert math.isclose(published[0].linear.x, 0.45, rel_tol=1e-9)
    assert math.isclose(published[0].linear.y, 0.0, abs_tol=1e-12)
