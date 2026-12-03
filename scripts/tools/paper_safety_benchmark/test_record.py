"""Exercise repeat-run terminal handling without starting the simulator."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")

from cases import NS
from record import Recorder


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
