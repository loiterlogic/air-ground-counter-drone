"""Hand-checkable scoring and pairing cases without ROS or Gazebo."""

import json
import math

import pytest

from cases import NS, PROTOCOL, cases, config
from score import analyze, episode, frontier, rectangle_gap, risk_difference, signed_rank
from verify import moving_brake_witness


def dynamic_case():
    protocol, digest = config(PROTOCOL)
    case = next(item for item in cases(protocol, digest, "preflight")
                if item["scene"] == "dynamic_obstacle" and item["arm"] == "fixed")
    return case, protocol["scoring"]


def records(case, contact=True):
    sample = NS // 10
    yield {"kind": "approach", "t": 0, "planned_t": sample}
    yield {"kind": "trigger", "t": sample, "planned_t": sample}
    yield {"kind": "safety", "t": sample, "enforce": case["treatment"]["enforce"],
           "intervened": True}
    for i in range(4):
        yield {"kind": "truth", "t": i * sample, "car": [i, 0, 0], "obstacle": [3, 0, 0]}
    if contact:
        yield {"kind": "contact", "t": 2 * sample, "pairs": [
            ["agc_car::car/base_link::base_collision", "agc_benchmark_obstacle::body::box"]]}
        yield {"kind": "contact", "t": 3 * sample, "pairs": [
            ["agc_car::car/base_link::base_collision", "agc_benchmark_obstacle::body::box"]]}
    yield {"kind": "terminal", "t": 3 * sample, "state": "MISSION_FAILED", "reason": "TIMEOUT"}
    yield {"kind": "end_receipt", "t": 3 * sample, "contact_ok": True, "trace_ok": True}


def test_timeout_is_scored_failure_and_contacts_are_debounced():
    case, scoring = dynamic_case()
    result = episode(case, records(case), scoring)
    assert not result["success"] and result["collision"] and result["contact_events"] == 1
    assert result["treatment_s"] is None and result["restricted_time_s"] == scoring["horizon_s"]
    assert result["minimum_clearance_m"] < 0
    assert result["mean_cruise_speed_mps"] == pytest.approx(10)
    assert result["smoothness_rad_per_m"] == 0


def test_axis_and_diagonal_clearance():
    assert rectangle_gap([0, 0, 0], [2, 2], [3, 0, 0], [2, 2]) == pytest.approx(1)
    assert rectangle_gap([0, 0, 0], [2, 2], [3, 3, 0], [2, 2]) == pytest.approx(math.sqrt(2))
    assert rectangle_gap([0, 0, 0], [2, 2], [1, 0, 0], [2, 2]) == pytest.approx(-1)


def test_wilcoxon_ties_zero_and_paired_risk():
    assert signed_rank([0, 0]) == {"n_nonzero": 0, "w": 0, "p": 1}
    assert signed_rank([1, 1, 1, 0]) == {"n_nonzero": 3, "w": 0, "p": .25}
    assert signed_rank([1, -1]) == {"n_nonzero": 2, "w": 1.5, "p": 1}
    risk = risk_difference([True, True, False, False], [False, False, True, False], .05)
    assert risk["difference"] == -.25
    assert risk["ci"][0] < -.25 < risk["ci"][1]
    assert risk_difference([False] * 8, [False] * 8, .05)["ci"][1] > 0


def test_frontier_removes_only_strictly_dominated_points():
    points = [{"time": 3, "clearance": 2}, {"time": 5, "clearance": 1},
              {"time": 5, "clearance": 4}, {"time": 3, "clearance": 2}]
    assert frontier(points) == [points[i] for i in (0, 2, 3)]


def test_missing_pair_remains_in_output(tmp_path):
    protocol, digest = config(PROTOCOL)
    case, _ = dynamic_case()
    source = tmp_path / "runs" / "one"
    (source / "config").mkdir(parents=True)
    (source / "metrics").mkdir()
    (source / "config/case.json").write_text(json.dumps(case))
    (source / "metrics/events.jsonl").write_text("\n".join(map(json.dumps, records(case))))
    trace = {"kind": "safety_trace_config", **protocol["calibration"],
             "braking_envelope_enabled": False, "enforce": True,
             "simulation_skip_map_release": False, "simulation_skip_lidar_veto": False}
    (source / "metrics/safety_trace.jsonl").write_text(json.dumps(trace) + "\n")
    result = analyze(protocol, digest, "preflight", source.parent, tmp_path / "score")
    assert result["complete_pairs"] == 0 and result["scored_episodes"] == 1
    assert "scored,missing" in (tmp_path / "score/pairs.csv").read_text()
    assert (tmp_path / "score/pareto.png").is_file()


def test_formal_matrix_cannot_start_with_draft():
    protocol, digest = config(PROTOCOL)
    with pytest.raises(ValueError, match="frozen"):
        next(cases(protocol, digest, "formal"))


def test_lidar_veto_requires_moving_hit_without_overhead_occupancy_and_sustained_rest():
    protocol, _ = config(PROTOCOL)
    case, scoring = dynamic_case()
    hit = {"kind": "lidar_moving_hit", "epoch": 2, "t": 80_000_000,
           "moving": True, "air_held": True, "air_prior": {"source_bits": 1, "occupied_fraction": 0.0}}
    stop = {"kind": "safety", "epoch": 2, "t": 100_000_000, "reason": "lidar_braking_sweep",
            "intervened": True, "executed": [0., 0.]}
    truth = [{"kind": "truth", "epoch": 2, "t": i * 20_000_000,
              "car": [min(i, 9) * .02, 0., 0.]} for i in range(22)]
    calibration = protocol["calibration"]
    assert moving_brake_witness(case, [hit, stop, *truth], calibration, scoring)
    assert not moving_brake_witness(case, [hit, stop, *truth[:12]], calibration, scoring)
    hit["air_prior"]["occupied_fraction"] = 1.0
    assert not moving_brake_witness(case, [hit, stop, *truth], calibration, scoring)
