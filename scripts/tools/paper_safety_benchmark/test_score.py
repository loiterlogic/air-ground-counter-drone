"""Hand-checkable scoring and pairing cases without ROS or Gazebo."""

import json
import math

import pytest

from cases import NS, PROTOCOL, cases, config
from score import analyze, episode, frontier, rectangle_gap, risk_difference, signed_rank
from verify import moving_brake_witness, timeline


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


def test_triggered_obstacle_entry_uses_only_observed_motion():
    case, scoring = dynamic_case()
    case["route"]["spawn_at_trigger"] = True
    rows = list(records(case, contact=False))
    truth = [row for row in rows if row["kind"] == "truth"]
    truth[0]["obstacle"] = None
    for index, row in enumerate(truth[1:]):
        row["obstacle"] = [3 + .04 * index, 0, 0]
    assert episode(case, rows, scoring)["obstacle_speed_max_mps"] == pytest.approx(.4)
    truth[2]["obstacle"] = None
    with pytest.raises(ValueError, match="missing dynamic obstacle pose after entry"):
        episode(case, rows, scoring)


def test_timeout_before_entry_gate_keeps_the_unexposed_failure():
    case, scoring = dynamic_case()
    case["route"].update(spawn_at_trigger=True, trigger_at_y_m=-4.7)
    rows = [row for row in records(case, contact=False) if row["kind"] != "trigger"]
    for row in rows:
        if row["kind"] == "truth":
            row["obstacle"] = None
    result = episode(case, rows, scoring)
    assert not result["success"] and not result["exposed"]
    assert result["minimum_dynamic_clearance_m"] is None


def test_triggered_entry_requires_prior_absence_and_timely_appearance():
    case, scoring = dynamic_case()
    case["route"]["spawn_at_trigger"] = True
    case["route"].pop("trigger_at_y_m", None)
    time = NS // 10
    travel = round(case["route"]["obstacle_travel_m"] / case["fault"]["speed_mps"] * NS)
    absent = {"kind": "truth", "t": 0, "obstacle": None, "epoch": 2}
    first = {"kind": "truth", "t": time, "obstacle": case["route"]["obstacle_start"], "epoch": 2}
    rows = [{"kind": "approach", "t": 0, "epoch": 2},
            {"kind": "trigger", "t": time, "epoch": 2},
            {"kind": "release", "t": time + travel, "epoch": 2}, absent, first]
    assert not timeline(case, rows, scoring)
    first["t"] += NS
    assert "missing timely obstacle entry" in timeline(case, rows, scoring)[0]
    absent["obstacle"] = first["obstacle"]
    assert "obstacle absence before trigger" in timeline(case, rows, scoring)[0]


def test_entry_gate_is_checked_against_gazebo_truth():
    case, scoring = dynamic_case()
    case["route"].update(spawn_at_trigger=True, trigger_at_y_m=-4.7)
    trigger = NS
    duration = round(case["route"]["obstacle_travel_m"] / case["fault"]["speed_mps"] * NS)
    before = {"kind": "truth", "t": trigger - 20_000_000, "car": [14, -4.6, 0], "obstacle": None, "epoch": 2}
    entered = {"kind": "truth", "t": trigger, "car": [14, -4.7, 0],
               "obstacle": case["route"]["obstacle_start"], "epoch": 2}
    rows = [{"kind": "approach", "t": 0, "epoch": 2},
            {"kind": "trigger", "t": trigger, "epoch": 2},
            {"kind": "release", "t": trigger + duration, "epoch": 2}, before, entered]
    assert not timeline(case, rows, scoring)
    entered["car"][1] = -4.69
    assert "trigger did not follow the registered entry gate" in timeline(case, rows, scoring)[0]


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
    runtime = source / "metrics/runtime_receipt.json"
    runtime.write_text(json.dumps({"failure": None, "launch_status": 0}))
    trace = {"kind": "safety_trace_config", **protocol["calibration"],
             "braking_envelope_enabled": False, "enforce": True,
             "simulation_skip_map_release": False, "simulation_skip_lidar_veto": False}
    (source / "metrics/safety_trace.jsonl").write_text(json.dumps(trace) + "\n")
    result = analyze(protocol, digest, "preflight", source.parent, tmp_path / "score")
    assert result["complete_pairs"] == 0 and result["scored_episodes"] == 1
    assert "scored,missing" in (tmp_path / "score/pairs.csv").read_text()
    assert (tmp_path / "score/pareto.png").is_file()
    runtime.write_text(json.dumps({"failure": "repeat interrupted", "launch_status": 0}))
    failed = analyze(protocol, digest, "preflight", source.parent, tmp_path / "failed")
    assert failed["scored_episodes"] == 0
    assert "infrastructure failure: repeat interrupted" in (tmp_path / "failed/episodes.csv").read_text()


def test_formal_matrix_cannot_start_with_draft():
    protocol, digest = config(PROTOCOL)
    with pytest.raises(ValueError, match="frozen"):
        next(cases(protocol, digest, "formal"))


def test_scene_route_override_preserves_unrelated_scenes():
    protocol, digest = config(PROTOCOL)
    protocol["scene_routes"] = {"dynamic_obstacle": {"spawn_at_trigger": True}}
    for case in cases(protocol, digest, "preflight"):
        assert case["route"].get("spawn_at_trigger", False) == (case["scene"] == "dynamic_obstacle")
        assert case["route"]["car_size"] == protocol["route"]["car_size"]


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


def test_stratified_v2_protocol_expands_to_400_episodes_with_disjoint_seeds():
    v2_path = PROTOCOL.with_name("protocol-v2-stratified.json")
    protocol, digest = config(v2_path)
    assert protocol["runtime"]["sim_rtf"] == 2.0
    assert protocol["scoring"]["horizon_s"] == 100.0
    preflight = list(cases(protocol, digest, "preflight"))
    assert len(preflight) == 15
    assert {c["seed"] for c in preflight} == {742195}

    frozen = {**protocol, "status": "frozen"}
    formal = list(cases(frozen, digest, "formal"))
    assert len(formal) == 400
    pairs = {}
    for c in formal:
        pairs.setdefault(c["pair"], []).append(c)
    assert len(pairs) == 152
    seeds = sorted({c["seed"] for c in formal})
    assert seeds == list(range(742200, 742200 + 152))
    primary_pairs = [rows for rows in pairs.values() if rows[0]["scene"] == "dynamic_obstacle"
                     and rows[0]["level"] == "in_bound" and rows[0]["speed"] == "nominal"]
    assert len(primary_pairs) == 32
    assert all(len(rows) == 5 for rows in primary_pairs)
    other_pairs = [rows for rows in pairs.values() if rows not in primary_pairs]
    assert len(other_pairs) == 120
    assert all(len(rows) == 2 for rows in other_pairs)
    # 50/50 arm alternation per cell
    by_cell = {}
    for rows in pairs.values():
        key = (rows[0]["scene"], rows[0]["level"], rows[0]["speed"])
        by_cell.setdefault(key, []).append(rows[0]["arm"])
    for key, first_arms in by_cell.items():
        assert first_arms.count("fixed") == first_arms.count("envelope"), key


def test_legacy_protocol_still_expands_to_1824_episodes():
    protocol, digest = config(PROTOCOL)
    frozen = {**protocol, "status": "frozen"}
    formal = list(cases(frozen, digest, "formal"))
    assert len(formal) == 1824
