"""Hand-checkable scoring and pairing cases without ROS or Gazebo."""

import csv
import gzip
from itertools import product
import json
import math

import pytest

from cases import (
    NS, PROTOCOL, cases, config, fixed_tuned_safety_params, map_delay_control, protocol_definition_sha256,
    treatment_obstacle_sources, treatment_safety_params,
)
from score import (
    analyze, episode, frontier, holm_adjust, rectangle_gap, risk_difference, signed_rank,
    stratified_signed_rank, trace_check,
)
from verify import mechanism, moving_brake_witness, timeline, verify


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


def test_post_terminal_obstacle_release_does_not_extend_scoring():
    case, scoring = dynamic_case()
    rows = list(records(case, contact=False))
    rows.extend([
        {"kind": "lidar_moving_hit", "t": 4 * NS // 10, "moving": True},
        {"kind": "contact", "t": 4 * NS // 10, "pairs": [
            ["agc_car::car/base_link::base_collision", "agc_benchmark_obstacle::body::box"]]},
        {"kind": "release", "t": 5 * NS // 10},
    ])

    result = episode(case, rows, scoring)

    assert not result["success"] and not result["collision"] and not result["moving_lidar_seen"]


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


@pytest.mark.parametrize("n, mcnemar", [(4, .125), (6, .03125)])
def test_paired_risk_all_wins_or_ties(n, mcnemar):
    win = risk_difference([False] * n, [True] * n, .05)
    tie = risk_difference([False] * n, [False] * n, .05)
    width = 3.841458820694124 / (n + 3.841458820694124)
    assert win["p_mcnemar"] == mcnemar
    assert win["difference"] == 1 and win["ci"] == pytest.approx([1 - math.sqrt(2) * width, 1])
    assert tie["p_mcnemar"] == 1
    assert tie["difference"] == 0 and tie["ci"] == pytest.approx([-width, width])
    assert win["ci_method"] == tie["ci_method"] == "newcombe_wilson_paired_method_10"


def test_paired_risk_matches_newcombe_method_10_reference_table():
    # Newcombe (1998), Table III, e/f/g/h = 20/12/2/16, with B the first classification.
    a = [True] * 20 + [False] * 12 + [True] * 2 + [False] * 16
    b = [True] * 32 + [False] * 18
    result = risk_difference(a, b, .05)
    assert result["ci"] == pytest.approx([.0562, .3292], abs=.00005)
    assert risk_difference(b, a, .05)["ci"] == pytest.approx([-result["ci"][1], -result["ci"][0]])


def test_stratified_signed_rank_exact_with_ties_and_zeros():
    strata = [[1, 1, -4], [10, 20, 0]]
    weights = [1.5, 1.5, 3, 1, 2]
    exact = sum(abs(sum(s * w for s, w in zip(sign, weights))) >= 3
                for sign in product((-1, 1), repeat=len(weights))) / 2 ** len(weights)
    scoring = {"alpha": .05, "bootstrap_seed": 21, "bootstrap_draws": 10_000}
    result = stratified_signed_rank(strata, scoring)
    assert result["p_raw"] == exact
    assert result["pooled_signed_rank"] == signed_rank([1, 1, -4, 10, 20, 0])
    assert result["p_raw"] != result["pooled_signed_rank"]["p"]
    assert result["median_difference"] == 1
    assert result["ci"] == stratified_signed_rank(strata, scoring)["ci"]
    assert stratified_signed_rank([[0, 0], [0]], scoring)["p_raw"] == 1
    # Every resample retains the ten singleton strata, so the pooled median stays at zero.
    assert stratified_signed_rank([[10, 20]] + [[0]] * 10, scoring)["ci"] == [0, 0]


def test_holm_monotone_adjustment_uses_the_full_registered_family():
    tests = [dict(p_raw=p, p_holm=None, reject_holm_alpha=False) for p in [.03, .012, None, .013, .8]]
    holm_adjust(tests, .05)
    assert [test["p_holm"] for test in tests] == [.09, .06, None, .06, 1]
    assert all(not test["reject_holm_alpha"] for test in tests)
    holm_adjust(tests, .06)
    assert [test["reject_holm_alpha"] for test in tests] == [False, True, False, True, False]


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
    terminal = {"kind": "terminal", "epoch": 2, "t": truth[11]["t"]}
    assert not moving_brake_witness(case, [hit, stop, *truth, terminal], calibration, scoring)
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


def test_fixed_tuned_thresholds_are_physics_derived_and_valid_across_speed_tiers():
    protocol, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    cal = protocol["calibration"]
    low = fixed_tuned_safety_params(cal, 0.6)
    nom = fixed_tuned_safety_params(cal, 1.0)
    high = fixed_tuned_safety_params(cal, 1.5)
    for tier, v_cap in ((low, 0.6), (nom, 1.0), (high, 1.5)):
        assert 0.0 < tier["d_emergency"] < tier["d_collision"] < tier["d_safety"] < tier["d_recover_pass"]
        assert tier["d_recover_slow"] >= tier["d_collision"]
        assert 0.10 <= tier["lidar_sweep_margin_m"] <= 0.3536
        assert 0.0 < tier["v_max_lidar_degraded"] <= tier["v_max_cam_degraded"] <= v_cap
    # Monotonic tightening/relaxation with speed tier.
    assert low["d_collision"] < nom["d_collision"] < high["d_collision"]
    assert low["d_safety"] < nom["d_safety"] < high["d_safety"]
    assert low["lidar_sweep_margin_m"] < nom["lidar_sweep_margin_m"] < high["lidar_sweep_margin_m"]


def test_cbf_qp_and_fixed_tuned_trace_check_and_status_counters(tmp_path):
    protocol, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    cbf_case = {
        "speed_cap_mps": 1.0,
        "treatment": {
            "enforce": True,
            "safety_mode": "cbf_qp",
            "ablation": "none",
            "safety_overrides": {"cbf_gamma": 1.2, "cbf_margin_m": 0.20},
        },
    }
    params = treatment_safety_params(protocol, cbf_case)
    assert params["safety_mode"] == "cbf_qp"
    assert params["cbf_gamma"] == 1.2
    trace_file = tmp_path / "cbf_trace.jsonl"
    header = {
        "kind": "safety_trace_config",
        **params,
        "enforce": True,
        "simulation_skip_map_release": False,
        "simulation_skip_lidar_veto": False,
    }
    trace_file.write_text(json.dumps(header) + "\n")
    trace_check(trace_file, cbf_case, protocol)

    ft_case = {
        "speed_cap_mps": 1.5,
        "treatment": {
            "enforce": True,
            "safety_mode": "fixed",
            "fixed_tuned": True,
            "ablation": "none",
        },
    }
    ft_params = treatment_safety_params(protocol, ft_case)
    ft_trace = tmp_path / "ft_trace.jsonl"
    ft_header = {
        "kind": "safety_trace_config",
        **{("camera_stale_cap_mps" if k == "v_max_cam_degraded"
            else "lidar_stale_cap_mps" if k == "v_max_lidar_degraded" else k): v
           for k, v in ft_params.items()},
        "enforce": True,
        "simulation_skip_map_release": False,
        "simulation_skip_lidar_veto": False,
    }
    ft_trace.write_text(json.dumps(ft_header) + "\n")
    trace_check(ft_trace, ft_case, protocol)

    # Verify cbf_filter_ticks and cbf_infeasible_ticks are counted in episode().
    case, scoring = dynamic_case()
    rows = list(records(case, contact=False))
    rows.append({"kind": "safety", "t": NS // 5, "enforce": True, "intervened": True, "reason": "cbf_qp_filter"})
    rows.append({"kind": "safety", "t": NS // 4, "enforce": True, "intervened": True, "reason": "cbf_qp_infeasible"})
    res = episode(case, rows, scoring)
    assert res["cbf_filter_ticks"] == 1
    assert res["cbf_infeasible_ticks"] == 1
    case["arm"] = "cbf_qp_robust"
    truth = [row for row in rows if row["kind"] == "truth"]
    truth[-1]["car"] = truth[-2]["car"]
    rows.append({"kind": "safety", "t": NS // 10, "enforce": True, "intervened": True,
                 "reason": "cbf_qp_infeasible"})
    res = episode(case, rows, scoring)
    assert res["cbf_infeasible_ticks"] == 2
    assert res["stopped_safety_ticks"] == res["cbf_infeasible_stopped_ticks"] == 1


def test_multi_arm_v4_analyze_and_plot_support_cbf_qp_and_fixed_tuned(tmp_path):
    base, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    v4 = {
        **base,
        "runtime": None,
        "main_arms": ["fixed_tuned", "envelope_directional", "cbf_qp"],
        "primary_pair": ["fixed_tuned", "envelope_directional"],
        "ablations": [],
        "preflight_cases": [["navigation", "control", "nominal"]],
        "arms": {
            "fixed_tuned": {"enforce": True, "safety_mode": "fixed", "fixed_tuned": True, "ablation": "none"},
            "envelope_directional": {"enforce": True, "safety_mode": "envelope_directional", "ablation": "none"},
            "cbf_qp": {"enforce": True, "safety_mode": "cbf_qp", "ablation": "none"},
        },
    }
    digest = "v4-test-digest"
    runs = tmp_path / "runs"
    for case in cases(v4, digest, "preflight"):
        run_dir = runs / case["id"]
        (run_dir / "config").mkdir(parents=True)
        (run_dir / "metrics").mkdir(parents=True)
        (run_dir / "config" / "case.json").write_text(json.dumps(case))
        sample = NS // 10
        ev = [
            {"kind": "approach", "t": 0, "planned_t": 0},
            {"kind": "safety", "t": sample, "enforce": True, "intervened": False},
            {"kind": "truth", "t": 0, "car": [-22.0, 8.0, 0.0], "obstacle": None},
            {"kind": "truth", "t": sample, "car": [-21.9, 8.0, 0.0], "obstacle": None},
            {"kind": "truth", "t": 2 * sample, "car": [-21.8, 8.0, 0.0], "obstacle": None},
            {"kind": "terminal", "t": 2 * sample, "state": "TRACKING_SUCCESS", "reason": "DONE"},
            {"kind": "end_receipt", "t": 2 * sample, "contact_ok": True, "trace_ok": True},
        ]
        (run_dir / "metrics" / "events.jsonl").write_text("\n".join(json.dumps(r) for r in ev) + "\n")
    out = tmp_path / "report"
    report = analyze(v4, digest, "preflight", runs, out)
    assert report["scored_episodes"] == 3
    assert report["complete_pairs"] == 1
    assert {pt["arm"] for pt in report["pareto_points"]} == {"fixed_tuned", "envelope_directional", "cbf_qp"}
    assert (out / "pareto.png").exists()


def test_obstacle_sources_validation_and_safety_expectation_coupling(tmp_path):
    protocol, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    ugv_case = {
        "speed_cap_mps": 1.5,
        "treatment": {
            "enforce": True,
            "safety_mode": "envelope_directional",
            "obstacle_sources": ["car_lidar"],
            "ablation": "none",
        },
    }
    cam_case = {
        "speed_cap_mps": 1.5,
        "treatment": {
            "enforce": True,
            "safety_mode": "fixed",
            "obstacle_sources": ["nadir_projection"],
            "ablation": "none",
        },
    }
    dual_case = {
        "speed_cap_mps": 1.5,
        "treatment": {"enforce": True, "safety_mode": "envelope_directional", "ablation": "none"},
    }
    assert treatment_obstacle_sources(ugv_case) == ["car_lidar"]
    assert treatment_obstacle_sources(cam_case) == ["nadir_projection"]
    assert treatment_obstacle_sources(dual_case) == ["nadir_projection", "car_lidar"]

    ugv_params = treatment_safety_params(protocol, ugv_case)
    assert ugv_params["expect_overhead_source"] is False
    assert ugv_params["expect_lidar_source"] is True

    cam_params = treatment_safety_params(protocol, cam_case)
    assert cam_params["expect_overhead_source"] is True
    assert cam_params["expect_lidar_source"] is False

    # Legacy dual-source trace missing expect_* keys still passes; single-source trace MUST state False.
    legacy_header = {
        "kind": "safety_trace_config",
        **{k: v for k, v in treatment_safety_params(protocol, dual_case).items()
           if k not in {"expect_overhead_source", "expect_lidar_source"}},
        "enforce": True,
        "simulation_skip_map_release": False,
        "simulation_skip_lidar_veto": False,
    }
    legacy_trace = tmp_path / "legacy.jsonl"
    legacy_trace.write_text(json.dumps(legacy_header) + "\n")
    trace_check(legacy_trace, dual_case, protocol)

    bad_ugv_trace = tmp_path / "bad_ugv.jsonl"
    bad_ugv_trace.write_text(json.dumps(legacy_header) + "\n")
    with pytest.raises(ValueError, match="expect_overhead_source"):
        trace_check(bad_ugv_trace, ugv_case, protocol)

    for bad_sources in ([], ["unknown"], ["car_lidar", "car_lidar"], "car_lidar"):
        with pytest.raises(ValueError):
            treatment_obstacle_sources({"treatment": {"obstacle_sources": bad_sources}})

    # Incompatible UGV-only + camera_drop rejected during case expansion.
    bad_proto = {
        **protocol,
        "main_arms": ["ugv_only"],
        "ablations": [],
        "preflight_cases": [["camera_dropout", "long", "nominal"]],
        "arms": {"ugv_only": ugv_case["treatment"]},
    }
    with pytest.raises(ValueError, match="camera_drop"):
        list(cases(bad_proto, "digest", "preflight"))

    # Symmetric: incompatible CAM-only + lidar_drop rejected during case expansion.
    bad_cam_proto = {
        **protocol,
        "scenes": {**protocol["scenes"], "lidar_dropout": {"long": {"event": "lidar_drop", "duration_s": 4.0}}},
        "main_arms": ["cam_only"],
        "ablations": [],
        "preflight_cases": [["lidar_dropout", "long", "nominal"]],
        "arms": {"cam_only": cam_case["treatment"]},
    }
    with pytest.raises(ValueError, match="lidar_drop"):
        list(cases(bad_cam_proto, "digest", "preflight"))

    # CAM-only trace_check rejects any direct LiDAR leak in safety_trace samples.
    cam_header = {
        "kind": "safety_trace_config",
        **{("camera_stale_cap_mps" if k == "v_max_cam_degraded"
            else "lidar_stale_cap_mps" if k == "v_max_lidar_degraded" else k): v
           for k, v in treatment_safety_params(protocol, cam_case).items()},
        "enforce": True,
        "simulation_skip_map_release": False,
        "simulation_skip_lidar_veto": False,
    }
    clean_cam_trace = tmp_path / "clean_cam.jsonl"
    clean_cam_trace.write_text(
        json.dumps(cam_header) + "\n"
        + json.dumps({"kind": "sample", "dual_source": {"last_lidar_stamp_s": -1.0, "compact_frames": []}}) + "\n"
    )
    trace_check(clean_cam_trace, cam_case, protocol)

    leaked_cam_trace = tmp_path / "leaked_cam.jsonl"
    leaked_cam_trace.write_text(
        json.dumps(cam_header) + "\n"
        + json.dumps({"kind": "sample", "dual_source": {"last_lidar_stamp_s": 12.5, "compact_frames": [{"stamp": 12.5}]}}) + "\n"
    )
    with pytest.raises(ValueError, match="direct LiDAR leak"):
        trace_check(leaked_cam_trace, cam_case, protocol)


def test_single_source_runtime_witness_and_drift_rejection():
    base_case, scoring = dynamic_case()

    # 1) Valid UGV-only episode passes and records synergy/source metrics.
    ugv_case = {
        **base_case,
        "treatment": {
            **base_case["treatment"],
            "safety_mode": "envelope_directional",
            "obstacle_sources": ["car_lidar"],
        },
    }
    ugv_rows = list(records(ugv_case, contact=False))
    ugv_rows.append({
        "kind": "navigation", "t": NS // 5, "valid": True, "mode": 2,
        "camera_valid": False, "lidar_valid": True, "receipt_t": NS // 5,
    })
    ugv_rows.append({
        "kind": "input", "t": NS // 5, "source": "map", "disposition": "forwarded",
        "obstacle_source": "car_lidar_only",
    })
    res_ugv = episode(ugv_case, ugv_rows, scoring)
    assert res_ugv["configured_obstacle_sources"] == "car_lidar"
    assert res_ugv["nav_valid_frames"] == 1
    assert res_ugv["nav_lidar_only_frames"] == 1
    assert res_ugv["camera_valid_frames"] == 0
    assert res_ugv["stopped_time_s"] == 0.0
    assert res_ugv["envelope_speed_cap_ratio"] == 0.0

    # UGV-only without navigation witness -> rejected.
    with pytest.raises(ValueError, match="missing valid navigation source witness"):
        episode(ugv_case, list(records(ugv_case, contact=False)), scoring)

    # UGV-only with leaked camera frame -> rejected as drift.
    drifted_ugv = list(ugv_rows) + [{
        "kind": "navigation", "t": NS // 4, "valid": True, "mode": 3,
        "camera_valid": True, "lidar_valid": True, "receipt_t": NS // 4,
    }]
    with pytest.raises(ValueError, match="UGV-only source configuration drift"):
        episode(ugv_case, drifted_ugv, scoring)

    # UGV-only with wrong map_snapshot tag -> rejected as drift.
    bad_tag_ugv = list(records(ugv_case, contact=False)) + [
        {"kind": "navigation", "t": NS // 5, "valid": True, "mode": 2,
         "camera_valid": False, "lidar_valid": True, "receipt_t": NS // 5},
        {"kind": "input", "t": NS // 5, "source": "map", "disposition": "forwarded",
         "obstacle_source": "nadir_depth_car_lidar"},
    ]
    with pytest.raises(ValueError, match="obstacle_source drift"):
        episode(ugv_case, bad_tag_ugv, scoring)

    # 2) Symmetric CAM-only validation and drift rejection.
    cam_case = {
        **base_case,
        "treatment": {
            **base_case["treatment"],
            "safety_mode": "fixed",
            "obstacle_sources": ["nadir_projection"],
        },
    }
    cam_rows = list(records(cam_case, contact=False)) + [
        {"kind": "navigation", "t": NS // 5, "valid": True, "mode": 1,
         "camera_valid": True, "lidar_valid": False, "receipt_t": NS // 5},
        {"kind": "input", "t": NS // 5, "source": "map", "disposition": "forwarded",
         "obstacle_source": "nadir_depth_only"},
    ]
    res_cam = episode(cam_case, cam_rows, scoring)
    assert res_cam["configured_obstacle_sources"] == "nadir_projection"
    assert res_cam["nav_cam_only_frames"] == 1
    assert res_cam["lidar_valid_frames"] == 0

    drifted_cam = list(cam_rows) + [{
        "kind": "navigation", "t": NS // 4, "valid": True, "mode": 3,
        "camera_valid": True, "lidar_valid": True, "receipt_t": NS // 4,
    }]
    with pytest.raises(ValueError, match="CAM-only source configuration drift"):
        episode(cam_case, drifted_cam, scoring)


def test_ugv_only_moving_brake_witness_and_verify_mechanism():
    protocol, digest = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    case = next(item for item in cases(protocol, digest, "preflight")
                if item["scene"] == "dynamic_obstacle" and item["arm"] == "envelope")
    ugv_case = {
        **case,
        "treatment": {
            **case["treatment"],
            "safety_mode": "envelope_directional",
            "obstacle_sources": ["car_lidar"],
        },
    }
    # UGV-only has no air_prior / air_held; moving lidar hit + braking stop must satisfy witness.
    hit = {"kind": "lidar_moving_hit", "epoch": 1, "t": 10 * NS, "moving": True, "air_held": False, "air_prior": None}
    stop = {"kind": "safety", "epoch": 1, "t": 10 * NS + 50_000_000, "reason": "braking_envelope_stop",
            "intervened": True, "executed": [0.0, 0.0]}
    truth = [
        {"kind": "truth", "epoch": 1, "t": 9_900_000_000, "car": [0.0, 0.0, 0.0]},
        {"kind": "truth", "epoch": 1, "t": 10_000_000_000, "car": [0.10, 0.0, 0.0]},
        {"kind": "truth", "epoch": 1, "t": 10_200_000_000, "car": [0.15, 0.0, 0.0]},
        {"kind": "truth", "epoch": 1, "t": 10_300_000_000, "car": [0.15, 0.0, 0.0]},
        {"kind": "truth", "epoch": 1, "t": 10_420_000_000, "car": [0.15, 0.0, 0.0]},
    ]
    assert moving_brake_witness(ugv_case, [hit, stop, *truth], protocol["calibration"], protocol["scoring"])

    # verify.mechanism flags source drift in CSV row for both UGV-only and CAM-only.
    ugv_row = {
        "configured_obstacle_sources": "car_lidar",
        "nav_valid_frames": "5",
        "camera_valid_frames": "1",
        "nav_lidar_only_frames": "4",
        "obstacle_speed_max_mps": "0.45",
        "first_lidar_clearance_m": "2.0",
        "moving_lidar_seen": "True",
        "collision": "False",
        "minimum_dynamic_clearance_m": "1.2",
    }
    errs = mechanism(ugv_case, ugv_row, [hit, stop, *truth], protocol["calibration"], protocol["scoring"])
    assert any("UGV-only navigation source witness violated" in e for e in errs)


def test_v41_observe_keeps_directional_config_without_enforcing_its_brake_witness():
    protocol, _ = config(PROTOCOL.with_name("protocol-v4.1-ral.json"))
    observe = protocol["arms"]["observe"]
    directional = protocol["arms"]["envelope_directional"]
    assert observe == {**directional, "enforce": False}
    case = {"level": "in_bound", "fault": protocol["scenes"]["dynamic_obstacle"]["in_bound"]}
    row = {
        "obstacle_speed_max_mps": "0.45", "first_lidar_clearance_m": "1.0",
        "moving_lidar_seen": "True", "collision": "True", "minimum_dynamic_clearance_m": "-0.01",
    }
    args = row, [], protocol["calibration"], protocol["scoring"]
    assert mechanism(dict(case, arm="observe", treatment=observe), *args) == []
    assert "bounded arm did not establish positive obstacle clearance" in mechanism(
        dict(case, arm="envelope_directional", treatment=directional), *args,
    )


def test_v41_empirical_tracking_error_must_match_runtime_trace(tmp_path):
    protocol, _ = config(PROTOCOL.with_name("protocol-v4.1-ral.json"))
    case = {"treatment": protocol["arms"]["envelope_directional"]}
    assert protocol["calibration_notes"]["braking_envelope_tracking_error_mps"]["recommended_mps"] is None
    header = {
        "kind": "safety_trace_config", **treatment_safety_params(protocol, case),
        "enforce": True, "simulation_skip_map_release": False, "simulation_skip_lidar_veto": False,
    }
    trace = tmp_path / "trace.jsonl"
    trace.write_text(json.dumps({**header, "braking_envelope_tracking_error_mps": 0.0}) + "\n")
    trace_check(trace, case, protocol)
    trace.write_text(json.dumps({**header, "braking_envelope_tracking_error_mps": 0.46}) + "\n")
    with pytest.raises(ValueError, match="braking_envelope_tracking_error_mps"):
        trace_check(trace, case, protocol)


def test_moving_odom_mismatch_requires_observed_overlap_in_scoring_epoch():
    from verify import odom_mismatch_exposure

    case = {"route": {"car_size": [1.0, 1.0], "obstacle_size": [1.0, 1.0, 1.0]}}
    events = [
        {"kind": "approach", "t": NS, "epoch": 1},
        {"kind": "trigger", "t": 2 * NS, "epoch": 1},
        {"kind": "odom_mismatch_active", "t": 3 * NS, "epoch": 1},
        {"kind": "truth", "t": 4 * NS, "epoch": 1, "car": [0, 0, 0], "obstacle": [1.5, 0, 0]},
        {"kind": "release", "t": 5 * NS, "epoch": 1},
        {"kind": "truth", "t": 6 * NS, "epoch": 1, "car": [0, 0, 0], "obstacle": [1.1, 0, 0]},
        {"kind": "terminal", "t": 7 * NS, "epoch": 1},
    ]
    hit = {"kind": "lidar_hit", "t": 4 * NS, "truth_t": 4 * NS, "epoch": 1, "moving": True}
    exposure = odom_mismatch_exposure(case, [*events, hit], 0.20)
    assert exposure["window_start_s"] == 3.0 and exposure["window_end_s"] == 5.0
    assert exposure["moving_lidar_hits"] == 1
    assert exposure["minimum_dynamic_clearance_m"] == pytest.approx(0.50)
    assert exposure["at_or_below_margin"] is False
    assert odom_mismatch_exposure(case, [*events, {**hit, "epoch": 2}], 0.20) is None
    assert odom_mismatch_exposure(case, [*events, {**hit, "t": 6 * NS, "truth_t": 6 * NS}], 0.20) is None
    assert odom_mismatch_exposure(case, [*events, {**hit, "moving": False}], 0.20) is None
    without_mismatch = [row for row in events if row["kind"] != "odom_mismatch_active"]
    assert odom_mismatch_exposure(case, [*without_mismatch, hit], 0.20) is None


@pytest.mark.parametrize(("scene", "fault", "failed_arm"), [
    ("sparse_forest", {"event": "none"}, "ugv_only"),
    ("map_delay", {"event": "map_delay", "delay_s": 1.25}, "envelope_directional"),
])
def test_verify_rejects_timeout_when_preflight_requires_success(tmp_path, scene, fault, failed_arm):
    base, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    proto = {
        **base,
        "runtime": None,
        "main_arms": ["envelope_directional", "ugv_only"],
        "primary_pair": ["envelope_directional", "ugv_only"],
        "ablations": [],
        "scenes": {scene: {"control": fault}},
        "preflight_cases": [[scene, "control", "high"]],
        "preflight_map_delay_directional_success": True,
        "arms": {
            "envelope_directional": {
                "enforce": True, "safety_mode": "envelope_directional",
                "obstacle_sources": ["nadir_projection", "car_lidar"], "ablation": "none",
            },
            "ugv_only": {
                "enforce": True, "safety_mode": "envelope_directional",
                "obstacle_sources": ["car_lidar"], "ablation": "none",
            },
        },
    }
    proto_path = tmp_path / "proto.json"
    proto_path.write_text(json.dumps(proto))
    proto_loaded, digest = config(proto_path)
    runs = tmp_path / "runs"
    for case in cases(proto_loaded, digest, "preflight"):
        run_dir = runs / case["id"]
        (run_dir / "config").mkdir(parents=True)
        (run_dir / "metrics").mkdir(parents=True)
        (run_dir / "config/case.json").write_text(json.dumps(case))
        (run_dir / "metrics/runtime_receipt.json").write_text(json.dumps({"launch_status": 0, "failure": None}))
        for fname in ("benchmark_build.json", "git_commit.txt", "params_applied.yaml",
                      "workspace_fingerprint.json", "toolchain_world.json", "evidence_manifest.json"):
            (run_dir / "config" / fname).write_text("{}" if fname.endswith(".json") else "ok\n")
        sample = NS // 10
        is_ugv = case["arm"] == "ugv_only"
        nav = {"kind": "navigation", "t": sample, "valid": True,
               "mode": 2 if is_ugv else 3, "camera_valid": not is_ugv, "lidar_valid": True, "receipt_t": sample}
        failed = case["arm"] == failed_arm
        term = "MISSION_FAILED" if failed else "TRACKING_SUCCESS"
        ev = [
            {"kind": "approach", "t": 0, "planned_t": 0},
            nav,
            {"kind": "safety", "t": sample, "enforce": True, "intervened": False},
            {"kind": "truth", "t": 0, "car": [-22.0, 8.0, 0.0], "obstacle": None},
            {"kind": "truth", "t": sample, "car": [-21.9, 8.0, 0.0], "obstacle": None},
            {"kind": "terminal", "t": 2 * sample, "state": term, "reason": "TIMEOUT" if failed else "DONE"},
            {"kind": "end_receipt", "t": 2 * sample, "contact_ok": True, "trace_ok": True},
        ]
        if fault["event"] == "map_delay":
            ev.append({"kind": "trigger", "t": sample, "planned_t": sample})
        (run_dir / "metrics/events.jsonl").write_text("\n".join(json.dumps(r) for r in ev) + "\n")
    analysis = tmp_path / "analysis"
    analyze(proto_loaded, digest, "preflight", runs, analysis)
    _, result = verify(proto_path, runs, analysis)
    failed_id = next(c["id"] for c in cases(proto_loaded, digest, "preflight") if c["arm"] == failed_arm)
    assert any("did not reach TRACKING_SUCCESS" in err for err in result["problems"].get(failed_id, []))


def test_fault_window_engagement_probe_and_zero_trigger_rejection():
    protocol, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    case = {
        "arm": "envelope_directional",
        "scene": "map_delay",
        "level": "moderate",
        "route": {
            "route_id": "yard_narrow_alley",
            "world": "yard",
            "car": [-28.5, -36.0, 0.0],
            "goal": [-5.0, -36.0],
            "car_size": [1.0074, 0.5709],
            "reference_length_m": 23.5,
            "trigger_gate": {"type": "halfplane", "point": [-23.0, -36.0], "normal": [1.0, 0.0], "radius_m": 4.0},
        },
        "fault": {"event": "map_delay", "delay_s": 1.1, "duration_s": 6.0, "require_envelope_engagement": True},
        "treatment": {
            "enforce": True,
            "safety_mode": "envelope_directional",
            "braking_envelope_enabled": True,
            "obstacle_sources": ["nadir_projection", "car_lidar"],
        },
        "speed_cap_mps": 1.5,
    }

    def build_events(cap_inside_window):
        rows = [{"kind": "approach", "t": 0, "epoch": 1, "planned_t": None}]
        for step in range(85):
            t = step * (NS // 10)
            x = -24.0 + step * 0.1
            in_win = 1 * NS <= t <= 7 * NS
            reason = "braking_envelope_speed_cap" if (in_win and cap_inside_window) else "braking_envelope_pass"
            rows.append({"kind": "truth", "t": t, "epoch": 1, "car": [x, -36.0, 0.0], "obstacle": None})
            rows.append({"kind": "safety", "t": t, "epoch": 1, "enforce": True,
                         "intervened": in_win and cap_inside_window, "reason": reason})
        rows.append({"kind": "trigger", "t": 1 * NS, "epoch": 1, "planned_t": 1 * NS, "event": "map_delay"})
        rows.append({"kind": "input", "t": 2 * NS, "epoch": 1, "source": "map", "disposition": "delayed", "age_s": 1.25})
        rows.append({"kind": "release", "t": 7 * NS, "epoch": 1, "event": "map_delay"})
        rows.append({"kind": "input", "t": int(7.2 * NS), "epoch": 1, "source": "map", "disposition": "forwarded", "age_s": 0.05})
        rows.append({"kind": "terminal", "t": 8 * NS, "epoch": 1, "state": "TRACKING_SUCCESS", "reason": "DONE"})
        rows.append({"kind": "end_receipt", "t": 8 * NS, "epoch": 1, "contact_ok": True, "trace_ok": True})
        return rows

    # 0/0 engagement inside fault window must be caught by verify.mechanism.
    ev_zero = build_events(False)
    scored_zero = episode(case, ev_zero, protocol["scoring"])
    assert scored_zero["fault_window_ticks"] > 0
    assert scored_zero["fault_window_envelope_cap_ticks"] == 0
    assert abs(scored_zero["fault_window_mean_speed_mps"] - 1.0) < 1e-6
    row_zero = {k: ("" if v is None else str(v)) for k, v in scored_zero.items()}
    errs_zero = mechanism(case, row_zero, ev_zero, protocol["calibration"], protocol["scoring"])
    assert any("did not engage braking envelope" in e for e in errs_zero)

    # Positive engagement inside fault window passes cleanly.
    ev_ok = build_events(True)
    scored_ok = episode(case, ev_ok, protocol["scoring"])
    assert scored_ok["fault_window_envelope_cap_ticks"] > 0
    assert scored_ok["fault_window_intervened_ratio"] == 1.0
    row_ok = {k: ("" if v is None else str(v)) for k, v in scored_ok.items()}
    assert mechanism(case, row_ok, ev_ok, protocol["calibration"], protocol["scoring"]) == []


def test_v41_natural_map_delay_requires_exposure_even_without_intervention():
    protocol, digest = config(PROTOCOL.with_name("protocol-v4.1-ral.json"))
    directional = {
        case["level"]: case for case in cases(protocol, digest, "preflight")
        if case["scene"] == "map_delay" and case["arm"] == "envelope_directional"
    }
    calibration, scoring = protocol["calibration"], protocol["scoring"]
    moderate = {
        "fault_delay_count": "91", "mean_delayed_frame_age_s": "1.108", "source_recovery_s": "0.02",
        "fault_window_envelope_cap_ticks": "0", "fault_window_envelope_stop_ticks": "0",
        "lidar_age_p99_s": "0.152", "lidar_stale_ratio": "0.0",
    }
    assert mechanism(directional["moderate"], moderate, [], calibration, scoring) == []
    for field, value in (("fault_delay_count", "0"), ("mean_delayed_frame_age_s", "0.899"),
                         ("source_recovery_s", "")):
        invalid = {**moderate, field: value}
        assert mechanism(directional["moderate"], invalid, [], calibration, scoring) == [
            "missing delayed frames at the configured age or fresh recovery"
        ]

    high = {**moderate, "mean_delayed_frame_age_s": "1.455"}
    assert mechanism(directional["high"], high, [], calibration, scoring) == []
    high["mean_delayed_frame_age_s"] = "1.249"
    assert mechanism(directional["high"], high, [], calibration, scoring) == [
        "missing delayed frames at the configured age or fresh recovery"
    ]


def map_delay_control_receipt(protocol, digest, safety_hash):
    spec = map_delay_control(protocol)
    speed = spec["params"]["v_cap"]
    phases = {}
    for i, phase in enumerate(("fresh", "delayed", "recovered")):
        delayed = phase == "delayed"
        age = spec["delay_s"] + 0.01 if delayed else 0.01
        output = speed / 2 if delayed else speed
        reason = "braking_envelope_speed_cap" if delayed else "braking_envelope_pass"
        phases[phase] = [dict(stamp_ns=3 * i + j, reason=reason, enforce=True, map_age_s=age,
                              v_raw=speed, v_out=output, cmd_v=output) for j in range(3)]
    return dict(protocol_sha256=digest, safety_filter_sha256=safety_hash, control=spec, phases=phases)


def test_formal_build_requires_bound_positive_control_and_matching_outputs():
    from run import require_verified_formal_build

    protocol, digest = config(PROTOCOL.with_name("protocol-v4.1-ral.json"))
    identity = {"build_type": "Release", "binaries_sha256": {"agc_ground/ground_safety_filter": "a" * 64}}
    preflight = {"problems": {}, "build": identity, "preflight_protocol_sha256": digest,
                 "protocol_definition_sha256": protocol_definition_sha256(protocol)}
    protocol["preflight"] = preflight
    with pytest.raises(ValueError, match="passing preflight"):
        require_verified_formal_build(protocol, identity)
    control = map_delay_control_receipt(protocol, digest, "a" * 64)
    preflight["map_delay_positive_control"] = control
    require_verified_formal_build(protocol, identity)
    with pytest.raises(ValueError, match="passing preflight"):
        require_verified_formal_build(protocol, {**identity, "build_type": "Debug"})
    with pytest.raises(ValueError, match="passing preflight"):
        require_verified_formal_build({**protocol, "formal_first_seed": 1234}, identity)
    control["phases"]["delayed"][0]["cmd_v"] = control["control"]["params"]["v_cap"]
    with pytest.raises(ValueError, match="passing preflight"):
        require_verified_formal_build(protocol, identity)


def test_invalid_preflight_attempt_still_identifies_the_positive_control_build(tmp_path):
    protocol_path = PROTOCOL.with_name("protocol-v4.1-ral.json")
    protocol, digest = config(protocol_path)
    case = next(c for c in cases(protocol, digest, "preflight") if c["seed"] == 743013)
    runs = tmp_path / "runs"
    attempt = runs / "shutdown-failed"
    (attempt / "config").mkdir(parents=True)
    safety_hash = "a" * 64
    identity = {"binaries_sha256": {"agc_ground/ground_safety_filter": safety_hash}}
    (attempt / "config/benchmark_build.json").write_text(json.dumps(identity))
    control = map_delay_control_receipt(protocol, digest, safety_hash)
    (runs / "map-delay-control.json").write_text(json.dumps(control))
    analysis = tmp_path / "analysis"
    analysis.mkdir()
    (analysis / "report.json").write_text(json.dumps({"protocol_sha256": digest, "phase": "preflight"}))
    (analysis / "episodes.csv").write_text(f"id,status,attempts\n{case['id']},invalid,{attempt.name}\n")

    _, result = verify(protocol_path, runs, analysis)
    assert result["problems"][case["id"]] == ["invalid"]
    assert "map_delay_positive_control" not in result["problems"]
    assert result["build"] == identity

    (attempt / "config/benchmark_build.json").unlink()
    _, result = verify(protocol_path, runs, analysis)
    assert result["problems"]["map_delay_positive_control"] == [
        "map-delay positive control has no benchmark safety filter identity to compare"
    ]


def test_multi_comparisons_and_world_stratified_breakdown(tmp_path):
    base, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    proto = {
        **base,
        "status": "frozen",
        "runtime": None,
        "routes": {
            "yard_r": {
                "world": "yard", "car": [-28.5, -36.0, 0.0], "goal": [-5.0, -36.0],
                "car_size": [1.0074, 0.5709], "reference_length_m": 23.5,
            },
            "sparse_r": {
                "world": "sparse_map", "car": [24.0, -14.0, 2.35], "goal": [2.0, 8.0],
                "car_size": [1.0074, 0.5709], "reference_length_m": 36.4,
            },
        },
        "scene_routes": {"nav_pool": ["yard_r", "sparse_r"]},
        "main_arms": ["envelope_directional", "envelope_isotropic", "cbf_qp"],
        "scene_arms": {
            "nav_pool": ["envelope_directional", "envelope_isotropic"],
            "nav_pool/control/high": ["envelope_directional", "envelope_isotropic", "cbf_qp"],
            "nav_pool/control/nominal": ["envelope_directional", "cbf_qp"],
        },
        "primary_pair": ["envelope_isotropic", "envelope_directional"],
        "comparison_pairs": [
            ["envelope_isotropic", "envelope_directional"],
            ["cbf_qp", "envelope_directional"],
        ],
        "analysis_plan": {
            "confirmatory_families": [{
                "id": "H1", "arms": ["envelope_isotropic", "envelope_directional"],
                "scenes": ["nav_pool"], "metrics": ["restricted_time_s", "collision", "minimum_dynamic_clearance_m"],
            }],
            "secondary_families": [{
                "id": "H2", "arms": ["cbf_qp", "envelope_directional"],
                "cells": [["nav_pool", "control", "high", "yard_r"]], "metrics": ["restricted_time_s"],
            }],
        },
        "ablations": [],
        "scenes": {"nav_pool": {"control": {"event": "none"}}},
        "formal_cells": [["nav_pool", "control", "high", 4], ["nav_pool", "control", "nominal", 1]],
        "primary": ["nav_pool", "control", "high"],
        "arms": {
            "envelope_directional": {"enforce": True, "safety_mode": "envelope_directional", "ablation": "none"},
            "envelope_isotropic": {"enforce": True, "safety_mode": "envelope_isotropic", "ablation": "none"},
            "cbf_qp": {"enforce": True, "safety_mode": "cbf_qp", "ablation": "none"},
        },
    }
    proto_path = tmp_path / "proto.json"
    proto_path.write_text(json.dumps(proto))
    proto_loaded, digest = config(proto_path)
    runs = tmp_path / "runs"
    step = NS // 10
    for case in cases(proto_loaded, digest, "formal"):
        run_dir = runs / case["id"]
        (run_dir / "config").mkdir(parents=True)
        (run_dir / "metrics").mkdir(parents=True)
        (run_dir / "config/case.json").write_text(json.dumps(case))
        dur_steps = {"envelope_directional": 4, "cbf_qp": 5, "envelope_isotropic": 6}[case["arm"]]
        x0, y0 = case["route"]["car"][:2]
        ev = [{"kind": "approach", "t": 0, "epoch": 1, "planned_t": None}]
        for i in range(dur_steps + 1):
            ev.append({"kind": "truth", "t": i * step, "epoch": 1, "car": [x0 + 0.1 * i, y0, 0.0], "obstacle": None})
            ev.append({"kind": "safety", "t": i * step, "epoch": 1, "enforce": True, "intervened": False, "reason": "pass"})
        ev.append({"kind": "terminal", "t": dur_steps * step, "epoch": 1, "state": "TRACKING_SUCCESS", "reason": "DONE"})
        ev.append({"kind": "end_receipt", "t": dur_steps * step, "epoch": 1, "contact_ok": True, "trace_ok": True})
        (run_dir / "metrics/events.jsonl").write_text("\n".join(json.dumps(r) for r in ev) + "\n")

    out = tmp_path / "analysis"
    report = analyze(proto_loaded, digest, "formal", runs, out)
    mc = report["multi_comparisons"]
    assert "envelope_isotropic_vs_envelope_directional" in mc
    assert "cbf_qp_vs_envelope_directional" in mc
    iso_vs_dir = mc["envelope_isotropic_vs_envelope_directional"]
    assert iso_vs_dir["nav_pool/control/high"]["restricted_time_s"]["n"] == 4
    assert iso_vs_dir["nav_pool/control/high@world=yard"]["restricted_time_s"]["n"] == 2
    assert iso_vs_dir["nav_pool/control/high@world=sparse_map"]["restricted_time_s"]["n"] == 2
    assert iso_vs_dir["nav_pool/control/high"]["restricted_time_s"]["median_difference"] < 0.0
    assert report["exploratory_per_cell"]["multi_comparisons"] == mc
    primary = report["confirmatory_stratified"]["primary_family"]
    continuous, binary, unavailable = primary["tests"]
    assert primary["n_tests"] == 3
    assert continuous["n"] == continuous["expected_pairs"] == continuous["complete_pairs"] == 4
    assert continuous["median_difference"] == pytest.approx(-.2)
    assert len(continuous["strata"]) == 2 and continuous["p_raw"] == .125
    assert continuous["p_holm"] == .375 and not continuous["reject_holm_alpha"]
    assert binary["p_raw"] == binary["p_holm"] == 1
    assert unavailable["n"] == 0 and unavailable["p_raw"] is unavailable["p_holm"] is None
    assert not unavailable["reject_holm_alpha"]
    secondary = report["confirmatory_stratified"]["secondary_family"]["tests"][0]
    assert secondary["p_raw"] == secondary["p_holm"] == .5 and secondary["n"] == 2
    with (out / "all_pairs.csv").open() as csv_file:
        pair_rows = list(csv.DictReader(csv_file))
    assert len(pair_rows) == 9
    assert {row["arm_a"] for row in pair_rows} == {"envelope_isotropic", "cbf_qp"}
    assert sorted(float(row["delta_restricted_time_s"]) for row in pair_rows) == pytest.approx([-.2] * 4 + [-.1] * 5)
    assert report["primary_complete_pairs"] == report["primary_expected_pairs"] == 4
    assert report["total_complete_pairs"] == report["total_expected_pairs"] == 5
    assert {point["arm"]: point["n"] for point in report["pareto_points"] if point["speed"] == "high"} == dict.fromkeys(
        proto["main_arms"], 4)
    assert {row["delta_active_collision"] for row in pair_rows} == {"0"}
    assert all(row["delta_minimum_dynamic_clearance_m"] == "" for row in pair_rows)
    cbf_slot = next(case for case in cases(proto_loaded, digest, "formal") if case["arm"] == "cbf_qp")
    (runs / cbf_slot["id"] / "config/case.json").unlink()
    partial_out = tmp_path / "partial"
    partial = analyze(proto_loaded, digest, "formal", runs, partial_out)
    assert partial["primary_complete_pairs"] == 4 and partial["total_complete_pairs"] == 4
    assert partial["total_expected_pairs"] == 5
    assert {point["arm"]: point["n"] for point in partial["pareto_points"] if point["speed"] == "high"} == dict.fromkeys(
        proto["main_arms"], 3)
    secondary_partial = partial["confirmatory_stratified"]["secondary_family"]["tests"][0]
    assert secondary_partial["expected_pairs"] == 2 and secondary_partial["complete_pairs"] == 1
    with (partial_out / "all_pairs.csv").open() as csv_file:
        incomplete = [row for row in csv.DictReader(csv_file) if row["status_a"] == "missing"]
    assert len(incomplete) == 1 and incomplete[0]["delta_restricted_time_s"] == ""
    proto_loaded["analysis_plan"]["secondary_families"][0]["cells"] = [["nav_pool", "control", "low"]]
    with pytest.raises(ValueError, match="no scheduled contrast pairs"):
        analyze(proto_loaded, digest, "formal", runs, tmp_path / "bad_scope")


def test_episode_scores_passive_safety_margin_violation_and_lunge_speed():
    import score
    from cases import validate_plant_mismatch

    with pytest.raises(ValueError, match="unsupported plant_mismatch"):
        validate_plant_mismatch({"bogus": 1.0})
    with pytest.raises(ValueError, match="odom_bias_m"):
        validate_plant_mismatch({"odom_bias_m": [0.1]})

    case = {
        "id": "boundary_phase-u_120-high-743900-envelope_directional",
        "pair": "boundary_phase-u_120-high-743900",
        "phase": "formal",
        "scene": "boundary_phase",
        "level": "u_120",
        "speed": "high",
        "seed": 743900,
        "arm": "envelope_directional",
        "order": 1,
        "speed_cap_mps": 1.5,
        "plant_mismatch": {"wheel_mu": 0.45, "cmd_delay_s": 0.10},
        "route": {
            "route_id": "yard_corridor_headon",
            "world": "yard",
            "car": [14.0, 18.0, -1.5707963267948966],
            "goal": [14.0, -10.0],
            "reference_length_m": 28.0,
            "car_size": [1.0074, 0.5709],
            "trigger_gate": {"type": "halfplane", "point": [14.0, 3.2], "normal": [0.0, -1.0], "radius_m": 6.0},
            "obstacle_start": [14.0, 0.35, 0.475],
            "obstacle_direction": [0.0, 1.0],
            "obstacle_size": [0.7, 0.7, 0.9],
            "lunge_duration_s": 0.85,
            "lunge_hold_s": 0.35,
            "exit_lateral_m": 2.4,
            "exit_speed_mps": 1.2,
            "spawn_at_trigger": True,
        },
        "treatment": {
            "enforce": True,
            "safety_mode": "envelope_directional",
            "braking_envelope_enabled": True,
            "braking_envelope_mode": "directional",
            "obstacle_sources": ["nadir_projection", "car_lidar"],
            "ablation": "none",
        },
        "fault": {"event": "moving_obstacle", "speed_mps": 0.30, "air_hold_s": 6.0, "map_latency_s": 0.5},
    }
    scoring = {
        "horizon_s": 120.0,
        "max_truth_gap_s": 0.80,
        "trigger_tolerance_s": 0.15,
        "stationary_mps": 0.05,
        "contact_debounce_s": 0.2,
    }
    # Car drives south at 1.0 m/s, stops at t=1.2s; obstacle moves at 0.30 m/s during lunge [1.0, 1.85],
    # then exits laterally at 1.2 m/s after t=2.2s. Min gap hits ~0.14 m (< 0.20 m margin) while active.
    rows = [
        {"kind": "approach", "t": 0, "epoch": 2},
        {"kind": "trigger", "t": 1_000_000_000, "planned_t": 1_000_000_000, "epoch": 2, "event": "moving_obstacle"},
        {"kind": "release", "t": 4_200_000_000, "epoch": 2, "event": "moving_obstacle"},
        {"kind": "truth", "t": 0, "epoch": 2, "car": [14.0, 4.2, -1.5708], "obstacle": None},
        {"kind": "truth", "t": 500_000_000, "epoch": 2, "car": [14.0, 3.7, -1.5708], "obstacle": None},
        {"kind": "truth", "t": 1_000_000_000, "epoch": 2, "car": [14.0, 3.2, -1.5708], "obstacle": [14.0, 2.0, 1.5708]},
        {"kind": "truth", "t": 1_200_000_000, "epoch": 2, "car": [14.0, 3.0, -1.5708], "obstacle": [14.0, 2.06, 1.5708]},
        {"kind": "truth", "t": 1_850_000_000, "epoch": 2, "car": [14.0, 3.0, -1.5708], "obstacle": [14.0, 2.255, 1.5708]},
        {"kind": "truth", "t": 2_400_000_000, "epoch": 2, "car": [14.0, 3.0, -1.5708], "obstacle": [13.4, 2.255, 1.5708]},
        {"kind": "safety", "t": 1_100_000_000, "epoch": 2, "state": 2, "reason": "braking_envelope_stop",
         "enforce": True, "raw": [1.0, 0.0], "executed": [0.0, 0.0], "intervened": True},
        {"kind": "end_receipt", "t": 2_400_000_000, "epoch": 2, "contact_ok": True, "trace_ok": True},
        {"kind": "terminal", "t": 2_400_000_000, "epoch": 2, "state": "TRACKING_SUCCESS", "reason": "done"},
    ]
    res = score.episode(case, rows, scoring, calibration={"braking_envelope_margin_m": 0.20})
    # Lunge speed excludes the 1.2 m/s lateral exit at t=2.4s!
    assert abs(res["obstacle_speed_max_mps"] - 0.30) < 0.02
    assert res["margin_violation"] is True
    assert res["minimum_active_dynamic_clearance_m"] is not None
    assert res["active_collision"] is False
    assert res["mismatch_wheel_mu"] == 0.45
    assert res["mismatch_cmd_delay_s"] == 0.10


def test_verify_preserves_case_id_keys_and_checks_plant_mismatch_witnesses(tmp_path):
    """Regression: verify() must not shadow loop variable `key` inside car_mm checks and must check odom witness."""
    import csv
    import verify as bench_verify
    from cases import cases as expand_cases, config

    yaml = __import__("yaml")
    proto_path = tmp_path / "proto.json"
    proto = {
        "schema": 1,
        "status": "draft",
        "calibration": {
            "a_brake": 3.2754, "t_react": 0.1841,
            "braking_envelope_tick_bound_s": 0.10, "braking_envelope_margin_m": 0.20,
            "braking_envelope_obstacle_speed_mps": 0.50,
        },
        "route": {"car_size": [1.0074, 0.5709]},
        "routes": {
            "yard_narrow_alley": {
                "world": "yard", "car": [-28.5, -36.0, 0.0], "own": [-26.0, -36.0],
                "target": [-4.0, -36.0], "goal": [-5.0, -36.0], "reference_length_m": 23.5,
            }
        },
        "scene_routes": {"act": ["yard_narrow_alley"], "odom": ["yard_narrow_alley"]},
        "runtime": None,
        "main_arms": ["envelope_directional"],
        "primary_pair": ["envelope_directional"],
        "ablations": [],
        "arms": {
            "envelope_directional": {
                "enforce": True, "safety_mode": "envelope_directional",
                "braking_envelope_enabled": True, "braking_envelope_mode": "directional",
                "obstacle_sources": ["nadir_projection", "car_lidar"], "ablation": "none",
            }
        },
        "scenes": {
            "act": {"severe": {"event": "none", "plant_mismatch": {"wheel_mu": 0.18, "cmd_delay_s": 0.22}}},
            "odom": {"severe": {"event": "none", "plant_mismatch": {"odom_bias_m": [-0.15, 0.12], "odom_bias_yaw_rad": 0.08}}},
        },
        "speed_caps_mps": {"high": 1.5},
        "preflight_cases": [
            ["act", "severe", "high", "yard_narrow_alley"],
            ["odom", "severe", "high", "yard_narrow_alley"],
        ],
        "preflight_seed": 743990,
        "formal_first_seed": 744000,
        "formal_cells": [],
        "primary": ["act", "severe", "high"],
        "scoring": {"horizon_s": 120.0, "max_truth_gap_s": 0.12, "trigger_tolerance_s": 0.15, "stationary_mps": 0.05, "contact_debounce_s": 0.2},
    }
    proto_path.write_text(json.dumps(proto))
    protocol, digest = config(proto_path)
    expanded = list(expand_cases(protocol, digest, "preflight"))
    runs_dir = tmp_path / "runs"
    analysis_dir = tmp_path / "analysis"
    analysis_dir.mkdir()
    (analysis_dir / "report.json").write_text(json.dumps({"protocol_sha256": digest, "phase": "preflight"}))

    ep_rows = []
    for idx, c in enumerate(expanded):
        run_id = f"run-{idx}"
        rdir = runs_dir / run_id
        (rdir / "config").mkdir(parents=True)
        (rdir / "metrics").mkdir(parents=True)
        (rdir / "metrics/runtime_receipt.json").write_text(json.dumps({"launch_status": 0, "failure": None}))
        for fname in ("benchmark_build.json", "git_commit.txt", "params_applied.yaml",
                      "workspace_fingerprint.json", "toolchain_world.json", "evidence_manifest.json"):
            content = json.dumps({"head": "abc"}) if fname.endswith(".json") else "ok\n"
            (rdir / "config" / fname).write_text(content)
        (rdir / "config/launch.json").write_text(json.dumps({
            "obstacle_sources": ["nadir_projection", "car_lidar"],
            "world": "yard",
            "plant_mismatch": c["plant_mismatch"],
        }))
        perc_p = rdir / "config/overlay-agc_perception/share/agc_perception/config/perception.yaml"
        perc_p.parent.mkdir(parents=True)
        perc_doc = {"map_adapter": {"ros__parameters": {"obstacle_sources": ["nadir_projection", "car_lidar"]}}}
        if c["scene"] == "odom":
            perc_doc["ground_odom_adapter"] = {"ros__parameters": {"gt_topic": "/agc/experiment/paper_safety/gt_car"}}
        perc_p.write_text(yaml.safe_dump(perc_doc))
        if c["scene"] == "act":
            sim_p = rdir / "config/overlay-agc_sim/share/agc_sim/config/car.yaml"
            sim_p.parent.mkdir(parents=True)
            sim_p.write_text(yaml.safe_dump({"agc_sim": {"car": {"model": {"wheel_mu": 0.18, "cmd_delay_s": 0.22}}}}))
        events = [{"kind": "approach", "t": 0, "epoch": 1}]
        if c["scene"] == "odom":
            events.append({"kind": "odom_mismatch_active", "t": NS, "epoch": 1})
        (rdir / "metrics/events.jsonl").write_text("\n".join(json.dumps(e) for e in events) + "\n")
        ep_rows.append({
            "id": c["id"], "status": "scored", "run_id": run_id, "success": "True",
            "configured_obstacle_sources": "nadir_projection,car_lidar",
            "nav_valid_frames": "10", "nav_full_frames": "10",
        })
    with (analysis_dir / "episodes.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(ep_rows[0].keys()))
        w.writeheader()
        w.writerows(ep_rows)

    _, result = bench_verify.verify(proto_path, runs_dir, analysis_dir)
    assert result["problems"] == {}
    assert set(result["evidence"].keys()) == {c["id"] for c in expanded}

    # Missing runtime odom_mismatch_active witness must be flagged under the exact case ID!
    odom_case = next(c for c in expanded if c["scene"] == "odom")
    odom_run = runs_dir / "run-1/metrics/events.jsonl"
    odom_run.write_text(json.dumps({"kind": "approach", "t": 0, "epoch": 1}) + "\n")
    _, bad_res = bench_verify.verify(proto_path, runs_dir, analysis_dir)
    assert odom_case["id"] in bad_res["problems"]
    assert any("odom_mismatch_active" in msg for msg in bad_res["problems"][odom_case["id"]])

    # Evidence must include the applied relay overlay itself.
    odom_overlay = odom_run.parents[1] / "config/overlay-agc_perception/share/agc_perception/config/perception.yaml"
    odom_overlay.unlink()
    _, missing_overlay = bench_verify.verify(proto_path, runs_dir, analysis_dir)
    assert any("missing overlay" in msg for msg in missing_overlay["problems"][odom_case["id"]])


@pytest.mark.parametrize("compressed", [False, True])
def test_trace_check_lidar_age_window_and_verify_realtime_gate(tmp_path, compressed):
    """trace_check reports in-window lidar_age_p99_s / stale_ratio and verify.mechanism enforces bounds."""
    import verify as bench_verify

    protocol = {
        "calibration": {
            "a_brake": 3.2754, "t_react": 0.1841,
            "braking_envelope_tick_bound_s": 0.10, "braking_envelope_margin_m": 0.20,
            "braking_envelope_obstacle_speed_mps": 0.50,
        },
        "scoring": {
            "stationary_mps": 0.05,
            "trigger_tolerance_s": 0.15,
            "max_lidar_age_p99_s": 0.16,
            "max_lidar_stale_ratio": 0.01,
        },
    }
    dual_case = {
        "id": "nav-dual",
        "arm": "envelope_directional",
        "scene": "narrow_navigation",
        "level": "control",
        "speed": "high",
        "speed_cap_mps": 1.5,
        "runtime": {"backend": "full", "sim_rtf": 1.0},
        "fault": {"event": "none"},
        "treatment": {
            "enforce": True,
            "safety_mode": "envelope_directional",
            "braking_envelope_enabled": True,
            "braking_envelope_mode": "directional",
            "obstacle_sources": ["nadir_projection", "car_lidar"],
            "ablation": "none",
        },
    }
    cfg_line = {
        "kind": "safety_trace_config",
        "enforce": True,
        "safety_mode": "envelope_directional",
        "braking_envelope_enabled": True,
        "braking_envelope_mode": "directional",
        "a_brake": 3.2754,
        "t_react": 0.1841,
        "braking_envelope_tick_bound_s": 0.10,
        "braking_envelope_margin_m": 0.20,
        "braking_envelope_obstacle_speed_mps": 0.50,
        "expect_overhead_source": True,
        "expect_lidar_source": True,
        "simulation_skip_map_release": False,
        "simulation_skip_lidar_veto": False,
    }
    # Pre-window sample has huge age & stale=True (must be excluded by window); in-window samples are clean.
    samples = [
        {"kind": "sample", "now_s": 5.0, "expect_lidar_stale": True, "dual_source": {"last_lidar_stamp_s": 1.0}},
        *[
            {"kind": "sample", "now_s": 10.0 + 0.1 * i, "expect_lidar_stale": False,
             "dual_source": {"last_lidar_stamp_s": 10.0 + 0.1 * i - 0.08}}
            for i in range(20)
        ],
    ]
    trace_file = tmp_path / "safety_trace.jsonl"
    trace_text = "\n".join(json.dumps(x) for x in [cfg_line, *samples]) + "\n"
    if compressed:
        trace_file.with_suffix(".jsonl.gz").write_bytes(gzip.compress(trace_text.encode()))
    else:
        trace_file.write_text(trace_text)
    stats = trace_check(trace_file, dual_case, protocol, window=(10.0, 12.0))
    assert stats["trace_window_samples"] == 20
    assert stats["lidar_age_p99_s"] == pytest.approx(0.08, abs=1e-6)
    assert stats["lidar_stale_ratio"] == 0.0

    # Clean episode passes realtime gate.
    clean_row = {
        "configured_obstacle_sources": "nadir_projection,car_lidar",
        "nav_valid_frames": "20", "nav_full_frames": "20",
        "lidar_age_p99_s": f"{stats['lidar_age_p99_s']:.4f}",
        "lidar_stale_ratio": f"{stats['lidar_stale_ratio']:.4f}",
    }
    assert bench_verify.mechanism(dual_case, clean_row, [], protocol["calibration"], protocol["scoring"]) == []

    # Distorted sim_rtf (>0.15s p99 or >=1% stale) must be rejected.
    bad_row = {**clean_row, "lidar_age_p99_s": "0.2200", "lidar_stale_ratio": "0.0200"}
    errs = bench_verify.mechanism(dual_case, bad_row, [], protocol["calibration"], protocol["scoring"])
    assert any("lidar_age_p99_s" in e for e in errs)
    assert any("lidar_stale_ratio" in e for e in errs)

    # CAM-only arm does not require direct lidar age/stale witnesses.
    cam_case = {
        **dual_case,
        "arm": "cam_only",
        "treatment": {**dual_case["treatment"], "obstacle_sources": ["nadir_projection"]},
    }
    cam_row = {
        "configured_obstacle_sources": "nadir_projection",
        "nav_valid_frames": "20", "nav_cam_only_frames": "20", "lidar_valid_frames": "0",
        "lidar_age_p99_s": "", "lidar_stale_ratio": "",
    }
    assert bench_verify.mechanism(cam_case, cam_row, [], protocol["calibration"], protocol["scoring"]) == []


def test_verify_isotropic_baseline_liveness_timeout_rules():
    """envelope_isotropic lateral-conservatism TIMEOUT is classified into
    baseline_liveness_timeouts iff zero collision, path>=2m, stop_ratio>=0.20,
    zero infra/realtime defects, and paired envelope_directional passed cleanly."""
    import verify as bench_verify

    iso_case = {
        "id": "narrow_navigation-control-high-743004-envelope_isotropic",
        "pair": "narrow_navigation-control-high-743004",
        "scene": "narrow_navigation",
        "arm": "envelope_isotropic",
        "treatment": {"safety_mode": "envelope_isotropic"},
        "fault": {"event": "none"},
        "route": {"route_id": "sparse_forest_se"},
    }
    good_iso_row = {
        "terminal": "MISSION_FAILED", "reason": "TIMEOUT",
        "collision": "False", "contact_events": "0",
        "envelope_stop_ratio": "0.539", "path_length_m": "22.58",
    }
    kind = bench_verify._baseline_liveness_kind(iso_case)
    assert bench_verify._is_mission_timeout(good_iso_row)
    assert bench_verify._baseline_timeout_witness(kind, iso_case, good_iso_row)
    assert bench_verify._is_baseline_liveness_error(
        "control scene narrow_navigation did not reach TRACKING_SUCCESS", iso_case, False
    ) is True
    # Hard realtime / infra errors are NEVER waived.
    assert bench_verify._is_baseline_liveness_error(
        "lidar_age_p99_s 0.2200s exceeded bound 0.1600s", iso_case, False
    ) is False
    assert bench_verify._is_baseline_liveness_error(
        "launch did not shut down normally", iso_case, False
    ) is False
    # 0m planner deadlock, collision, low stop ratio, or non-isotropic arm MUST NOT qualify.
    for override in ({"path_length_m": "0.0"}, {"collision": "True"}, {"envelope_stop_ratio": "0.05"}):
        assert bench_verify._baseline_timeout_witness(kind, iso_case, {**good_iso_row, **override}) is None
    dir_case = {**iso_case, "arm": "envelope_directional", "treatment": {"safety_mode": "envelope_directional"}}
    assert bench_verify._baseline_liveness_kind(dir_case) is None
    # Post-trigger fault errors are NOT waived (only pre-trigger gate non-reach).
    fault_iso_case = {**iso_case, "scene": "map_delay", "fault": {"event": "map_delay", "delay_s": 1.25}}
    assert bench_verify._is_baseline_liveness_error("missing trigger or release", fault_iso_case, False) is True
    assert bench_verify._is_baseline_liveness_error(
        "map_delay fault window did not engage braking envelope (0/0 trigger)", fault_iso_case, True
    ) is False


@pytest.mark.parametrize("outcome", [
    "infeasible_ratio", "stopped_ratio", "short_cbf_stagnation", "short_unrelated_stop", "collision",
    "no_liveness_witness", "directional_timeout", "directional_missing", "directional_dirty", "baseline_stale",
    "post_trigger_fault_error",
])
def test_verify_robust_cbf_timeout_requires_a_clean_paired_directional(tmp_path, outcome):
    protocol, _ = config(PROTOCOL.with_name("protocol-v4-ral.json"))
    protocol.update(
        route={"route_id": "test_route", "world": "yard"}, scene_routes={},
        preflight_cases=[["map_delay", "moderate", "high"]],
        scenes={"map_delay": {"moderate": {"event": "map_delay", "duration_s": 2, "delay_s": 1}}},
        scene_arms={"map_delay/moderate/high": ["cbf_qp_robust", "envelope_directional"]},
        repeat_for_reset=None,
    )
    protocol["arms"]["cbf_qp_robust"] = protocol["arms"]["cbf_qp"]
    protocol_path = tmp_path / "protocol.json"
    protocol_path.write_text(json.dumps(protocol))
    protocol, digest = config(protocol_path)
    analysis = tmp_path / "analysis"
    analysis.mkdir()
    (analysis / "report.json").write_text(json.dumps({"protocol_sha256": digest, "phase": "preflight"}))
    rows = []
    runs = tmp_path / "runs"
    for case in cases(protocol, digest, "preflight"):
        run_dir = runs / case["id"]
        (run_dir / "config").mkdir(parents=True)
        (run_dir / "metrics").mkdir()
        (run_dir / "metrics/runtime_receipt.json").write_text(json.dumps({"launch_status": 0, "failure": None}))
        for filename in ("benchmark_build.json", "evidence_manifest.json", "git_commit.txt", "params_applied.yaml",
                         "workspace_fingerprint.json", "toolchain_world.json"):
            (run_dir / "config" / filename).write_text("{}")
        events = [{"kind": "trigger", "t": NS}, {"kind": "release", "t": 3 * NS}]
        (run_dir / "metrics/events.jsonl").write_text("\n".join(map(json.dumps, events)))
        row = dict(id=case["id"], run_id=case["id"], status="scored", success="True",
                   terminal="TRACKING_SUCCESS", reason="DONE", collision="False", contact_events="0",
                   fault_delay_count="5", mean_delayed_frame_age_s="1.1", source_recovery_s="1.0",
                   path_length_m="2.0", duration_s="10", stopped_time_s="2.9", trace_window_samples="100",
                   cbf_infeasible_ticks="20", stopped_safety_ticks="20", cbf_infeasible_stopped_ticks="0",
                   lidar_age_p99_s="0.10", lidar_stale_ratio="0")
        if case["arm"] == "cbf_qp_robust":
            baseline_id = case["id"]
            row.update(success="False", terminal="MISSION_FAILED", reason="TIMEOUT")
            if outcome == "stopped_ratio":
                row.update(cbf_infeasible_ticks="19", stopped_time_s="3.0")
            elif outcome in {"short_cbf_stagnation", "short_unrelated_stop"}:
                row.update(path_length_m="1.0", stopped_time_s="3.0",
                           cbf_infeasible_stopped_ticks="11" if outcome == "short_cbf_stagnation" else "10")
            elif outcome == "collision":
                row.update(collision="True", contact_events="1")
            elif outcome == "no_liveness_witness":
                row.update(cbf_infeasible_ticks="19")
            elif outcome == "baseline_stale":
                row.update(lidar_stale_ratio="0.02")
            elif outcome == "post_trigger_fault_error":
                row.update(fault_delay_count="0")
        elif outcome == "directional_timeout":
            row.update(success="False", terminal="MISSION_FAILED", reason="TIMEOUT")
        elif outcome == "directional_dirty":
            (run_dir / "config/evidence_manifest.json").unlink()
        elif outcome == "directional_missing":
            row.update(status="missing")
        rows.append(row)
    with (analysis / "episodes.csv").open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    _, receipt = verify(protocol_path, runs, analysis)
    if outcome in {"infeasible_ratio", "stopped_ratio", "short_cbf_stagnation"}:
        assert receipt["problems"] == {}
        waiver = receipt["baseline_liveness_timeouts"][baseline_id]
        assert waiver["arm"] == "cbf_qp_robust" and waiver["reached_trigger"] is True
        assert waiver["waived_liveness_checks"] == []
        assert waiver["paired_directional_id"] in receipt["evidence"]
    else:
        assert baseline_id in receipt["problems"]
        assert "baseline_liveness_timeouts" not in receipt
        if outcome.startswith("directional_"):
            assert "did not pass cleanly" in receipt["problems"][baseline_id][-1]


def test_verify_flags_scene_manifest_own_uav_spawn_mismatch(tmp_path):
    protocol, _ = config(PROTOCOL.with_name("protocol-v4.1-ral.json"))
    protocol["preflight_cases"] = [["single_source_overhead", "control", "nominal"]]
    protocol["scene_routes"] = {"single_source_overhead": ["sparse_forest_se"]}
    protocol["repeat_for_reset"] = None
    protocol_path = tmp_path / "protocol.json"
    protocol_path.write_text(json.dumps(protocol))
    protocol, digest = config(protocol_path)
    analysis = tmp_path / "analysis"
    analysis.mkdir()
    (analysis / "report.json").write_text(json.dumps({"protocol_sha256": digest, "phase": "preflight"}))

    rows = []
    runs = tmp_path / "runs"
    preflight = list(cases(protocol, digest, "preflight"))
    bad_id = next(c["id"] for c in preflight if c["arm"] == "cam_only")
    safety_hash = "a" * 64
    for case in preflight:
        run_dir = runs / case["id"]
        (run_dir / "config").mkdir(parents=True)
        (run_dir / "metrics").mkdir()
        (run_dir / "metrics/runtime_receipt.json").write_text(json.dumps({"launch_status": 0, "failure": None}))
        (run_dir / "config/benchmark_build.json").write_text(json.dumps({
            "binaries_sha256": {"agc_ground/ground_safety_filter": safety_hash},
        }))
        for filename in ("evidence_manifest.json", "git_commit.txt", "params_applied.yaml",
                         "workspace_fingerprint.json", "toolchain_world.json"):
            (run_dir / "config" / filename).write_text("{}")
        own_xy = (-34.0, -2.0) if case["id"] == bad_id else tuple(case["route"]["own"])
        (run_dir / "config/scene_manifest.json").write_text(json.dumps({
            "spawn_layout": {
                "spawn": {
                    "car": {"x": case["route"]["car"][0], "y": case["route"]["car"][1]},
                    "target": {"x": case["route"]["target"][0], "y": case["route"]["target"][1]},
                    "own_uav": {"x": own_xy[0], "y": own_xy[1]},
                }
            }
        }))
        (run_dir / "metrics/events.jsonl").write_text("")
        rows.append(dict(
            id=case["id"], run_id=case["id"], status="scored", success="True",
            terminal="TRACKING_SUCCESS", reason="DONE", collision="False", contact_events="0",
            fault_delay_count="0", mean_delayed_frame_age_s="", source_recovery_s="",
            path_length_m="30.0", duration_s="30", stopped_time_s="0.0", trace_window_samples="100",
            cbf_infeasible_ticks="0", stopped_safety_ticks="0", cbf_infeasible_stopped_ticks="0",
            nav_valid_frames="10",
            nav_cam_only_frames="10" if case["arm"] == "cam_only" else "0",
            nav_lidar_only_frames="10" if case["arm"] == "ugv_only" else "0",
            nav_full_frames="10" if case["arm"] == "envelope_directional" else "0",
            camera_valid_frames="0" if case["arm"] == "ugv_only" else "10",
            lidar_valid_frames="0" if case["arm"] == "cam_only" else "10",
            lidar_age_p99_s="" if case["arm"] == "cam_only" else "0.10",
            lidar_stale_ratio="" if case["arm"] == "cam_only" else "0",
        ))
    with (analysis / "episodes.csv").open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    _, missing = verify(protocol_path, runs, analysis)
    assert "map_delay_positive_control" in missing["problems"]
    control = map_delay_control_receipt(protocol, digest, safety_hash)
    (runs / "map-delay-control.json").write_text(json.dumps(control))
    _, receipt = verify(protocol_path, runs, analysis)
    assert receipt["map_delay_positive_control"] == control
    assert bad_id in receipt["problems"]
    assert any("own_uav" in msg for msg in receipt["problems"][bad_id])
    assert len(receipt["problems"]) == 1


def test_verify_formal_batch_allow_partial_checks_build_and_skips_missing(tmp_path):
    protocol = json.loads(PROTOCOL.read_text())
    build = {
        "build_type": "Release",
        "binaries_sha256": {"agc_ground/ground_safety_filter": "a" * 64},
        "head": "oldhead",
    }
    protocol["status"] = "frozen"
    protocol["preflight"] = {"build": build, "problems": {}}
    proto_path = tmp_path / "frozen.json"
    proto_path.write_text(json.dumps(protocol))
    loaded, digest = config(proto_path)
    formal_cases = list(cases(loaded, digest, "formal"))
    c0 = formal_cases[0]

    runs = tmp_path / "runs"
    run_id = f"20261208-{c0['id']}-010101-abcd"
    run_dir = runs / run_id
    (run_dir / "config").mkdir(parents=True)
    (run_dir / "metrics").mkdir(parents=True)
    (run_dir / "config/case.json").write_text(json.dumps(c0))
    (run_dir / "config/benchmark_build.json").write_text(json.dumps({**build, "head": "newhead"}))
    for fname in ("git_commit.txt", "params_applied.yaml", "workspace_fingerprint.json",
                  "toolchain_world.json", "evidence_manifest.json"):
        (run_dir / "config" / fname).write_text("{}\n")
    (run_dir / "metrics/runtime_receipt.json").write_text(json.dumps({"launch_status": 0, "failure": None}))
    (run_dir / "metrics/events.jsonl").write_text(json.dumps({"kind": "terminal", "epoch": 1, "t": 1_000_000_000}) + "\n")

    analysis = tmp_path / "analysis"
    analysis.mkdir()
    (analysis / "report.json").write_text(json.dumps({"protocol_sha256": digest, "phase": "formal"}))
    fields = ["id", "status", "run_id", "attempts", "configured_obstacle_sources", "lidar_age_p99_s", "lidar_stale_ratio"]
    with (analysis / "episodes.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fields)
        writer.writeheader()
        for case in formal_cases:
            if case["id"] == c0["id"]:
                writer.writerow({
                    "id": c0["id"], "status": "scored", "run_id": run_id, "attempts": run_id,
                    "configured_obstacle_sources": "nadir_projection,car_lidar",
                    "lidar_age_p99_s": "0.10", "lidar_stale_ratio": "0.0",
                })
            else:
                writer.writerow({
                    "id": case["id"], "status": "missing", "run_id": "", "attempts": "",
                    "configured_obstacle_sources": "", "lidar_age_p99_s": "", "lidar_stale_ratio": "",
                })

    _, receipt = verify(proto_path, runs, analysis, phase="formal", allow_partial=True)
    assert receipt["problems"] == {}
    assert c0["id"] in receipt["evidence"]

    # Mismatched binary hash must fail formal batch verification.
    (run_dir / "config/benchmark_build.json").write_text(json.dumps({
        "build_type": "Release", "binaries_sha256": {"agc_ground/ground_safety_filter": "b" * 64}, "head": "newhead",
    }))
    _, bad_receipt = verify(proto_path, runs, analysis, phase="formal", allow_partial=True)
    assert "build" in bad_receipt["problems"]


