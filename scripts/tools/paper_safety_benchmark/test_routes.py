"""Offline unit tests for generalized trigger_gate, multi-map resolution, and 4-gate route auditing."""

from collections import Counter
from copy import deepcopy
import json
from pathlib import Path

import pytest

from cases import NS, PROTOCOL, cases, config, gate_reached, resolve_route, resolve_trigger_gate
from geometry import map_yaml_path, static_geometry
from routes import check_catalog, check_route
from score import confirmatory_stratified, episode as score_episode
from verify import timeline


def test_cell_arm_overrides_prefer_speed_then_level_then_scene_then_main():
    protocol, digest = config(PROTOCOL.with_name("protocol-v4-ral.json"))
    protocol.update(
        status="frozen",
        scene_arms={
            "map_delay": ["envelope_directional"],
            "map_delay/moderate": ["envelope_directional", "envelope_isotropic"],
            "map_delay/moderate/high": ["envelope_directional", "cbf_qp_robust"],
        },
        formal_cells=[
            ["map_delay", "moderate", "high", 1], ["map_delay", "moderate", "nominal", 1],
            ["map_delay", "high", "high", 1], ["narrow_navigation", "control", "high", 1],
        ],
    )
    protocol["arms"]["cbf_qp_robust"] = protocol["arms"]["cbf_qp"]
    selected = {}
    for case in cases(protocol, digest, "formal"):
        selected.setdefault((case["scene"], case["level"], case["speed"]), []).append(case["arm"])
    assert selected == {
        ("map_delay", "moderate", "high"): ["envelope_directional", "cbf_qp_robust"],
        ("map_delay", "moderate", "nominal"): ["envelope_isotropic", "envelope_directional"],
        ("map_delay", "high", "high"): ["envelope_directional"],
        ("narrow_navigation", "control", "high"): protocol["main_arms"][::-1],
    }


CATALOG = Path(__file__).with_name("routes-v4-ral.json")


def test_trigger_gate_halfplane_circle_and_legacy_fallback():
    hp = resolve_trigger_gate(
        {"trigger_gate": {"type": "halfplane", "point": [10.0, 2.0], "normal": [1.0, 0.0], "radius_m": 3.0}},
        "map_delay",
    )
    assert hp["type"] == "halfplane"
    assert not gate_reached(hp, [9.9, 2.0, 0.0])
    assert gate_reached(hp, [10.0, 2.0, 0.0])
    assert gate_reached(hp, [10.5, 4.0, 0.0])
    # Beyond radius_m -> rejected even though past the infinite half-plane.
    assert not gate_reached(hp, [10.5, 10.0, 0.0])

    circ = resolve_trigger_gate(
        {"trigger_gate": {"type": "circle", "center": [-5.0, 3.0], "radius_m": 2.0}},
        "camera_drop",
    )
    assert not gate_reached(circ, [-2.5, 3.0, 0.0])
    assert gate_reached(circ, [-3.5, 3.0, 0.0])

    legacy = resolve_trigger_gate({"spawn_at_trigger": True, "trigger_at_y_m": 2.0}, "moving_obstacle")
    assert legacy["type"] == "halfplane"
    assert not gate_reached(legacy, [14.0, 2.5, -1.57])
    assert gate_reached(legacy, [14.0, 2.0, -1.57])
    assert resolve_trigger_gate({"trigger_gate": {"type": "circle", "center": [0, 0], "radius_m": 1}}, "none") is None


def test_resolve_route_supports_named_catalog_and_overrides():
    protocol = {
        "route": {"car_size": [1.0, 0.6], "world": "yard"},
        "routes": {
            "r_sparse": {"world": "sparse_map", "car": [0.0, 0.0, 0.0], "goal": [10.0, 0.0]},
        },
        "scene_routes": {
            "s1": "r_sparse",
            "s2": {"route_id": "r_sparse", "goal": [12.0, 0.0]},
        },
    }
    r1 = resolve_route(protocol, "s1")
    assert r1["world"] == "sparse_map" and r1["car_size"] == [1.0, 0.6] and r1["route_id"] == "r_sparse"
    r2 = resolve_route(protocol, "s2")
    assert r2["world"] == "sparse_map" and r2["goal"] == [12.0, 0.0]
    with pytest.raises(ValueError, match="unknown route_id"):
        resolve_route({**protocol, "scene_routes": {"bad": "missing"}}, "bad")


def test_multi_map_geometry_and_env_override(monkeypatch, tmp_path):
    assert map_yaml_path("yard").name == "yard.yaml"
    assert map_yaml_path("sparse_map").name == "sparse_map.yaml"
    assert len(static_geometry("sparse_map")) == 150

    fake = tmp_path / "sparse_frozen.yaml"
    fake.write_text("map: sparse_map\n")
    monkeypatch.setenv("AGC_BENCHMARK_MAP_YAML", json.dumps({"sparse_map": str(fake)}))
    assert map_yaml_path("sparse_map") == fake


def test_spatial_trigger_gate_works_for_non_obstacle_faults_in_score_and_verify():
    route = {
        "world": "yard",
        "car": [-28.5, -37.2, 0.0],
        "goal": [-6.0, -37.2],
        "car_size": [1.0074, 0.5709],
        "reference_length_m": 22.9,
        "trigger_gate": {"type": "halfplane", "point": [-23.0, -37.2], "normal": [1.0, 0.0], "radius_m": 4.0},
    }
    case = {
        "route": route,
        "fault": {"event": "map_delay", "delay_s": 1.2, "duration_s": 8.0},
        "treatment": {"enforce": True, "obstacle_sources": ["nadir_projection", "car_lidar"]},
        "arm": "envelope_directional",
        "level": "moderate",
        "scene": "map_delay",
        "speed_cap_mps": 1.0,
    }
    scoring = {
        "horizon_s": 120.0, "max_truth_gap_s": 0.12, "trigger_tolerance_s": 0.15,
        "stationary_mps": 0.05, "contact_debounce_s": 0.2,
    }
    # Build synthetic episode crossing x=-23.0 at t=1.0s and releasing at t=9.0s.
    rows = [
        {"kind": "reset", "t": 0, "epoch": 1},
        {"kind": "approach", "t": 0, "epoch": 1, "planned_t": None},
    ]
    for step in range(105):
        t = step * (NS // 10)
        x = -24.0 + step * 0.1  # crosses -23.0 at step=10 (t=1.0s)
        rows.append({"kind": "truth", "t": t, "epoch": 1, "car": [x, -37.2, 0.0], "obstacle": None})
        rows.append({"kind": "safety", "t": t, "epoch": 1, "enforce": True, "intervened": False, "reason": "pass"})
    rows.append({"kind": "trigger", "t": 1 * NS, "epoch": 1, "planned_t": 1 * NS, "event": "map_delay"})
    rows.append({"kind": "release", "t": 9 * NS, "epoch": 1, "event": "map_delay"})
    rows.append({"kind": "terminal", "t": 10 * NS, "epoch": 1, "state": "TRACKING_SUCCESS", "reason": "ok"})
    rows.append({"kind": "end_receipt", "t": 10 * NS, "epoch": 1, "contact_ok": True, "trace_ok": True})

    assert timeline(case, rows, scoring) == []
    res = score_episode(case, rows, scoring)
    assert res["exposed"] and res["success"]

    # Mistimed trigger (before car reached the spatial gate) must be flagged by verify.timeline.
    bad_rows = [dict(r, t=NS // 2, planned_t=NS // 2) if r["kind"] == "trigger" else r for r in rows]
    bad_rows = [dict(r, t=int(8.5 * NS)) if r["kind"] == "release" else r for r in bad_rows]
    errs = timeline(case, bad_rows, scoring)
    assert any("registered entry gate" in err for err in errs)


def test_v4_ral_route_catalog_passes_all_four_offline_gates():
    summary = check_catalog(CATALOG)
    assert summary["ok"], json.dumps(summary, indent=2)
    routes = summary["routes"]
    assert len(routes) == 7
    yard_routes = [k for k, v in routes.items() if v["metrics"]["world"] == "yard"]
    sparse_routes = [k for k, v in routes.items() if v["metrics"]["world"] == "sparse_map"]
    assert len(yard_routes) == 4 and len(sparse_routes) == 3
    for rep in routes.values():
        assert all(rep["gates"].values())


def test_route_checker_catches_each_gate_violation():
    catalog = json.loads(CATALOG.read_text())
    cal = catalog["calibration"]

    # Gate 1: car start clipping into obstacle + own UAV ground spawn inside hall_north_part9.
    bad_g1 = deepcopy(catalog["routes"]["yard_narrow_alley"])
    bad_g1["car"] = [-20.0, -30.0, 0.0]  # dead-center inside container_yard_a
    rep1 = check_route(bad_g1, cal)
    assert not rep1["gates"]["gate1_static"]

    bad_g1_uav = deepcopy(catalog["routes"]["yard_occluded_corner"])
    bad_g1_uav["own"] = [-27.0, 25.0]  # inside hall_north_part9 -> caused air_hover_timeout in Gazebo
    rep1_uav = check_route(bad_g1_uav, cal)
    assert not rep1_uav["gates"]["gate1_static"]
    assert any("own UAV ground spawn clearance" in p for p in rep1_uav["problems"])

    # Gate 2: anti-escape checkpoint far from optimal path + 99-ring goal proximity regression.
    bad_g2 = deepcopy(catalog["routes"]["yard_narrow_alley"])
    bad_g2["audit"]["must_pass_near"] = [{"point": [0.0, 0.0], "radius_m": 2.0}]
    rep2 = check_route(bad_g2, cal)
    assert not rep2["gates"]["gate2_planning"]

    bad_g2_99 = deepcopy(catalog["routes"]["yard_narrow_alley"])
    bad_g2_99["goal"] = [-6.0, -37.2]  # d99=1.00 m -> caused hybrid_astar start_collision in Gazebo
    rep2_99 = check_route(bad_g2_99, cal)
    assert not rep2_99["gates"]["gate2_planning"]
    assert any("99-ring" in p for p in rep2_99["problems"])

    # Gate 3: trigger gate already satisfied at start.
    bad_g3 = deepcopy(catalog["routes"]["yard_narrow_alley"])
    bad_g3["trigger_gate"]["point"] = [-30.0, -37.2]
    rep3 = check_route(bad_g3, cal)
    assert not rep3["gates"]["gate3_observability"]

    # Gate 4: dynamic obstacle placed too close to trigger point OR driving over car stop pose.
    bad_g4 = deepcopy(catalog["routes"]["yard_corridor_cross"])
    bad_g4["trigger_gate"]["point"] = [14.0, 1.0]
    rep4 = check_route(bad_g4, cal, max_speed_cap_mps=1.5)
    assert not rep4["gates"]["gate4_dynamic"]

    bad_g4_chase = deepcopy(catalog["routes"]["sparse_forest_cross"])
    bad_g4_chase["obstacle_start"] = [-3.0, -2.8, 0.475]
    bad_g4_chase["obstacle_direction"] = [-0.24, 0.97]  # drives directly north over car stop pose at (-3.75, 0.25)
    rep4_chase = check_route(bad_g4_chase, cal, max_speed_cap_mps=1.5)
    assert not rep4_chase["gates"]["gate4_dynamic"]
    assert any("encroaches on car stop pose" in p for p in rep4_chase["problems"])


def test_m21_smoke_protocol_expands_and_passes_route_checks():
    from cases import cases as expand_cases, config

    smoke_path = Path(__file__).with_name("preflight-m21-routes-smoke.json")
    protocol, digest = config(smoke_path)
    assert protocol["engineering_only"] is True
    expanded = list(expand_cases(protocol, digest, "preflight"))
    assert len(expanded) == 12
    worlds = {c["route"]["world"] for c in expanded}
    assert worlds == {"yard", "sparse_map"}
    arms = {c["arm"] for c in expanded}
    assert {"envelope_directional", "envelope_isotropic", "cbf_qp", "ugv_only", "cam_only"} <= arms
    for route_id, route in protocol["routes"].items():
        rep = check_route(route, protocol["calibration"], max_speed_cap_mps=1.5)
        assert rep["ok"], f"{route_id}: {rep['problems']}"


def test_gate3b_catches_short_fault_recovery_window_and_open_fault_zone():
    catalog = json.loads(CATALOG.read_text())
    cal = catalog["calibration"]

    # Late trigger gate on yard_narrow_alley leaves < 1.5*(6.0+2.5)=12.75 m -> must fail Gate 3b.
    late_gate = deepcopy(catalog["routes"]["yard_narrow_alley"])
    late_gate["trigger_gate"]["point"] = [-13.0, -36.0]
    rep_late = check_route(
        late_gate, cal, max_speed_cap_mps=1.5,
        fault={"event": "map_delay", "delay_s": 1.1, "duration_s": 6.0},
        speed_cap_mps=1.5,
    )
    assert not rep_late["gates"]["gate3_observability"]
    assert any("timed fault recovery window too short" in p for p in rep_late["problems"])

    # Open corridor fault zone violates max_fault_window_p50_clearance_m.
    open_route = deepcopy(catalog["routes"]["yard_corridor_cross"])
    open_route.pop("obstacle_start")
    open_route["audit"]["max_fault_window_p50_clearance_m"] = 2.8
    rep_open = check_route(
        open_route, cal, max_speed_cap_mps=1.0,
        fault={"event": "map_delay", "delay_s": 1.1, "duration_s": 6.0},
        speed_cap_mps=1.0,
    )
    assert not rep_open["gates"]["gate3_observability"]
    assert any("fault window median clearance" in p for p in rep_open["problems"])


def test_gate4b_catches_non_encounter_air_swing():
    catalog = json.loads(CATALOG.read_text())
    cal = catalog["calibration"]
    route = deepcopy(catalog["routes"]["yard_corridor_cross"])
    # Move trigger gate far back (y=12) + fast obstacle (1.2 m/s) + slow car (0.6 m/s) -> obstacle clears long before arrival.
    route["trigger_gate"]["point"] = [14.0, 12.0]
    rep = check_route(
        route, cal, max_speed_cap_mps=0.6,
        fault={"event": "moving_obstacle", "speed_mps": 1.2},
        speed_cap_mps=0.6,
    )
    assert not rep["gates"]["gate4_dynamic"]
    assert any("clears corridor before car arrives" in p for p in rep["problems"])


def test_v41_protocol_matrix_and_registered_sample_sizes():
    protocol, digest = config(PROTOCOL.with_name("protocol-v4.1-ral.json"))
    preflight = list(cases(protocol, digest, "preflight"))
    formal = list(cases(protocol, digest, "formal", allow_draft=True))
    assert protocol["status"] == "draft"
    assert {case["seed"] for case in preflight} == set(range(743001, 743025))
    assert {case["seed"] for case in formal} == set(range(743100, 743262))
    assert len(preflight) == len({case["id"] for case in preflight}) == 96
    assert len(formal) == len({case["id"] for case in formal}) == 658
    assert [case["id"] for case in preflight if case.get("repeat_for_reset")] == [protocol["repeat_for_reset"]]
    assert Counter(case["scene"] for case in formal) == {
        "dynamic_obstacle": 170, "narrow_navigation": 60, "map_delay": 108,
        "camera_dropout": 32, "map_dropout": 18, "air_ground_synergy": 40,
        "single_source_overhead": 18, "boundary_phase": 72, "actuation_mismatch": 80,
        "perception_mismatch": 36, "margin_mismatch": 24,
    }
    preflight_scene_routes = {(case["scene"], case["route"]["route_id"]) for case in preflight}
    assert preflight_scene_routes == {(case["scene"], case["route"]["route_id"]) for case in formal}
    assert len(preflight_scene_routes) == 22

    by_pair = {}
    for case in formal:
        row = {**case, "route_id": case["route"]["route_id"], "status": "missing"}
        by_pair.setdefault(case["pair"], {})[case["arm"]] = row
    assert len(by_pair) == 162
    assert len({case["pair"] for case in preflight}) == 24
    analysis = confirmatory_stratified(protocol["analysis_plan"], by_pair, protocol["scoring"])
    expected = {
        "primary_family": {"H1a": 72, "H1b": 48, "H1c_safety": 48, "H1c_liveness": 24, "H1d": 78, "H2": 20},
        "secondary_family": {
            "H3_m10_vs_m20": 8, "H3_m20_vs_m35": 8, "H4": 6, "H5_cbf_qp": 10, "H5_cbf_qp_robust": 6,
            "H6_observe": 10, "H6_no_release": 10, "H6_no_lidar_veto": 10,
        },
    }
    for family, n_tests in (("primary_family", 15), ("secondary_family", 14)):
        tests = analysis[family]["tests"]
        assert len(tests) == analysis[family]["n_tests"] == n_tests
        assert {test["id"]: test["expected_pairs"] for test in tests} == expected[family]
        assert all(test["arms"] in protocol["comparison_pairs"] for test in tests)


def test_v4_ral_protocol_balanced_pools_determinism_and_full_audit():
    from cases import cases as expand_cases, config
    from routes import audit_protocol

    v4_path = Path(__file__).with_name("protocol-v4-ral.json")
    protocol, digest = config(v4_path)

    # Draft protocol still blocks formal expansion without allow_draft=True.
    with pytest.raises(ValueError, match="frozen"):
        list(expand_cases(protocol, digest, "formal"))

    # Preflight and formal offline 6-gate audits both pass 100%.
    pre_audit = audit_protocol(v4_path, phase="preflight")
    assert pre_audit["ok"], json.dumps(pre_audit["failures"], indent=2)
    assert pre_audit["unique_pairs"] == 17
    assert pre_audit["total_episodes"] == 61
    pre_cases = list(expand_cases(protocol, digest, "preflight"))
    assert sum(bool(c.get("repeat_for_reset")) for c in pre_cases) == 1
    formal_audit = audit_protocol(v4_path, phase="formal")
    assert formal_audit["ok"], json.dumps(formal_audit["failures"], indent=2)
    assert formal_audit["unique_pairs"] == 128
    assert formal_audit["total_episodes"] == 462

    # Exact determinism across repeated expansions and byte-for-byte identity across paired arms.
    run1 = list(expand_cases(protocol, digest, "formal", allow_draft=True))
    run2 = list(expand_cases(protocol, digest, "formal", allow_draft=True))
    assert run1 == run2

    by_pair = {}
    for c in run1:
        by_pair.setdefault(c["pair"], []).append(c)
    for pair_id, group in by_pair.items():
        first = group[0]
        for other in group[1:]:
            assert other["route"] == first["route"], f"{pair_id} route drifted across arms"
            assert other["fault"] == first["fault"], f"{pair_id} fault drifted across arms"
            assert other.get("realization") == first.get("realization")

    # Different seeds on the same dynamic route produce genuinely distinct geometries.
    dyn_yard = [
        group[0] for group in by_pair.values()
        if group[0]["scene"] == "dynamic_obstacle" and group[0]["level"] == "in_bound"
        and group[0]["speed"] == "nominal" and group[0]["route"]["route_id"] == "yard_corridor_cross"
    ]
    assert len(dyn_yard) == 5
    assert len({tuple(c["route"]["car"]) for c in dyn_yard}) == 5
    assert len({tuple(c["route"]["obstacle_direction"]) for c in dyn_yard}) == 5
    assert len({c["fault"]["speed_mps"] for c in dyn_yard}) == 5
    assert all(0.38 <= c["fault"]["speed_mps"] <= 0.47 for c in dyn_yard)

    # High live map_delay stays strictly below cam_max_age_s + map_publish_window_s = 1.60s
    # (accounting for ~0.16s nominal cam_age_s) so evaluateBrakingEnvelope engages rather than
    # immediately tripping fail-closed lidar_or_source_status_missing / MAP_STALE.
    assert protocol["scenes"]["map_delay"]["high"]["delay_s"] == 1.25

    # M2.3 E1 boundary_phase and E2 plant_mismatch cells expand cleanly with exact paired parity.
    e1_levels = {c["level"] for c in run1 if c["scene"] == "boundary_phase"}
    assert e1_levels == {"u_030", "u_050", "u_120", "u_180", "u_230"}
    e2_act = [c for c in run1 if c["scene"] == "actuation_mismatch"]
    assert len(e2_act) == 36
    assert all("wheel_mu" in c.get("plant_mismatch", {}) and "cmd_delay_s" in c.get("plant_mismatch", {})
               for c in e2_act)
    e2_perc = [c for c in run1 if c["scene"] == "perception_mismatch"]
    assert len(e2_perc) == 24
    assert all("odom_bias_m" in c.get("plant_mismatch", {}) and "odom_bias_yaw_rad" in c.get("plant_mismatch", {})
               for c in e2_perc)
    e2_margin = [c for c in run1 if c["scene"] == "margin_mismatch"]
    assert {c["arm"] for c in e2_margin} == {
        "envelope_directional_m10", "envelope_directional", "envelope_directional_m35"
    }


def test_yard_occluded_corner_west_gap_is_sealed_without_breaking_asymmetry():
    from routes import clearance_grid

    # No passable path (clearance >= car half-width 0.30 m) may slip north through the
    # west gap between office_w (x=-37.85) and hall_north (x=-33.4) around y=33.0.
    grid, ox, oy, res = clearance_grid("yard", resolution=0.25)
    gy = int(round((33.0 - oy) / res))
    xs = [ox + (gx + 0.5) * res for gx in range(grid.shape[1]) if -38.5 <= ox + (gx + 0.5) * res <= -33.2]
    clearances = [float(grid[gy, int(round((x - ox) / res - 0.5))]) for x in xs]
    assert clearances and max(clearances) < 0.30, f"west gap leaked: max clearance {max(clearances):.2f} m"

    # Full offline route check must still keep Air-Ground vs UGV-only occlusion asymmetry.
    catalog = json.loads(CATALOG.read_text())
    rep = check_route(catalog["routes"]["yard_occluded_corner"], catalog["calibration"])
    assert rep["ok"], rep["problems"]
    assert rep["metrics"]["ugv_blind_hits_occluded_static"] is True
    assert rep["metrics"]["ugv_blind_midpoint_divergence_m"] >= 10.0
