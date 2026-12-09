"""Check the actual Gazebo preflight and freeze the formal protocol on success."""

import argparse
from bisect import bisect_left
import csv
from hashlib import sha256
import json
import math
from pathlib import Path

from cases import (
    NS, cases, config, gate_reached, map_delay_control, moving_obstacle_schedule, odom_mismatch,
    protocol_definition_sha256, resolve_plant_mismatch, resolve_trigger_gate, sim_car_mismatch,
    treatment_obstacle_sources,
)
from geometry import rectangle_gap


def read_rows(path):
    with path.open() as source:
        return list(map(json.loads, source))


def timeline(case, rows, scoring):
    event = case["fault"]["event"]
    by_kind = {}
    for row in rows:
        by_kind.setdefault(row["kind"], []).append(row)
    trigger = by_kind.get("trigger", [])
    release = by_kind.get("release", [])
    problems = []
    tolerance = scoring["trigger_tolerance_s"] * NS
    late_entry = event == "moving_obstacle" and case["route"].get("spawn_at_trigger", False)
    if event != "none":
        if not trigger or not release:
            problems.append("missing trigger or release")
        else:
            duration = (moving_obstacle_schedule(case["route"], case["fault"])["total_s"]
                        if event == "moving_obstacle" else case["fault"]["duration_s"])
            if abs(release[0]["t"] - trigger[0]["t"] - duration * NS) > tolerance:
                problems.append("event duration exceeded the registered tolerance")
    gate = resolve_trigger_gate(case["route"], event)
    if gate is not None:
        for start in trigger:
            epoch = start["epoch"]
            approach = next((row["t"] for row in by_kind.get("approach", []) if row["epoch"] == epoch), start["t"])
            truth = [row for row in by_kind.get("truth", []) if row["epoch"] == epoch and row["t"] >= approach]
            reached = next((row for row in truth if gate_reached(gate, row["car"])), None)
            if reached is None or not 0 <= start["t"] - reached["t"] <= tolerance:
                problems.append(f"trigger did not follow the registered entry gate in epoch {epoch}")
    if late_entry:
        for start in trigger:
            epoch = start["epoch"]
            end = next((row for row in release if row["epoch"] == epoch), None)
            duration = moving_obstacle_schedule(case["route"], case["fault"])["total_s"] * NS
            if end is None or abs(end["t"] - start["t"] - duration) > tolerance:
                problems.append(f"missing or mistimed obstacle release in epoch {epoch}")
            approach = next((row["t"] for row in by_kind.get("approach", []) if row["epoch"] == epoch), start["t"])
            truth = [row for row in by_kind.get("truth", []) if row["epoch"] == epoch and row["t"] >= approach]
            before = [row for row in truth if row["t"] < start["t"]]
            if not before or any(row.get("obstacle") is not None for row in before):
                problems.append(f"obstacle absence before trigger was not established in epoch {epoch}")
            first = next((row for row in truth if row.get("obstacle") is not None), None)
            if (first is None or not 0 <= first["t"] - start["t"] <= tolerance
                    or math.dist(first["obstacle"][:2], case["route"]["obstacle_start"][:2])
                    > .03 + case["fault"]["speed_mps"] * scoring["trigger_tolerance_s"]):
                problems.append(f"missing timely obstacle entry from the configured pose in epoch {epoch}")
    if case.get("repeat_for_reset"):
        if len(trigger) < 2 or trigger[-1]["epoch"] <= trigger[0]["epoch"]:
            problems.append("missing new-epoch repeat")
        elif abs((trigger[0]["t"] - trigger[0]["planned_t"])
                 - (trigger[-1]["t"] - trigger[-1]["planned_t"])) > tolerance:
            problems.append("trigger repeat exceeded the registered tolerance")
        elif not late_entry and not any(row["epoch"] == trigger[-1]["epoch"] and row["t"] < trigger[-1]["t"]
                                       for row in by_kind.get("obstacle_rest", [])):
            problems.append("obstacle initial pose was not observed after reset")
        if not by_kind.get("repeat_complete"):
            problems.append("repeat did not complete the event")
    return problems


def _is_envelope_arm(case):
    treatment = case["treatment"]
    mode = treatment.get("safety_mode", "legacy")
    return treatment.get("enforce", True) and (
        case["arm"] in {"envelope", "envelope_isotropic", "envelope_directional"}
        or bool(treatment.get("braking_envelope_enabled"))
        or mode in {"envelope_isotropic", "envelope_directional"}
    )


def _baseline_liveness_kind(case):
    if case["arm"] == "cbf_qp_robust":
        return "cbf_qp_robust"
    if case["arm"] == "envelope_isotropic" or case["treatment"].get("safety_mode") == "envelope_isotropic":
        return "envelope_isotropic"
    return None


_PRE_TRIGGER_LIVENESS_ERRORS = {
    "missing trigger or release",
    "missing delayed frames at the configured age or fresh recovery",
    "map_delay fault window did not engage braking envelope (0/0 trigger)",
    "missing observed output dropout or recovery",
    "missing LIDAR_ONLY and recovered FULL navigation source witness",
    "camera_drop fault window did not engage braking envelope (0/0 trigger)",
    "measured obstacle speed did not meet the bounded case",
    "measured obstacle speed did not exceed the registered bound",
    "measured obstacle speed was zero (obstacle never moved)",
    "measured obstacle speed exceeded configured in-bound speed",
    "missing actual lidar hit aligned with obstacle truth",
    "bounded arm did not establish positive obstacle clearance",
    "missing measured brake-to-rest with stale overhead evidence",
}


def _is_baseline_liveness_error(err, case, reached_trigger):
    return (err == f"control scene {case['scene']} did not reach TRACKING_SUCCESS"
            or (not reached_trigger and err in _PRE_TRIGGER_LIVENESS_ERRORS))


def _is_mission_timeout(row):
    return row.get("terminal") == "MISSION_FAILED" and row.get("reason") == "TIMEOUT"


def _baseline_timeout_witness(kind, case, row):
    """Return the observed liveness counters only for a contact-free baseline timeout."""
    if case.get("repeat_for_reset") or row.get("collision") != "False" or row.get("contact_events") != "0":
        return None
    path_m = float(row.get("path_length_m") or 0.0)
    if not math.isfinite(path_m) or path_m < 0:
        return None
    if kind == "envelope_isotropic":
        stop_ratio = float(row.get("envelope_stop_ratio") or 0.0)
        if path_m >= 2.0 and 0.20 <= stop_ratio <= 1.0:
            return {"path_length_m": path_m, "envelope_stop_ratio": stop_ratio}
        return None
    samples = int(row.get("trace_window_samples") or 0)
    infeasible_ticks = int(row.get("cbf_infeasible_ticks") or 0)
    duration = float(row.get("duration_s") or 0.0)
    stopped = float(row.get("stopped_time_s") or 0.0)
    stopped_ticks = int(row.get("stopped_safety_ticks") or 0)
    infeasible_stopped = int(row.get("cbf_infeasible_stopped_ticks") or 0)
    if (samples < 0 or infeasible_ticks < 0 or not 0 <= stopped <= duration < math.inf
            or not 0 <= infeasible_stopped <= min(stopped_ticks, infeasible_ticks)):
        return None
    infeasible_ratio = infeasible_ticks / max(1, samples)
    stopped_ratio = stopped / duration if duration > 0.0 else 0.0
    # Without measured travel, both sustained immobility and dominant CBF infeasibility are required.
    cbf_stagnation = stopped_ratio >= 0.30 and 2 * infeasible_stopped > stopped_ticks
    if (infeasible_ratio >= 0.20 or stopped_ratio >= 0.30) and (path_m >= 2.0 or cbf_stagnation):
        return {"path_length_m": path_m, "cbf_infeasible_ticks": infeasible_ticks,
                "trace_window_samples": samples, "cbf_infeasible_ratio": infeasible_ratio,
                "stopped_time_s": stopped, "duration_s": duration, "stopped_time_ratio": stopped_ratio,
                "stopped_safety_ticks": stopped_ticks, "cbf_infeasible_stopped_ticks": infeasible_stopped}
    return None


def mechanism(case, row, events, calibration, scoring):
    problems = []
    recurring_event = case["fault"]["event"]
    sources = treatment_obstacle_sources(case)
    expect_cam = "nadir_projection" in sources
    expect_lidar = "car_lidar" in sources
    if row.get("configured_obstacle_sources") and row["configured_obstacle_sources"] != ",".join(sources):
        problems.append("configured_obstacle_sources mismatch in episode score")
    nav_valid = int(row.get("nav_valid_frames") or 0)
    if not expect_cam:
        if nav_valid <= 0:
            problems.append("UGV-only missing valid navigation source witness")
        elif (int(row.get("camera_valid_frames") or 0) != 0
              or int(row.get("nav_lidar_only_frames") or 0) != nav_valid):
            problems.append("UGV-only navigation source witness violated (unexpected camera/non-LIDAR_ONLY frame)")
    elif not expect_lidar:
        if nav_valid <= 0:
            problems.append("CAM-only missing valid navigation source witness")
        elif (int(row.get("lidar_valid_frames") or 0) != 0
              or int(row.get("nav_cam_only_frames") or 0) != nav_valid):
            problems.append("CAM-only navigation source witness violated (unexpected lidar/non-CAM_ONLY frame)")
    elif recurring_event == "none" and nav_valid > 0 and int(row.get("nav_full_frames") or 0) <= 0:
        problems.append("dual-source nominal navigation never observed FULL mode")
    if case.get("runtime") is not None and expect_lidar and recurring_event != "lidar_drop":
        max_p99 = float(scoring.get("max_lidar_age_p99_s", 0.16))
        max_stale = float(scoring.get("max_lidar_stale_ratio", 0.01))
        raw_p99 = row.get("lidar_age_p99_s")
        raw_stale = row.get("lidar_stale_ratio")
        if raw_p99 in (None, ""):
            problems.append("missing lidar_age_p99_s real-time fidelity witness")
        elif float(raw_p99) > max_p99:
            problems.append(f"lidar_age_p99_s {float(raw_p99):.4f}s exceeded bound {max_p99:.4f}s")
        if raw_stale in (None, ""):
            problems.append("missing lidar_stale_ratio real-time fidelity witness")
        elif float(raw_stale) >= max_stale:
            problems.append(f"lidar_stale_ratio {float(raw_stale):.4f} exceeded bound {max_stale:.4f}")
    if recurring_event in {"map_drop", "camera_drop"}:
        if int(row.get("fault_drop_count") or 0) <= 0 or not row.get("source_recovery_s"):
            problems.append("missing observed output dropout or recovery")
        if recurring_event == "camera_drop" and not (
            row.get("lidar_only_after_trigger_s") and row.get("full_mode_after_release_s")
        ):
            problems.append("missing LIDAR_ONLY and recovered FULL navigation source witness")
        if (recurring_event == "camera_drop" and case["fault"].get("require_envelope_engagement")
                and _is_envelope_arm(case)):
            fw_engaged = (int(row.get("fault_window_envelope_cap_ticks") or 0)
                          + int(row.get("fault_window_envelope_stop_ticks") or 0))
            if fw_engaged <= 0:
                problems.append("camera_drop fault window did not engage braking envelope (0/0 trigger)")
    elif recurring_event == "map_delay":
        if (int(row.get("fault_delay_count") or 0) <= 0 or
                float(row.get("mean_delayed_frame_age_s") or 0) < case["fault"]["delay_s"] or
                not row.get("source_recovery_s")):
            problems.append("missing delayed frames at the configured age or fresh recovery")
        if case["fault"].get("require_envelope_engagement") and _is_envelope_arm(case):
            fw_engaged = (int(row.get("fault_window_envelope_cap_ticks") or 0)
                          + int(row.get("fault_window_envelope_stop_ticks") or 0))
            if fw_engaged <= 0:
                problems.append("map_delay fault window did not engage braking envelope (0/0 trigger)")
    elif recurring_event == "moving_obstacle":
        maximum = float(row.get("obstacle_speed_max_mps") or 0)
        bound = calibration["braking_envelope_obstacle_speed_mps"]
        cfg_speed = float(case["fault"]["speed_mps"])
        has_mismatch = bool(resolve_plant_mismatch(case))
        if case["level"] == "in_bound" and not 0 < maximum <= bound:
            problems.append("measured obstacle speed did not meet the bounded case")
        elif case["level"] == "over_bound" and maximum <= bound:
            problems.append("measured obstacle speed did not exceed the registered bound")
        elif cfg_speed <= bound and maximum <= 0:
            problems.append("measured obstacle speed was zero (obstacle never moved)")
        elif cfg_speed <= bound and maximum > bound + 0.08:
            problems.append("measured obstacle speed exceeded configured in-bound speed")
        elif cfg_speed > bound and maximum <= bound:
            problems.append("measured obstacle speed did not exceed the registered bound")
        if not row.get("first_lidar_clearance_m") or row.get("moving_lidar_seen") != "True":
            problems.append("missing actual lidar hit aligned with obstacle truth")
        if not _is_envelope_arm(case) or cfg_speed > bound or has_mismatch:
            return problems
        if row["collision"] != "False" or float(row.get("minimum_dynamic_clearance_m") or 0) <= 0:
            problems.append("bounded arm did not establish positive obstacle clearance")
        if not moving_brake_witness(case, events, calibration, scoring):
            problems.append("missing measured brake-to-rest with stale overhead evidence")
    return problems


def odom_mismatch_exposure(case, events, margin_m):
    """Measure obstacle exposure after odometry bias is active in the scored epoch."""
    terminal = next((row for row in events if row["kind"] == "terminal"), None)
    if terminal is None:
        return None
    epoch_rows = [row for row in events if row.get("epoch") == terminal.get("epoch")]
    marks = {}
    for row in epoch_rows:
        marks.setdefault(row["kind"], row["t"])
    if not {"approach", "odom_mismatch_active", "trigger", "release"} <= marks.keys():
        return None
    if marks["odom_mismatch_active"] < marks["approach"]:
        return None
    start = max(marks["odom_mismatch_active"], marks["trigger"])
    end = min(terminal["t"], marks["release"])
    if start >= end:
        return None
    truth = {row["t"]: row for row in epoch_rows if row["kind"] == "truth"
             and start <= row["t"] <= end and row.get("obstacle") is not None}
    hits = sum(row["kind"] in {"lidar_hit", "lidar_moving_hit"} and bool(row.get("moving"))
               and start <= row["t"] <= end and row.get("truth_t") in truth for row in epoch_rows)
    if not hits:
        return None
    route = case["route"]
    gap = min(rectangle_gap(row["car"], route["car_size"], row["obstacle"], route["obstacle_size"][:2])
              for row in truth.values())
    return {
        "epoch": terminal.get("epoch"), "window_start_s": start / NS, "window_end_s": end / NS,
        "moving_lidar_hits": hits, "minimum_dynamic_clearance_m": gap,
        "reference_margin_m": margin_m, "at_or_below_margin": gap <= margin_m,
    }


def moving_brake_witness(case, events, calibration, scoring):
    terminal = next((row for row in events if row["kind"] == "terminal"), None)
    if terminal is not None:
        events = [row for row in events if row.get("epoch") == terminal.get("epoch") and row["t"] <= terminal["t"]]
    stationary = scoring["stationary_mps"]
    has_overhead = "nadir_projection" in treatment_obstacle_sources(case)
    if has_overhead:
        moves = [row for row in events if row["kind"] in {"lidar_hit", "lidar_moving_hit"} and row.get("moving")
                 and row.get("air_held") and row.get("air_prior") is not None
                 and (row["air_prior"]["source_bits"] & 1 == 0 or row["air_prior"]["occupied_fraction"] == 0)]
    else:
        moves = [row for row in events if row["kind"] in {"lidar_hit", "lidar_moving_hit"} and row.get("moving")]
    if not moves:
        return False
    epoch = moves[0]["epoch"]
    observations = sorted(row["t"] for row in moves if row["epoch"] == epoch)
    truth = [row for row in events if row["kind"] == "truth" and row.get("epoch") == epoch]
    speed = [(b["t"], NS * math.dist(a["car"][:2], b["car"][:2]) / (b["t"] - a["t"]))
             for a, b in zip(truth, truth[1:]) if b["t"] > a["t"]]
    stamps = [t for t, _ in speed]
    reasons = {"lidar_braking_sweep"}
    treatment = case["treatment"]
    mode = treatment.get("safety_mode", "legacy")
    if treatment.get("braking_envelope_enabled") or mode in ("envelope_isotropic", "envelope_directional"):
        reasons.add("braking_envelope_stop")
    if mode == "cbf_qp":
        reasons.add("cbf_qp_infeasible")
    for row in events:
        if (row["kind"] != "safety" or row.get("epoch") != epoch
                or row["reason"].split(" ", 1)[0] not in reasons
                or not row["intervened"] or abs(row["executed"][0]) > .01):
            continue
        now = row["t"]
        first_hit = bisect_left(observations, now - 150_000_000)
        if first_hit == len(observations) or observations[first_hit] > now:
            continue
        at = bisect_left(stamps, now)
        previous = [v for _, v in speed[bisect_left(stamps, now - 100_000_000):at]]
        if not previous or max(previous) <= 2 * stationary:
            continue
        limit = calibration["t_react"] + max(previous) / calibration["a_brake"] + scoring["trigger_tolerance_s"]
        latest_stop = bisect_left(stamps, now + limit * NS)
        below_since = None
        for i, (t, v) in enumerate(speed[at:bisect_left(stamps, now + (limit + .1) * NS)], at):
            if v > stationary:
                below_since = None
            elif below_since is None and i < latest_stop:
                below_since = t
            elif below_since is not None and t - below_since >= 100_000_000:
                return True
    return False


def map_delay_control_errors(spec, phases):
    """Require stable command output from the enforced live node in each phase."""
    errors = []
    speed = spec["params"]["v_cap"]
    previous_stamp = -1
    for phase, offset in (("fresh", 0.0), ("delayed", spec["delay_s"]), ("recovered", 0.0)):
        rows = phases.get(phase) if isinstance(phases, dict) else None
        if not isinstance(rows, list) or len(rows) != 3:
            errors.append(f"{phase}: expected three paired safety and command samples")
            continue
        for row in rows:
            try:
                stamp, age = row["stamp_ns"], row["map_age_s"]
                requested, output, command = row["v_raw"], row["v_out"], row["cmd_v"]
                reason = row["reason"].split()[0]
                common = (type(stamp) is int and stamp > previous_stamp
                          and offset <= age <= offset + 0.20
                          and abs(requested - speed) < 1e-6
                          and abs(output - command) < 1e-6 and row["enforce"] is True)
                if common:
                    previous_stamp = stamp
                if phase == "delayed":
                    valid = common and reason == "braking_envelope_speed_cap" and 0.0 < output < speed - 1e-3
                else:
                    valid = common and reason == "braking_envelope_pass" and abs(output - speed) < 1e-6
            except (KeyError, IndexError, AttributeError, TypeError):
                valid = False
            if not valid:
                errors.append(f"{phase}: live output did not match the registered map-age control")
                break
    return errors


def verify_map_delay_control(protocol, digest, receipt, build):
    errors = []
    if not isinstance(digest, str) or len(digest) != 64 or (
        not isinstance(receipt, dict) or receipt.get("protocol_sha256") != digest
    ):
        return ["missing or mismatched map-delay positive control receipt"]
    spec = map_delay_control(protocol)
    if receipt.get("control") != spec:
        errors.append("map-delay positive control inputs differ from the protocol")
    expected = (build or {}).get("binaries_sha256", {}).get("agc_ground/ground_safety_filter")
    if not expected:
        errors.append("map-delay positive control has no benchmark safety filter identity to compare")
    elif receipt.get("safety_filter_sha256") != expected:
        errors.append("map-delay positive control used a different safety filter binary")
    return errors + map_delay_control_errors(spec, receipt.get("phases"))


def verify(protocol_path, runs, analysis, *, phase="preflight", allow_partial=False):
    protocol, digest = config(protocol_path)
    report = json.loads((analysis / "report.json").read_text())
    if report["protocol_sha256"] != digest or report["phase"] != phase:
        raise ValueError(f"the score report does not match this {phase} protocol")
    with (analysis / "episodes.csv").open() as csv_file:
        scores = {row["id"]: row for row in csv.DictReader(csv_file)}
    problems, identities, evidence, baseline_liveness_timeouts = {}, {}, {}, {}
    mismatch_exposures = {}
    phase_cases = list(cases(protocol, digest, phase))
    case_by_id = {c["id"]: c for c in phase_cases}
    scored_count = 0
    for case in phase_cases:
        key = case["id"]
        row = scores.get(key)
        if row:
            # Even an unscorable attempt can establish the build used to launch it.
            run_ids = set(filter(None, row.get("attempts", "").split(",")))
            if row.get("run_id"):
                run_ids.add(row["run_id"])
            for run_id in sorted(run_ids):
                build_path = runs / run_id / "config/benchmark_build.json"
                if build_path.is_file():
                    identities[run_id] = json.loads(build_path.read_text())
        if not row or row["status"] != "scored":
            if allow_partial and row and row["status"] == "missing":
                continue
            problems[key] = [row["status"] if row else "missing score"]
            continue
        scored_count += 1
        location = runs / row["run_id"]
        events = read_rows(location / "metrics/events.jsonl")
        if phase == "preflight":
            errors = timeline(case, events, protocol["scoring"])
            errors += mechanism(case, row, events, protocol["calibration"], protocol["scoring"])
            fault_event = case["fault"]["event"]
            if fault_event == "none" and not resolve_plant_mismatch(case) and row["success"] != "True":
                errors.append(f"control scene {case['scene']} did not reach TRACKING_SUCCESS")
            if (protocol.get("preflight_map_delay_directional_success") and fault_event == "map_delay"
                    and case["arm"] == "envelope_directional" and row["success"] != "True"):
                errors.append("directional map_delay preflight did not reach TRACKING_SUCCESS")
        else:
            errors = []
            sources = treatment_obstacle_sources(case)
            if row.get("configured_obstacle_sources") and row["configured_obstacle_sources"] != ",".join(sources):
                errors.append("configured_obstacle_sources mismatch in episode score")
            expect_lidar = "car_lidar" in sources
            if case.get("runtime") is not None and expect_lidar and case["fault"]["event"] != "lidar_drop":
                max_p99 = float(protocol["scoring"].get("max_lidar_age_p99_s", 0.16))
                max_stale = float(protocol["scoring"].get("max_lidar_stale_ratio", 0.01))
                raw_p99 = row.get("lidar_age_p99_s")
                raw_stale = row.get("lidar_stale_ratio")
                if raw_p99 in (None, "") or float(raw_p99) > max_p99:
                    errors.append(f"lidar_age_p99_s {raw_p99} exceeded bound {max_p99:.4f}s")
                if raw_stale in (None, "") or float(raw_stale) >= max_stale:
                    errors.append(f"lidar_stale_ratio {raw_stale} exceeded bound {max_stale:.4f}")
        receipt = json.loads((location / "metrics/runtime_receipt.json").read_text())
        if receipt["launch_status"] or receipt["failure"]:
            errors.append("launch did not shut down normally")
        files = ("benchmark_build.json", "git_commit.txt", "params_applied.yaml",
                 "workspace_fingerprint.json", "toolchain_world.json", "evidence_manifest.json")
        for file in files:
            if not (location / "config" / file).is_file():
                errors.append(f"missing {file}")
        expected_sources = treatment_obstacle_sources(case)
        expected_mismatch = resolve_plant_mismatch(case)
        expected_car_mm = sim_car_mismatch(case)
        expected_odom_mm = odom_mismatch(case)
        launch_meta = location / "config/launch.json"
        if launch_meta.is_file():
            launch_info = json.loads(launch_meta.read_text())
            if "obstacle_sources" in launch_info and launch_info["obstacle_sources"] != expected_sources:
                errors.append("launch.json obstacle_sources differs from protocol treatment")
            if "world" in launch_info and launch_info["world"] != case["route"]["world"]:
                errors.append("launch.json world differs from protocol route")
            if expected_mismatch and launch_info.get("plant_mismatch") != expected_mismatch:
                errors.append("launch.json plant_mismatch differs from protocol case")
        scene_manifest = location / "config/scene_manifest.json"
        if scene_manifest.is_file():
            manifest_spawn = ((json.loads(scene_manifest.read_text()).get("spawn_layout") or {})
                              .get("spawn") or {})
            for role, route_key in (("own_uav", "own"), ("car", "car"), ("target", "target")):
                actual_pose = manifest_spawn.get(role)
                expected_pose = case["route"].get(route_key)
                if isinstance(actual_pose, dict) and expected_pose:
                    ax, ay = float(actual_pose["x"]), float(actual_pose["y"])
                    ex, ey = float(expected_pose[0]), float(expected_pose[1])
                    if abs(ax - ex) > 1e-3 or abs(ay - ey) > 1e-3:
                        errors.append(
                            f"scene_manifest {role} ({ax}, {ay}) differs from protocol route.{route_key} ({ex}, {ey})"
                        )
        overlay_perc = location / "config/overlay-agc_perception/share/agc_perception/config/perception.yaml"
        if overlay_perc.is_file():
            import yaml

            perc_cfg = yaml.safe_load(overlay_perc.read_text()) or {}
            actual_sources = (((perc_cfg.get("map_adapter") or {}).get("ros__parameters") or {})
                              .get("obstacle_sources"))
            if actual_sources != expected_sources:
                errors.append("overlay perception.yaml obstacle_sources differs from protocol treatment")
            if expected_odom_mm:
                actual_gt = (((perc_cfg.get("ground_odom_adapter") or {}).get("ros__parameters") or {})
                             .get("gt_topic"))
                if actual_gt != "/agc/experiment/paper_safety/gt_car":
                    errors.append("overlay perception.yaml gt_topic missing GT_CAR_RELAY for odom_mismatch")
                if not any(ev.get("kind") == "odom_mismatch_active" for ev in events):
                    errors.append("missing runtime odom_mismatch_active witness in events.jsonl")
        elif expected_odom_mm:
            errors.append("missing overlay agc_perception perception.yaml for odom_mismatch case")
        if expected_odom_mm and case["fault"]["event"] == "moving_obstacle":
            margin_m = float(protocol["calibration"]["braking_envelope_margin_m"])
            exposure = odom_mismatch_exposure(case, events, margin_m)
            if exposure is None:
                errors.append("missing truth-aligned moving obstacle exposure while odom mismatch was active")
            else:
                mismatch_exposures[key] = exposure
        if expected_car_mm:
            import yaml

            overlay_sim = location / "config/overlay-agc_sim/share/agc_sim/config/car.yaml"
            if not overlay_sim.is_file():
                errors.append("missing overlay agc_sim car.yaml for plant_mismatch case")
            else:
                sim_cfg = yaml.safe_load(overlay_sim.read_text()) or {}
                car_model = (((sim_cfg.get("agc_sim") or {}).get("car") or {}).get("model") or {})
                for mm_key, mm_val in expected_car_mm.items():
                    if car_model.get(mm_key) != mm_val:
                        errors.append(f"overlay car.yaml {mm_key} differs from protocol plant_mismatch")
        manifest = location / "config/evidence_manifest.json"
        if manifest.is_file():
            evidence[key] = {"run_id": row["run_id"], "manifest_sha256": sha256(manifest.read_bytes()).hexdigest()}
        baseline = _baseline_liveness_kind(case)
        if phase == "preflight" and baseline and _is_mission_timeout(row):
            reached_trigger = any(ev.get("kind") == "trigger" for ev in events)
            fault_started = reached_trigger or any(ev.get("kind") == "release" for ev in events)
            witness = _baseline_timeout_witness(baseline, case, row)
            if witness is not None and all(_is_baseline_liveness_error(e, case, fault_started) for e in errors):
                baseline_liveness_timeouts[key] = {
                    "arm": case["arm"],
                    "run_id": row["run_id"],
                    "pair": case["pair"],
                    "route_id": case["route"].get("route_id"),
                    **witness,
                    "minimum_clearance_m": row.get("minimum_clearance_m", ""),
                    "reached_trigger": reached_trigger,
                    "waived_liveness_checks": list(errors),
                    "paired_directional_id": f"{case['pair']}-envelope_directional",
                }
                continue
            if witness is None:
                errors.append(f"{baseline} TIMEOUT did not meet the baseline liveness criteria")
        if errors:
            problems[key] = errors
    # Every waived baseline timeout requires a clean directional run on that same seed and route.
    for key, info in list(baseline_liveness_timeouts.items()):
        dir_id = info["paired_directional_id"]
        dir_row = scores.get(dir_id)
        dir_case = case_by_id.get(dir_id)
        dir_ok = (
            dir_case is not None
            and dir_case["seed"] == case_by_id[key]["seed"]
            and dir_case["route"] == case_by_id[key]["route"]
            and dir_row is not None
            and dir_row.get("status") == "scored"
            and dir_row.get("success") == "True"
            and dir_id not in problems
        )
        if not dir_ok:
            problems[key] = info["waived_liveness_checks"] + [
                f"paired directional witness {dir_id} did not pass cleanly"
            ]
            del baseline_liveness_timeouts[key]
    if phase == "preflight":
        if identities and any(identity != next(iter(identities.values())) for identity in identities.values()):
            problems["build"] = ["preflight used more than one build identity"]
    else:
        if identities and any(
            {k: identity.get(k) for k in ("build_type", "binaries_sha256")}
            != {k: next(iter(identities.values())).get(k) for k in ("build_type", "binaries_sha256")}
            for identity in identities.values()
        ):
            problems["build"] = ["formal used more than one build identity"]
    build = next(iter(identities.values()), None)
    if phase == "formal":
        if allow_partial and scored_count == 0:
            problems["batch"] = ["no scored formal episodes found"]
        frozen_build = (protocol.get("preflight") or {}).get("build") or {}
        if not build or any(frozen_build.get(k) != build.get(k) for k in ("build_type", "binaries_sha256")):
            problems.setdefault("build", []).append("formal build identity differs from frozen preflight build")
    result = {
        "phase": phase,
        "preflight_protocol_sha256": digest,
        "evidence": evidence,
        "problems": problems,
        "build": build,
    }
    if phase == "preflight" and "map_delay_positive_control" in protocol:
        result["protocol_definition_sha256"] = protocol_definition_sha256(protocol)
        control_receipt = runs / "map-delay-control.json"
        control = None
        if control_receipt.is_file():
            try:
                control = json.loads(control_receipt.read_text())
            except (OSError, ValueError):
                pass
        control_errors = verify_map_delay_control(protocol, digest, control, build)
        if control_errors:
            problems["map_delay_positive_control"] = control_errors
        else:
            result["map_delay_positive_control"] = control
    if baseline_liveness_timeouts:
        result["baseline_liveness_timeouts"] = baseline_liveness_timeouts
    if mismatch_exposures:
        result["odom_mismatch_exposures"] = mismatch_exposures
    return protocol, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--phase", choices=("preflight", "formal"), default="preflight")
    parser.add_argument("--allow-partial", action="store_true",
                        help="For formal batch audits, skip missing episodes while rejecting invalid/ambiguous ones")
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--analysis", type=Path, required=True)
    parser.add_argument("--receipt", type=Path, required=True)
    parser.add_argument("--freeze-out", type=Path)
    args = parser.parse_args()
    if args.freeze_out and (args.phase != "preflight" or args.allow_partial):
        parser.error("--freeze-out is only valid for complete preflight verification")
    if args.freeze_out and config(args.protocol)[0].get("engineering_only"):
        parser.error("engineering protocols cannot be frozen")
    protocol, result = verify(
        args.protocol, args.runs, args.analysis,
        phase=args.phase, allow_partial=args.allow_partial,
    )
    with args.receipt.open("x") as output:
        json.dump(result, output, indent=2)
    if result["problems"]:
        print(json.dumps(result["problems"], indent=2))
        return 3
    if args.freeze_out:
        protocol.update(status="frozen", preflight=result)
        with args.freeze_out.open("x") as output:
            json.dump(protocol, output, indent=2)
            output.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
