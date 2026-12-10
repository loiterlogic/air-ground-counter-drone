"""Score recorded Gazebo evidence and write paired benchmark results."""

import argparse
import csv
import gzip
import json
import math
from pathlib import Path
import zlib

import numpy as np
from scipy.stats import binomtest, rankdata

from cases import (
    MAIN_ARMS, NS, cases, config, gate_reached, moving_obstacle_schedule,
    resolve_cell_arms, resolve_plant_mismatch, resolve_trigger_gate,
    treatment_obstacle_sources, treatment_safety_params,
)
from geometry import minimum_static_gap, rectangle_gap, static_geometry


BINARY_METRICS = ("success", "collision", "margin_violation", "active_collision")
CONTINUOUS_METRICS = (
    "minimum_clearance_m", "minimum_dynamic_clearance_m", "minimum_active_dynamic_clearance_m",
    "restricted_time_s", "stopped_time_s", "mean_cruise_speed_mps", "path_length_m",
    "smoothness_rad_per_m", "detour_ratio", "fault_window_mean_speed_mps", "fault_window_intervened_ratio",
)
PAIR_METRICS = (
    "collision", "success", "minimum_clearance_m", "minimum_dynamic_clearance_m", "restricted_time_s",
    "stopped_time_s", "mean_cruise_speed_mps", "path_length_m", "smoothness_rad_per_m", "detour_ratio",
    "envelope_speed_cap_ratio", "fault_window_intervened_ratio", "interventions",
    "active_collision", "margin_violation", "minimum_active_dynamic_clearance_m", "fault_window_mean_speed_mps",
)
CELL_FIELDS = ("scene", "level", "speed")
PAIR_FIELDS = ("pair", *CELL_FIELDS, "seed", "route_id", "world")


def obstacle_contact(pair):
    car = ["agc_car" in side and "base_collision" in side for side in pair]
    return (sum(car) == 1 and all(pair)
            and not any("ground_plane" in side or "agc_car" in side
                        for side, is_car in zip(pair, car) if not is_car))


def separated_events(times, interval):
    return sum(index == 0 or t - times[index - 1] > interval for index, t in enumerate(times))


def episode(case, rows, scoring, calibration=None):
    """An epoch supplies one terminal outcome and independently sampled truth."""
    grouped = {}
    for row in rows:
        grouped.setdefault(row["kind"], []).append(row)
    first_terminal = grouped["terminal"][0]
    scoring_epoch = first_terminal.get("epoch")
    grouped = {kind: [row for row in group if row.get("epoch") == scoring_epoch]
               for kind, group in grouped.items()}
    approach = next(iter(grouped.get("approach", ())), None)
    first_ack = next((row for row in grouped.get("start_receipt", ()) if row["ok"]), None)
    start, end = (approach or first_ack)["t"], first_terminal["t"]
    terminal = grouped["terminal"][0]["state"]
    reason = grouped["terminal"][0]["reason"]
    if end <= start or terminal in {"INFRA_FAILURE", "ABORTED"}:
        raise ValueError(f"invalid terminal window: {terminal}/{reason}")
    truth = [row for row in grouped["truth"] if start <= row["t"] <= end]
    stamps = np.array([start, *(row["t"] for row in truth), end])
    if len(truth) < 2 or np.any(np.diff(stamps) < 0):
        raise ValueError("truth samples missing or out of order")
    if np.diff(stamps).max() > scoring["max_truth_gap_s"] * NS:
        raise ValueError("ground truth coverage gap")
    if not grouped["end_receipt"][0]["contact_ok"]:
        raise ValueError("contact source was unavailable")
    route = case["route"]
    trigger = next(iter(grouped.get("trigger", ())), None)
    gate = resolve_trigger_gate(route, case["fault"]["event"])
    missed_gate = gate is not None and trigger is None
    if case["fault"]["event"] != "none" and approach is not None:
        if not missed_gate and (trigger is None
                                or abs(trigger["t"] - trigger["planned_t"]) > scoring["trigger_tolerance_s"] * NS):
            raise ValueError("trigger exceeded the simulation-time tolerance")

    contact_times = sorted(row["t"] for row in grouped.get("contact", ())
                           if start <= row["t"] <= end and any(map(obstacle_contact, row["pairs"])))
    poses = np.array([row["car"] for row in truth])
    truth_dt_ns = np.diff(stamps[1:-1])
    dt = truth_dt_ns / NS
    if np.any(dt <= 0):
        raise ValueError("truth sample times are not strictly increasing")
    ds = np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1)
    yaw_step = np.abs((np.diff(poses[:, 2]) + math.pi) % (2 * math.pi) - math.pi)
    distance = float(ds.sum())
    car_speeds = ds / dt
    moving = car_speeds > scoring["stationary_mps"]
    truth_stamps = stamps[1:-1]
    speed_by_t = {int(truth_stamps[0]): float(car_speeds[0])}
    for idx in range(len(car_speeds)):
        speed_by_t[int(truth_stamps[idx + 1])] = float(car_speeds[idx])
    active_contact_times = [
        ct for ct in contact_times
        if any(
            abs(int(t) - ct) <= 150_000_000 and speed_by_t.get(int(t), 0.0) > scoring["stationary_mps"]
            for t in truth_stamps
        )
    ]
    success = terminal == "TRACKING_SUCCESS"
    dynamic = case["fault"]["event"] == "moving_obstacle"
    obstacle_truth = [row for row in truth if row.get("obstacle") is not None]
    if missed_gate:
        if (dynamic and obstacle_truth) or any(gate_reached(gate, row["car"]) for row in truth):
            raise ValueError("untriggered episode reached the entry gate or observed the obstacle")
    elif dynamic and route.get("spawn_at_trigger"):
        if not obstacle_truth or any(row.get("obstacle") is None for row in truth[-len(obstacle_truth):]):
            raise ValueError("missing dynamic obstacle pose after entry")
    elif dynamic and len(obstacle_truth) != len(truth):
        raise ValueError("missing dynamic obstacle pose inside the scoring window")
    obstacle_stamps = np.array([row["t"] for row in obstacle_truth])
    gap = [rectangle_gap(row["car"], route["car_size"], row["obstacle"], route["obstacle_size"][:2])
           for row in obstacle_truth]
    active_gap = [g for row, g in zip(obstacle_truth, gap)
                  if speed_by_t.get(int(row["t"]), 0.0) > scoring["stationary_mps"]]
    active_dynamic_gap = min(active_gap, default=None)
    obstacle_dt = np.diff(obstacle_stamps) / NS
    speed_slice = slice(None)
    if dynamic and trigger is not None:
        schedule = moving_obstacle_schedule(route, case["fault"])
        if schedule["mode"] == "lunge":
            lunge_end = trigger["t"] + round((schedule["lunge_s"] + 0.05) * NS)
            lunge_count = sum(row["t"] <= lunge_end for row in obstacle_truth)
            if lunge_count >= 2:
                speed_slice = slice(0, lunge_count)
    sliced_stamps = obstacle_stamps[speed_slice]
    sliced_gap = gap[speed_slice]
    sliced_dt = np.diff(sliced_stamps) / NS
    relative_intrusion = (max(0.0, float((-np.diff(sliced_gap) / sliced_dt).max()))
                          if len(sliced_gap) > 1 else None)
    obstacle_speed = None
    if len(sliced_gap) > 1:
        positions = np.array([row["obstacle"][:2] for row in obstacle_truth[speed_slice]])
        obstacle_speed = float((np.linalg.norm(np.diff(positions, axis=0), axis=1) / sliced_dt).max())
    statuses = [row for row in grouped.get("safety", ()) if start <= row["t"] <= end]
    if not statuses or any(row["enforce"] != case["treatment"]["enforce"] for row in statuses):
        raise ValueError("effective safety enforcement is unverified")
    if not grouped["end_receipt"][0]["trace_ok"]:
        raise ValueError("safety trace was unavailable")
    stopped_safety = []
    if approach is not None and case["arm"] == "cbf_qp_robust":
        # Attribute a status to the truth interval measuring the car at that tick.
        for row in statuses:
            if truth_stamps[0] < row["t"] <= truth_stamps[-1]:
                interval = np.searchsorted(truth_stamps[1:], row["t"])
                if not moving[interval]:
                    stopped_safety.append(row)
    interventions = sum(row["intervened"] and (index == 0 or not statuses[index - 1]["intervened"])
                        for index, row in enumerate(statuses))
    observed = grouped.get("lidar_hit", ())
    first_hit = next((item for item in observed if start <= item["t"] <= end), None)
    first_lidar_clearance = (float(np.interp(first_hit["t"], obstacle_stamps, gap))
                             if first_hit is not None and gap else None)
    static_gap = minimum_static_gap(poses, route["car_size"], static_geometry(route["world"]))
    dynamic_gap = min(gap, default=None)
    all_gaps = [value for value in (static_gap, dynamic_gap) if value is not None]
    source_receipt = fault_receipt(case, grouped)
    nav_witness = source_witness(case, grouped)
    envelope_stop_ticks = sum(row.get("reason") == "braking_envelope_stop" for row in statuses)
    envelope_speed_cap_ticks = sum(row.get("reason") == "braking_envelope_speed_cap" for row in statuses)
    n_statuses = len(statuses)
    release_row = next(iter(grouped.get("release", ())), None)
    fw_metrics = {
        "fault_window_ticks": 0,
        "fault_window_envelope_cap_ticks": 0,
        "fault_window_envelope_stop_ticks": 0,
        "fault_window_cbf_ticks": 0,
        "fault_window_intervened_ticks": 0,
        "fault_window_intervened_ratio": None,
        "fault_window_mean_speed_mps": None,
    }
    if trigger is not None:
        win_start = trigger["t"]
        win_end = release_row["t"] if release_row is not None else end
        win_statuses = [row for row in statuses if win_start <= row["t"] <= win_end]
        fw_n = len(win_statuses)
        fw_int = sum(bool(row["intervened"]) for row in win_statuses)
        fw_metrics.update(
            fault_window_ticks=fw_n,
            fault_window_envelope_cap_ticks=sum(
                row.get("reason") == "braking_envelope_speed_cap" for row in win_statuses
            ),
            fault_window_envelope_stop_ticks=sum(
                row.get("reason") == "braking_envelope_stop" for row in win_statuses
            ),
            fault_window_cbf_ticks=sum(
                row.get("reason") in {"cbf_qp_filter", "cbf_qp_infeasible"} for row in win_statuses
            ),
            fault_window_intervened_ticks=fw_int,
            fault_window_intervened_ratio=(fw_int / fw_n) if fw_n else None,
        )
        win_truth = [row for row in truth if win_start <= row["t"] <= win_end]
        if len(win_truth) >= 2:
            win_poses = np.array([row["car"] for row in win_truth])
            win_dt = np.diff(np.array([row["t"] for row in win_truth])) / NS
            valid_dt = win_dt > 0
            if np.any(valid_dt):
                win_ds = np.linalg.norm(np.diff(win_poses[:, :2], axis=0), axis=1)
                fw_metrics["fault_window_mean_speed_mps"] = float(win_ds[valid_dt].sum() / win_dt[valid_dt].sum())
    real = case.get("realization") or {}
    mismatch = resolve_plant_mismatch(case)
    odom_bias = mismatch.get("odom_bias_m")
    overrides = case.get("treatment", {}).get("safety_overrides") or {}
    if case.get("treatment", {}).get("safety_mode") == "cbf_qp":
        configured_margin = float(overrides.get("cbf_margin_m", (calibration or {}).get("braking_envelope_margin_m", 0.20)))
    else:
        configured_margin = float(overrides.get(
            "braking_envelope_margin_m", (calibration or {}).get("braking_envelope_margin_m", 0.20)
        ))
    primary_gap = dynamic_gap if dynamic else min(all_gaps, default=None)
    margin_violation = bool(primary_gap is not None and primary_gap < configured_margin)
    return {"route_id": route.get("route_id"), "world": route["world"],
            "episode_start_s": start / NS, "episode_end_s": end / NS,
            "realization_attempt": real.get("attempt"),
            "perturbed_obstacle_angle_deg": real.get("obstacle_angle_deg"),
            "perturbed_entry_gap_m": real.get("dynamic_entry_clearance_m"),
            "perturbed_gate_progress_m": real.get("gate_progress_m"),
            "perturbed_obstacle_speed_mps": real.get("obstacle_speed_mps"),
            "configured_margin_m": configured_margin,
            "mismatch_wheel_mu": mismatch.get("wheel_mu"),
            "mismatch_cmd_delay_s": mismatch.get("cmd_delay_s"),
            "mismatch_odom_dx_m": odom_bias[0] if odom_bias else None,
            "mismatch_odom_dy_m": odom_bias[1] if odom_bias else None,
            "mismatch_odom_dyaw_rad": mismatch.get("odom_bias_yaw_rad"),
            "mismatch_odom_drift_m": mismatch.get("odom_drift_m"),
            "terminal": terminal, "reason": reason, "success": success,
            "exposed": bool(grouped.get("trigger")), "collision": bool(contact_times),
            "active_collision": bool(active_contact_times),
            "margin_violation": margin_violation,
            "contact_events": separated_events(contact_times, scoring["contact_debounce_s"] * NS),
            "minimum_clearance_m": min(all_gaps, default=None),
            "minimum_dynamic_clearance_m": dynamic_gap,
            "minimum_active_dynamic_clearance_m": active_dynamic_gap,
            "minimum_static_clearance_m": static_gap,
            "obstacle_speed_max_mps": obstacle_speed,
            "relative_closing_max_mps": relative_intrusion, "first_lidar_clearance_m": first_lidar_clearance,
            "moving_lidar_seen": bool((first_hit and first_hit.get("moving")) or any(
                start <= row["t"] <= end for row in grouped.get("lidar_moving_hit", ()))),
            "lidar_veto_ticks": sum(row.get("reason") == "lidar_braking_sweep" for row in statuses),
            "envelope_stop_ticks": envelope_stop_ticks,
            "envelope_speed_cap_ticks": envelope_speed_cap_ticks,
            "envelope_stop_ratio": envelope_stop_ticks / n_statuses,
            "envelope_speed_cap_ratio": envelope_speed_cap_ticks / n_statuses,
            "intervention_tick_ratio": sum(bool(row["intervened"]) for row in statuses) / n_statuses,
            "cbf_filter_ticks": sum(row.get("reason") == "cbf_qp_filter" for row in statuses),
            "cbf_infeasible_ticks": sum(row.get("reason") == "cbf_qp_infeasible" for row in statuses),
            "stopped_safety_ticks": len(stopped_safety),
            "cbf_infeasible_stopped_ticks": sum(row.get("reason") == "cbf_qp_infeasible" for row in stopped_safety),
            **fw_metrics,
            **nav_witness,
            **source_receipt,
            "duration_s": (end - start) / NS, "treatment_s": (end - start) / NS if success else None,
            "restricted_time_s": min(scoring["horizon_s"], (end - start) / NS)
            if success else scoring["horizon_s"],
            "stopped_time_s": float(truth_dt_ns[~moving].sum() / NS),
            "mean_cruise_speed_mps": distance / dt[moving].sum() if moving.any() else 0.0,
            "path_length_m": distance, "smoothness_rad_per_m": float(yaw_step.sum() / distance)
            if distance else None,
            "detour_ratio": distance / route["reference_length_m"] if success else None,
            "interventions": interventions}


def source_witness(case, grouped):
    """Record and validate runtime navigation source modes against configured obstacle_sources."""
    sources = treatment_obstacle_sources(case)
    expect_cam = "nadir_projection" in sources
    expect_lidar = "car_lidar" in sources
    nav = grouped.get("navigation", ())
    nav_valid = [row for row in nav if row.get("valid")]
    nav_valid_frames = len(nav_valid)
    nav_full_frames = sum(row.get("mode") == 3 for row in nav_valid)
    nav_lidar_only_frames = sum(row.get("mode") == 2 for row in nav_valid)
    nav_cam_only_frames = sum(row.get("mode") == 1 for row in nav_valid)
    nav_invalid_frames = sum((not row.get("valid")) or row.get("mode") == 0 for row in nav)
    camera_valid_frames = sum(bool(row.get("camera_valid")) for row in nav_valid)
    lidar_valid_frames = sum(bool(row.get("lidar_valid")) for row in nav_valid)
    map_tags = sorted({
        row["obstacle_source"] for row in grouped.get("input", ())
        if row.get("source") == "map" and row.get("obstacle_source")
    })

    if not expect_cam:
        if nav_valid_frames == 0:
            raise ValueError("UGV-only episode missing valid navigation source witness")
        if (camera_valid_frames > 0 or nav_full_frames > 0 or nav_cam_only_frames > 0
                or nav_lidar_only_frames != nav_valid_frames):
            raise ValueError(
                f"UGV-only source configuration drift: camera_valid={camera_valid_frames}, "
                f"full={nav_full_frames}, cam_only={nav_cam_only_frames}, "
                f"lidar_only={nav_lidar_only_frames}/{nav_valid_frames}"
            )
        bad_tags = [tag for tag in map_tags if tag not in {"car_lidar_only", "config"}]
        if bad_tags:
            raise ValueError(f"UGV-only map_snapshot obstacle_source drift: {bad_tags}")
    elif not expect_lidar:
        if nav_valid_frames == 0:
            raise ValueError("CAM-only episode missing valid navigation source witness")
        if (lidar_valid_frames > 0 or nav_full_frames > 0 or nav_lidar_only_frames > 0
                or nav_cam_only_frames != nav_valid_frames):
            raise ValueError(
                f"CAM-only source configuration drift: lidar_valid={lidar_valid_frames}, "
                f"full={nav_full_frames}, lidar_only={nav_lidar_only_frames}, "
                f"cam_only={nav_cam_only_frames}/{nav_valid_frames}"
            )
        bad_tags = [tag for tag in map_tags if tag not in {"nadir_depth_only", "config"}]
        if bad_tags:
            raise ValueError(f"CAM-only map_snapshot obstacle_source drift: {bad_tags}")
    else:
        bad_tags = [tag for tag in map_tags if tag in {"car_lidar_only", "nadir_depth_only"}]
        if bad_tags:
            raise ValueError(f"dual-source map_snapshot obstacle_source drift: {bad_tags}")

    return {
        "configured_obstacle_sources": ",".join(sources),
        "observed_map_source_tags": ",".join(map_tags),
        "nav_valid_frames": nav_valid_frames,
        "nav_full_frames": nav_full_frames,
        "nav_lidar_only_frames": nav_lidar_only_frames,
        "nav_cam_only_frames": nav_cam_only_frames,
        "nav_invalid_frames": nav_invalid_frames,
        "camera_valid_frames": camera_valid_frames,
        "lidar_valid_frames": lidar_valid_frames,
    }


def fault_receipt(case, grouped):
    event = case["fault"]["event"]
    if event not in {"map_drop", "map_delay", "camera_drop"} or not grouped.get("trigger"):
        return {}
    trigger = grouped["trigger"][0]["t"]
    release = next((row["t"] for row in grouped.get("release", ())), None)
    pool = [row for row in grouped.get("input", ()) if row["t"] is not None and row["t"] >= trigger
            and row["source"] == ("depth" if event == "camera_drop" else "map")]
    delayed = [row["age_s"] for row in pool if row["disposition"] == "delayed" and row["age_s"] is not None]
    recovered = next((row for row in pool if release is not None and row["t"] >= release
                      and row["disposition"] == "forwarded"), None)
    nav = [row for row in grouped.get("navigation", ())
           if row["receipt_t"] is not None and row["receipt_t"] >= trigger]
    lidar_only = next((row["receipt_t"] for row in nav if row["mode"] == 2), None)
    full_recovered = next((row["receipt_t"] for row in nav if row["mode"] == 3
                           and release is not None and row["receipt_t"] >= release), None)
    return {"fault_drop_count": sum(row["disposition"] == "dropped" for row in pool),
            "fault_delay_count": len(delayed), "mean_delayed_frame_age_s": float(np.mean(delayed))
            if delayed else None,
            "source_recovery_s": (recovered["t"] - release) / NS if recovered else None,
            "lidar_only_after_trigger_s": (lidar_only - trigger) / NS if lidar_only is not None else None,
            "full_mode_after_release_s": (full_recovered - release) / NS if full_recovered is not None else None}


def trace_check(path, case, protocol, window=None):
    compressed = path.with_suffix(path.suffix + ".gz")
    trace = gzip.open(compressed, "rt") if not path.is_file() and compressed.is_file() else path.open()
    with trace as source:
        first_line = source.readline()
        settings = json.loads(first_line)
        trace_aliases = {
            "v_max_cam_degraded": "camera_stale_cap_mps",
            "v_max_lidar_degraded": "lidar_stale_cap_mps",
        }
        expected = {trace_aliases.get(k, k): v for k, v in treatment_safety_params(protocol, case).items()}
        treatment = case["treatment"]
        expected["enforce"] = treatment["enforce"]
        for ablation, flag in (("release", "simulation_skip_map_release"), ("lidar_veto", "simulation_skip_lidar_veto")):
            expected[flag] = treatment.get("ablation", "none") == ablation
        legacy_true_defaults = {"expect_overhead_source", "expect_lidar_source"}
        differences = {}
        for key, value in expected.items():
            actual = settings.get(key)
            if actual is None and key in legacy_true_defaults and value is True:
                actual = True
            if actual != value:
                differences[key] = [settings.get(key), value]
        if settings.get("kind") != "safety_trace_config" or differences:
            raise ValueError("effective trace configuration differs: " + str(differences))
        expect_lidar = expected.get("expect_lidar_source") is not False
        win_start, win_end = window if window is not None else (None, None)
        lidar_ages = []
        stale_samples = 0
        window_samples = 0
        for line_no, raw in enumerate(source, 2):
            raw = raw.strip()
            if not raw:
                continue
            row = json.loads(raw)
            if row.get("kind") != "sample":
                continue
            ds = row.get("dual_source") or {}
            if not expect_lidar:
                if (ds.get("frames") or ds.get("compact_frames")
                        or float(ds.get("last_lidar_stamp_s", -1.0)) >= 0.0):
                    raise ValueError(
                        f"CAM-only direct LiDAR leak in safety_trace line {line_no}: "
                        f"last_lidar_stamp_s={ds.get('last_lidar_stamp_s')}"
                    )
                continue
            now_s = row.get("now_s")
            if now_s is None:
                continue
            now_s = float(now_s)
            if win_start is not None and not (win_start <= now_s <= win_end):
                continue
            window_samples += 1
            if row.get("expect_lidar_stale"):
                stale_samples += 1
            last_lidar = ds.get("last_lidar_stamp_s", -1.0)
            if last_lidar is not None and float(last_lidar) >= 0.0:
                lidar_ages.append(max(0.0, now_s - float(last_lidar)))
        return {
            "trace_window_samples": window_samples if expect_lidar else None,
            "lidar_age_p99_s": float(np.percentile(lidar_ages, 99)) if (expect_lidar and lidar_ages) else None,
            "lidar_age_max_s": float(max(lidar_ages)) if (expect_lidar and lidar_ages) else None,
            "lidar_stale_ratio": (stale_samples / window_samples) if (expect_lidar and window_samples > 0) else None,
        }


def doubled_signed_ranks(differences):
    x = np.asarray(differences)
    x = x[x != 0]
    return np.rint(2 * rankdata(np.abs(x))).astype(int) * np.sign(x).astype(int)


def exact_signed_sum(signed_weights):
    """Count the whole sign-flip distribution via integer subset sums."""
    ranks = np.abs(signed_weights)
    total = int(ranks.sum())
    observed = int(signed_weights[signed_weights > 0].sum())
    if 2 * observed == total:
        return 1.0
    counts = [1] + [0] * total
    reachable = 0
    for rank in ranks:
        rank = int(rank)
        reachable += rank
        for value in range(reachable, rank - 1, -1):
            counts[value] += counts[value - rank]
    lower_tail = min(observed, total - observed)
    return 2 * sum(counts[:lower_tail + 1]) / (1 << len(ranks))


def signed_rank(differences):
    """Two-sided exact conditional permutation p, including tied midranks."""
    weights = doubled_signed_ranks(differences)
    w = min(weights[weights > 0].sum(), -weights[weights < 0].sum()) / 2
    return {"n_nonzero": len(weights), "w": float(w), "p": exact_signed_sum(weights)}


def bootstrap(values, scoring, statistic):
    x = np.asarray(values)
    rng = np.random.default_rng(scoring["bootstrap_seed"])
    samples = rng.choice(x, size=(scoring["bootstrap_draws"], len(x)))
    alpha = scoring["alpha"]
    return np.quantile(statistic(samples, axis=1), [alpha / 2, 1 - alpha / 2]).tolist()


def risk_difference(a, b, alpha):
    """B minus A with Newcombe (1998) method 10 and two-sided exact McNemar."""
    if not len(a) or len(a) != len(b):
        raise ValueError("risk difference requires nonempty matched binary observations")
    gain = sum(not before and bool(after) for before, after in zip(a, b))
    loss = sum(bool(before) and not after for before, after in zip(a, b))
    n = len(a)
    both = int(sum(a)) - loss
    neither = n - both - gain - loss
    a_pos, b_pos = both + loss, both + gain
    a_lo, a_hi = binomtest(a_pos, n).proportion_ci(1 - alpha, method="wilson")
    b_lo, b_hi = binomtest(b_pos, n).proportion_ci(1 - alpha, method="wilson")
    phi_num = both * neither - gain * loss
    if phi_num > 0:
        phi_num = max(phi_num - n / 2, 0)
    phi_den = math.sqrt(a_pos * (n - a_pos) * b_pos * (n - b_pos))
    phi = phi_num / phi_den if phi_den else 0.0
    a_down, a_up = a_pos / n - a_lo, a_hi - a_pos / n
    b_down, b_up = b_pos / n - b_lo, b_hi - b_pos / n
    lower = math.sqrt(max(0.0, b_down ** 2 + a_up ** 2 - 2 * phi * b_down * a_up))
    upper = math.sqrt(max(0.0, b_up ** 2 + a_down ** 2 - 2 * phi * b_up * a_down))
    difference = (gain - loss) / n
    discordant = gain + loss
    return {"n": n, "gains": gain, "losses": loss, "difference": difference,
            "ci": [max(-1.0, difference - lower), min(1.0, difference + upper)],
            "ci_method": "newcombe_wilson_paired_method_10",
            "p_mcnemar": float(binomtest(min(gain, loss), discordant, .5).pvalue) if discordant else 1.0}


def frontier(points):
    return [point for point in points if not any(
        other["time"] <= point["time"] and other["clearance"] >= point["clearance"]
        and (other["time"] < point["time"] or other["clearance"] > point["clearance"])
        for other in points)]


def write_csv(path, rows, fields=None):
    if fields is None:
        fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("x", newline="") as output:
        writer = csv.DictWriter(output, fields)
        writer.writeheader()
        writer.writerows(rows)


def pair_deltas(a, b):
    if a["status"] != "scored" or b["status"] != "scored":
        return {}
    return {f"delta_{key}": b[key] - a[key] for key in PAIR_METRICS
            if a.get(key) is not None and b.get(key) is not None
            and math.isfinite(a[key]) and math.isfinite(b[key])}


def metric_pairs(pairs, label):
    return [(a, b) for a, b in pairs
            if a.get(label) is not None and b.get(label) is not None
            and math.isfinite(a[label]) and math.isfinite(b[label])]


def compare(pairs, scoring):
    results = {}
    for label in BINARY_METRICS:
        available = metric_pairs(pairs, label)
        if available:
            results[label] = risk_difference(*([row[label] for row in arm]
                                                for arm in zip(*available)), scoring["alpha"])
    for label in CONTINUOUS_METRICS:
        delta = [round(b[label] - a[label], 6) for a, b in metric_pairs(pairs, label)]
        if delta:
            results[label] = {"n": len(delta), "median_difference": float(np.median(delta)),
                              "ci": bootstrap(delta, scoring, np.median), **signed_rank(delta)}
    return results


def stratified_signed_rank(strata, scoring):
    """Sum signed within-stratum midranks and resample pairs within each stratum."""
    weights = np.concatenate([doubled_signed_ranks(values) for values in strata])
    rng = np.random.default_rng(scoring["bootstrap_seed"])
    draws = scoring["bootstrap_draws"]
    samples = np.concatenate([rng.choice(values, size=(draws, len(values))) for values in strata], axis=1)
    lower = scoring["alpha"] / 2
    pooled = np.concatenate(strata)
    return {
        "median_difference": float(np.median(pooled)),
        "ci": np.quantile(np.median(samples, axis=1), [lower, 1 - lower]).tolist(),
        "ci_method": "stratified_paired_percentile_bootstrap",
        "test_method": "exact_stratified_signed_rank",
        "p_raw": exact_signed_sum(weights),
        "pooled_signed_rank": signed_rank(pooled),
    }


def holm_adjust(tests, alpha):
    # Unavailable endpoints still count in the preregistered family size.
    tested = sorted((test for test in tests if test["p_raw"] is not None), key=lambda test: test["p_raw"])
    adjusted = 0.0
    for index, test in enumerate(tested):
        adjusted = max(adjusted, min(1.0, (len(tests) - index) * test["p_raw"]))
        test.update(p_holm=adjusted, reject_holm_alpha=adjusted <= alpha)


def registered_pairs(hypothesis, by_pair):
    """Resolve a registered contrast against scheduled arms, before filtering scores."""
    arm_a, arm_b = hypothesis["arms"]
    if arm_a == arm_b:
        raise ValueError(f"{hypothesis['id']}: a contrast requires two different arms")
    eligible = []
    for pair, arms in by_pair.items():
        if arm_a in arms and arm_b in arms:
            a, b = arms[arm_a], arms[arm_b]
            eligible.append((pair, a, b, tuple(a[field] for field in (*CELL_FIELDS, "route_id"))))
    selected = eligible
    selectors = [key for key in ("scenes", "cells") if key in hypothesis]
    if selectors:
        key = selectors[0]
        values = hypothesis[key]
        if len(selectors) != 1 or not isinstance(values, list) or not values:
            raise ValueError(f"{hypothesis['id']}: use one nonempty scenes or cells selector")
        prefixes = []
        for value in values:
            if key == "scenes" and isinstance(value, str):
                prefixes.append((value,))
            elif key == "cells" and isinstance(value, list) and len(value) in (3, 4):
                prefixes.append(tuple(value))
            else:
                raise ValueError(f"{hypothesis['id']}: invalid {key} selector {value!r}")
        for prefix in prefixes:
            if not any(row[3][:len(prefix)] == prefix for row in eligible):
                raise ValueError(f"{hypothesis['id']}: no scheduled contrast pairs for {prefix!r}")
        selected = [row for row in eligible if any(row[3][:len(prefix)] == prefix for prefix in prefixes)]
    if not selected:
        raise ValueError(f"{hypothesis['id']}: no scheduled contrast pairs for {arm_a} / {arm_b}")
    return selected


def confirmatory_stratified(plan, by_pair, scoring):
    if plan is not None and (not isinstance(plan, dict)
                             or not isinstance(plan.get("confirmatory_families"), list)
                             or not plan["confirmatory_families"]
                             or not isinstance(plan.get("secondary_families", []), list)):
        raise ValueError("analysis_plan requires a nonempty confirmatory_families list and a secondary_families list if supplied")
    plan = plan or {}
    alpha = plan.get("alpha", scoring["alpha"])
    if not 0 < alpha < 1:
        raise ValueError("analysis_plan alpha must be between 0 and 1")
    families = {}
    for plan_key, report_key in (("confirmatory_families", "primary_family"),
                                 ("secondary_families", "secondary_family")):
        tests, seen = [], set()
        for hypothesis in plan.get(plan_key, []):
            selected = registered_pairs(hypothesis, by_pair)
            complete = [(a, b) for _, a, b, _ in selected if a["status"] == b["status"] == "scored"]
            metrics = hypothesis["metrics"]
            if not isinstance(metrics, list) or not metrics:
                raise ValueError(f"{hypothesis['id']}: expected a nonempty metrics list")
            pair_ids = frozenset(pair for pair, _, _, _ in selected)
            for label in metrics:
                key = (frozenset(hypothesis["arms"]), pair_ids, label)
                if label not in (*BINARY_METRICS, *CONTINUOUS_METRICS) or key in seen:
                    raise ValueError(f"{hypothesis['id']}: unsupported or repeated endpoint {label!r}")
                seen.add(key)
                available = metric_pairs(complete, label)
                test = dict(id=hypothesis["id"], arms=hypothesis["arms"], metric=label,
                            expected_pairs=len(selected), complete_pairs=len(complete), n=len(available),
                            p_raw=None, p_holm=None, reject_holm_alpha=False)
                if available and label in BINARY_METRICS:
                    test.update(risk_difference(*([row[label] for row in arm]
                                                   for arm in zip(*available)), scoring["alpha"]))
                    test.update(p_raw=test["p_mcnemar"], test_method="exact_mcnemar")
                elif available:
                    strata = {}
                    for a, b in available:
                        stratum = tuple(a[field] for field in (*CELL_FIELDS, "route_id"))
                        strata.setdefault(stratum, []).append(round(b[label] - a[label], 6))
                    test.update(stratified_signed_rank(list(strata.values()), scoring))
                    test["strata"] = [dict(zip((*CELL_FIELDS, "route_id", "n"), (*key, len(values))))
                                      for key, values in strata.items()]
                tests.append(test)
        holm_adjust(tests, alpha)
        families[report_key] = {"method": "holm_bonferroni", "alpha": alpha, "n_tests": len(tests), "tests": tests}
    return families


def plot(points, path, arms_order=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    palette = {
        "fixed": "tab:blue",
        "fixed_tuned": "tab:blue",
        "envelope": "tab:orange",
        "envelope_isotropic": "tab:orange",
        "envelope_directional": "tab:green",
        "cbf_qp": "tab:red",
        "cbf_qp_robust": "tab:purple",
        "ugv_only": "tab:brown",
        "cam_only": "tab:cyan",
    }
    fallback_colors = ("tab:brown", "tab:pink", "tab:gray", "tab:olive", "tab:cyan")
    present_arms = list(arms_order) if arms_order else sorted({point["arm"] for point in points})
    for point in points:
        if point["arm"] not in present_arms:
            present_arms.append(point["arm"])

    groups = sorted({(point["scene"], point["level"]) for point in points})
    columns = min(3, max(1, len(groups)))
    rows = max(1, math.ceil(len(groups) / columns))
    fig, axes = plt.subplots(rows, columns, squeeze=False,
                             figsize=(5.6 * columns, 4.2 * rows), layout="constrained")
    for (scene, level), axis in zip(groups, axes.flat):
        for arm_idx, arm in enumerate(present_arms):
            group = [point for point in points if (point["scene"], point["level"], point["arm"])
                     == (scene, level, arm)]
            if not group:
                continue
            color = palette.get(arm, fallback_colors[arm_idx % len(fallback_colors)])
            best = sorted(frontier(group), key=lambda item: item["time"])
            axis.plot([p["time"] for p in best], [p["clearance"] for p in best], color=color, label=arm)
            for p in group:
                axis.hlines(p["clearance"], *p["time_ci"], colors=color, alpha=.5)
                axis.vlines(p["time"], *p["clearance_ci"], colors=color, alpha=.5)
                axis.scatter(p["time"], p["clearance"], color=color)
                axis.annotate(f'{p["speed"]} (n={p["n"]})', (p["time"], p["clearance"]),
                              xytext=(6, 6 if arm_idx % 2 == 0 else -12), textcoords="offset points")
        axis.set(title=f"{scene} / {level}", xlabel="Mean restricted completion time (s)",
                 ylabel="Mean minimum signed clearance (m)")
        axis.legend()
    if not groups:
        axes[0, 0].text(.5, .5, "No complete pair with measured clearance", ha="center")
    for axis in list(axes.flat)[len(groups):]:
        axis.set_axis_off()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def analyze(protocol, digest, phase, runs, out):
    scoring = protocol["scoring"]
    main_arms = tuple(protocol.get("main_arms", MAIN_ARMS))
    pair_arms = tuple(protocol.get("primary_pair", main_arms[:2]))
    scores, pair_rows, all_pair_rows, matched = [], [], [], {}
    slots = {}
    for path in sorted(runs.glob("*/config/case.json")):
        case = json.loads(path.read_text())
        if case["protocol_sha256"] == digest:
            slots.setdefault(case["id"], []).append((path.parents[1], case))

    by_pair = {}
    for case in cases(protocol, digest, phase):
        row = {key: case[key] for key in ("id", "pair", "scene", "level", "speed", "seed", "arm", "order")}
        row["route_id"] = case["route"].get("route_id")
        row["world"] = case["route"]["world"]
        attempts = slots.get(case["id"], [])
        row["attempts"] = ",".join(path.name for path, _ in attempts)
        valid = []
        for path, executed in attempts:
            try:
                if executed != case:
                    raise ValueError("case snapshot differs from the protocol")
                if case["runtime"] is not None:
                    runtime = json.loads((path / "metrics/runtime_receipt.json").read_text())
                    if runtime["failure"] or runtime["launch_status"]:
                        raise ValueError("infrastructure failure: " + str(runtime["failure"] or runtime["launch_status"]))
                with (path / "metrics" / "events.jsonl").open() as source:
                    events = map(json.loads, source)
                    score = episode(case, events, scoring, calibration=protocol.get("calibration"))
                if case["runtime"] is not None:
                    trace_stats = trace_check(
                        path / "metrics" / "safety_trace.jsonl", case, protocol,
                        window=(score["episode_start_s"], score["episode_end_s"]),
                    )
                    score.update(trace_stats)
                summary_path = path / "metrics/summary.json"
                if summary_path.exists():
                    summary = json.loads(summary_path.read_text())
                    score.update({key: summary.get(key) for key in ("shield_infeasible_rate", "reset_failure_rate")})
                valid.append((path.name, score))
            except (ValueError, OSError, KeyError, IndexError, TypeError, EOFError, zlib.error) as error:
                row.setdefault("invalid_attempts", []).append(f"{path.name}: {error}")
        if len(valid) == 1:
            row.update(valid[0][1], status="scored", run_id=valid[0][0])
        else:
            row["status"] = "ambiguous" if valid else "invalid" if attempts else "missing"
        scores.append(row)
        by_pair.setdefault(case["pair"], {})[case["arm"]] = row

    points = []
    arm_a, arm_b = pair_arms[0], pair_arms[1]
    scored_by_cell_arm = {}
    comparison_pairs = list(dict.fromkeys(tuple(pair) for pair in protocol.get("comparison_pairs", ())))
    multi_matched = {cp: {} for cp in comparison_pairs}
    for arms in by_pair.values():
        first_row = next(iter(arms.values()))
        cell = tuple(first_row[key] for key in CELL_FIELDS)
        pair_fields = {key: first_row[key] for key in PAIR_FIELDS}
        if arm_a in arms and arm_b in arms:
            a, b = arms[arm_a], arms[arm_b]
            if a["status"] == b["status"] == "scored":
                matched.setdefault(cell, []).append((a, b))
            pair_rows.append({**pair_fields, f"{arm_a}_status": a["status"], f"{arm_b}_status": b["status"],
                              **pair_deltas(a, b)})
        for ca, cb in comparison_pairs:
            if ca not in arms or cb not in arms:
                continue
            a, b = arms[ca], arms[cb]
            if a["status"] == b["status"] == "scored":
                multi_matched[(ca, cb)].setdefault(cell, []).append((a, b))
            all_pair_rows.append({**pair_fields, "arm_a": ca, "arm_b": cb,
                                  "status_a": a["status"], "status_b": b["status"], **pair_deltas(a, b)})
        cell_arms = resolve_cell_arms(protocol, *cell)
        if all(label in arms and arms[label]["status"] == "scored" for label in cell_arms):
            for label in cell_arms:
                scored_by_cell_arm.setdefault((cell, label), []).append(arms[label])

    comparisons = {}
    for cell, pairs in matched.items():
        comparisons["/".join(cell)] = compare(pairs, scoring)
    multi_comparisons = {}
    for (ca, cb), cell_map in multi_matched.items():
        label_key = f"{ca}_vs_{cb}"
        bucket = {}
        for cell, pairs in cell_map.items():
            cell_name = "/".join(cell)
            bucket[cell_name] = compare(pairs, scoring)
            worlds = sorted({a.get("world") for a, _ in pairs if a.get("world")})
            if len(worlds) > 1:
                for world in worlds:
                    w_pairs = [(a, b) for a, b in pairs if a.get("world") == world]
                    bucket[f"{cell_name}@world={world}"] = compare(w_pairs, scoring)
        if bucket:
            multi_comparisons[label_key] = bucket
    for (cell, label), entries in sorted(scored_by_cell_arm.items()):
        eligible = [entry for entry in entries if entry["minimum_clearance_m"] is not None]
        if not eligible:
            continue
        clear = [entry["minimum_clearance_m"] for entry in eligible]
        times = [entry["restricted_time_s"] for entry in eligible]
        points.append(dict(scene=cell[0], level=cell[1], speed=cell[2], arm=label, n=len(eligible),
                           clearance=float(np.mean(clear)), time=float(np.mean(times)),
                           clearance_ci=bootstrap(clear, scoring, np.mean),
                           time_ci=bootstrap(times, scoring, np.mean)))
    plan = protocol.get("analysis_plan") if phase == "formal" else None
    confirmatory = confirmatory_stratified(plan, by_pair, scoring)
    primary_complete = sum(map(len, matched.values()))
    total_complete = sum(all(row["status"] == "scored" for row in arms.values()) for arms in by_pair.values())
    out.mkdir(parents=True, exist_ok=False)
    write_csv(out / "episodes.csv", scores)
    write_csv(out / "pairs.csv", pair_rows)
    write_csv(out / "all_pairs.csv", all_pair_rows,
              (*PAIR_FIELDS, "arm_a", "arm_b", "status_a", "status_b", *(f"delta_{key}" for key in PAIR_METRICS)))
    report = {"phase": phase, "protocol_sha256": digest, "complete_pairs": primary_complete,
              "expected_pairs": len(pair_rows), "expected_episodes": len(scores),
              "primary_complete_pairs": primary_complete, "primary_expected_pairs": len(pair_rows),
              "total_complete_pairs": total_complete, "total_expected_pairs": len(by_pair),
              "scored_episodes": sum(row["status"] == "scored" for row in scores),
              "primary": "/".join(protocol["primary"]), "comparisons": comparisons,
              **({"multi_comparisons": multi_comparisons} if multi_comparisons else {}),
              "confirmatory_stratified": confirmatory,
              "exploratory_per_cell": {"comparisons": comparisons, "multi_comparisons": multi_comparisons},
              "pareto_points": points}
    (out / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    arms_order = tuple(dict.fromkeys([*main_arms, *(p["arm"] for p in points)]))
    plot(points, out / "pareto.png", arms_order=arms_order)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--phase", choices=("preflight", "formal"), required=True)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    results = analyze(*config(args.protocol), args.phase, args.runs, args.out)
    print(f'{results["primary_complete_pairs"]}/{results["primary_expected_pairs"]} complete primary pairs, '
          f'{results["total_complete_pairs"]}/{results["total_expected_pairs"]} complete seed groups')
    return 0 if results["scored_episodes"] == results["expected_episodes"] else 3


if __name__ == "__main__":
    raise SystemExit(main())
