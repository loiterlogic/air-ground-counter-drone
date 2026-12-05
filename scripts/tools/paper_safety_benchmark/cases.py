"""Expand a versioned protocol into ordered, repeatable episode identities."""

from hashlib import sha256
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PROTOCOL = Path(__file__).with_name("protocol.json")
CAMPAIGN = ROOT / "experiments/paper-safety-benchmark"
MAIN_ARMS = ("fixed", "envelope")
ABLATIONS = ("observe", "no_release", "no_lidar_veto")
DEFAULT_OBSTACLE_SOURCES = ("nadir_projection", "car_lidar")
VALID_OBSTACLE_SOURCES = frozenset(DEFAULT_OBSTACLE_SOURCES)
TERMINAL = {"TRACKING_SUCCESS", "MISSION_FAILED", "CAPTURE_CONFIRMED", "ABORTED", "INFRA_FAILURE"}
NS = 1_000_000_000
CELL_EPSILON_M = 0.3536


def _envelope_speed_for_clearance(clearance_m, tau_s, a_brake, margin_m, u_obs):
    """Exact inverse of v*tau + v^2/(2*a) + u*(tau + v/a) + margin <= clearance."""
    rem = clearance_m - margin_m - u_obs * tau_s
    if rem <= 0.0:
        return 0.0
    b = tau_s + u_obs / a_brake
    disc = b * b + (2.0 * rem) / a_brake
    return max(0.0, a_brake * (-b + math.sqrt(disc)))


def fixed_tuned_safety_params(calibration, speed_cap_mps, cell_epsilon=CELL_EPSILON_M):
    """Physics-derived per-speed-tier fixed thresholds (strongest non-adaptive fixed baseline).

    Uses the exact same calibrated physical constants (a_brake, t_react, margin, u, tick_bound)
    as the braking envelope, evaluated offline at the tier's nominal v_cap without online
    adaptation to real-time sensor latency tau_k or directional visibility R(theta).
    """
    a_brake = float(calibration["a_brake"])
    t_react = float(calibration["t_react"])
    margin = float(calibration.get("braking_envelope_margin_m", 0.20))
    u_obs = float(calibration.get("braking_envelope_obstacle_speed_mps", 0.0))
    tau_nom = float(calibration.get("braking_envelope_tick_bound_s", 0.10))
    v_cap = float(speed_cap_mps)

    t_stop = t_react + v_cap / a_brake
    s_brake = v_cap * t_react + (v_cap * v_cap) / (2.0 * a_brake)
    d_dyn = u_obs * (t_stop + tau_nom)
    d_req = margin + s_brake + d_dyn

    d_emergency = round(max(0.35, margin + 0.5 * s_brake), 4)
    d_stop_margin = round(max(0.15, d_dyn), 4)
    d_collision = round(max(d_emergency + 0.25, d_req + 0.15), 4)
    d_safety = round(max(d_collision + 0.80, d_collision + 0.8 * v_cap), 4)
    d_recover_slow = d_collision
    d_recover_pass = round(d_safety + 0.35, 4)
    lidar_sweep_margin_m = round(min(cell_epsilon, max(0.10, u_obs * t_stop)), 4)

    # Offline nominal degraded speed caps derived from worst-case tight clearance (1.5 m)
    # under camera-only (lidar stale, +0.60 s) vs lidar-only (camera degraded, +0.30 s).
    v_cam_deg = _envelope_speed_for_clearance(1.5, t_react + 0.30, a_brake, margin, u_obs)
    v_lidar_deg = _envelope_speed_for_clearance(1.5, t_react + 0.60, a_brake, margin, u_obs)
    v_max_cam_degraded = round(min(v_cap, max(0.25, v_cam_deg)), 4)
    v_max_lidar_degraded = round(min(v_cap, max(0.25, v_lidar_deg)), 4)

    return {
        "d_emergency": d_emergency,
        "d_collision": d_collision,
        "d_safety": d_safety,
        "d_stop_margin": d_stop_margin,
        "d_recover_slow": d_recover_slow,
        "d_recover_pass": d_recover_pass,
        "lidar_sweep_margin_m": lidar_sweep_margin_m,
        "v_max_cam_degraded": v_max_cam_degraded,
        "v_max_lidar_degraded": v_max_lidar_degraded,
    }


def treatment_obstacle_sources(case):
    """Resolve and validate map_adapter obstacle_sources for a benchmark case."""
    raw = case.get("treatment", {}).get("obstacle_sources")
    if raw is None:
        return list(DEFAULT_OBSTACLE_SOURCES)
    if isinstance(raw, str) or not isinstance(raw, (list, tuple)):
        raise ValueError(f"obstacle_sources must be a list of source ids, got: {raw!r}")
    sources = [str(item).strip() for item in raw]
    if (not sources or len(set(sources)) != len(sources)
            or any(item not in VALID_OBSTACLE_SOURCES for item in sources)):
        raise ValueError(
            f"invalid obstacle_sources={raw!r}; expected unique subset of {sorted(VALID_OBSTACLE_SOURCES)}"
        )
    return sources


def treatment_safety_params(protocol, case):
    """Resolve effective ground_safety_filter ROS parameters for a benchmark case."""
    treatment = case["treatment"]
    sources = treatment_obstacle_sources(case)
    params = dict(protocol["calibration"])
    params["expect_overhead_source"] = "nadir_projection" in sources
    params["expect_lidar_source"] = "car_lidar" in sources
    if treatment.get("fixed_tuned"):
        params.update(fixed_tuned_safety_params(protocol["calibration"], case["speed_cap_mps"]))
    if "safety_mode" in treatment:
        params["safety_mode"] = treatment["safety_mode"]
    if "braking_envelope_enabled" in treatment:
        params["braking_envelope_enabled"] = treatment["braking_envelope_enabled"]
    if "braking_envelope_mode" in treatment:
        params["braking_envelope_mode"] = treatment["braking_envelope_mode"]
    params.update(treatment.get("safety_overrides", {}))
    return params


def config(path):
    raw = path.read_bytes()
    protocol = json.loads(raw)
    if protocol["schema"] != 1:
        raise ValueError("unsupported protocol schema")
    return protocol, sha256(raw).hexdigest()


def cases(protocol, digest, phase):
    if phase == "formal" and protocol["status"] != "frozen":
        raise ValueError("formal runs require the protocol frozen after real Gazebo preflight")
    if phase == "preflight":
        specs = [(scene, level, speed, 1) for scene, level, speed in protocol["preflight_cases"]]
    elif "formal_cells" in protocol:
        specs = [(scene, level, speed, int(count)) for scene, level, speed, count in protocol["formal_cells"]]
    else:
        default_count = int(protocol["formal_pairs_per_cell"])
        specs = [(scene, level, speed, default_count) for scene, levels in protocol["scenes"].items()
                 for level in levels for speed in protocol["speed_caps_mps"]]
    main_arms = tuple(protocol.get("main_arms", MAIN_ARMS))
    ablations = tuple(protocol.get("ablations", ABLATIONS))
    next_seed = protocol["formal_first_seed"]
    for cell_index, (scene, level, speed, count) in enumerate(specs):
        route = {**protocol["route"], **protocol.get("scene_routes", {}).get(scene, {})}
        for index in range(count):
            if phase == "formal":
                seed = next_seed
                next_seed += 1
            else:
                seed = protocol["preflight_seed"]
            arms = main_arms if (index + cell_index) % 2 == 0 else main_arms[::-1]
            if [scene, level, speed] == protocol["primary"]:
                arms += ablations
            pair = f"{scene}-{level}-{speed}-{seed}"
            for order, arm in enumerate(arms, 1):
                treatment = protocol["arms"][arm]
                fault = protocol["scenes"][scene][level]
                sources = treatment_obstacle_sources({"treatment": treatment})
                if fault.get("event") == "camera_drop" and "nadir_projection" not in sources:
                    raise ValueError(
                        f"incompatible arm '{arm}' (obstacle_sources={sources}) with camera_drop scene '{scene}/{level}'"
                    )
                if fault.get("event") == "lidar_drop" and "car_lidar" not in sources:
                    raise ValueError(
                        f"incompatible arm '{arm}' (obstacle_sources={sources}) with lidar_drop scene '{scene}/{level}'"
                    )
                case_id = f"{pair}-{arm}"
                yield {"id": case_id, "pair": pair, "phase": phase,
                       "protocol_sha256": digest, "scene": scene, "level": level, "speed": speed,
                       "route": route, "runtime": protocol.get("runtime"),
                       "seed": seed, "arm": arm, "order": order,
                       "treatment": treatment, "fault": fault,
                       "speed_cap_mps": protocol["speed_caps_mps"][speed],
                       **({"repeat_for_reset": True} if case_id == protocol.get("repeat_for_reset") else {})}
