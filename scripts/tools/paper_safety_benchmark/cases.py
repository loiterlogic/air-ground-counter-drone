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
VALID_PLANT_MISMATCH_KEYS = frozenset({
    "wheel_mu",
    "wheel_mu2",
    "cmd_delay_s",
    "body_mass",
    "max_wheel_torque",
    "odom_bias_m",
    "odom_bias_yaw_rad",
    "odom_drift_m",
})
SIM_CAR_MISMATCH_KEYS = frozenset({
    "wheel_mu",
    "wheel_mu2",
    "cmd_delay_s",
    "body_mass",
    "max_wheel_torque",
})
ODOM_MISMATCH_KEYS = frozenset({"odom_bias_m", "odom_bias_yaw_rad", "odom_drift_m"})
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


def validate_plant_mismatch(spec):
    """Validate and normalize a raw plant_mismatch specification dict."""
    if spec is None:
        return {}
    if not isinstance(spec, dict):
        raise ValueError(f"plant_mismatch must be a dict, got {spec!r}")
    if not spec:
        return {}
    unknown = sorted(set(spec) - VALID_PLANT_MISMATCH_KEYS)
    if unknown:
        raise ValueError(f"unsupported plant_mismatch keys: {unknown}")
    out = {}
    for key in ("wheel_mu", "wheel_mu2", "body_mass", "max_wheel_torque"):
        if key in spec and spec[key] is not None:
            val = float(spec[key])
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"plant_mismatch.{key} must be finite and > 0, got {spec[key]!r}")
            out[key] = val
    if "cmd_delay_s" in spec and spec["cmd_delay_s"] is not None:
        val = float(spec["cmd_delay_s"])
        if not math.isfinite(val) or val < 0.0:
            raise ValueError(f"plant_mismatch.cmd_delay_s must be finite and >= 0, got {spec['cmd_delay_s']!r}")
        out["cmd_delay_s"] = val
    if "odom_bias_m" in spec and spec["odom_bias_m"] is not None:
        seq = spec["odom_bias_m"]
        if not isinstance(seq, (list, tuple)) or len(seq) != 2:
            raise ValueError(f"plant_mismatch.odom_bias_m must be a 2-element list [dx_fwd, dy_lat], got {seq!r}")
        vals = [float(v) for v in seq]
        if any(not math.isfinite(v) for v in vals):
            raise ValueError(f"plant_mismatch.odom_bias_m must be finite, got {seq!r}")
        out["odom_bias_m"] = vals
    if "odom_bias_yaw_rad" in spec and spec["odom_bias_yaw_rad"] is not None:
        val = float(spec["odom_bias_yaw_rad"])
        if not math.isfinite(val):
            raise ValueError(f"plant_mismatch.odom_bias_yaw_rad must be finite, got {spec['odom_bias_yaw_rad']!r}")
        out["odom_bias_yaw_rad"] = val
    if "odom_drift_m" in spec and spec["odom_drift_m"] is not None:
        val = float(spec["odom_drift_m"])
        if not math.isfinite(val) or val < 0.0:
            raise ValueError(f"plant_mismatch.odom_drift_m must be finite and >= 0, got {spec['odom_drift_m']!r}")
        out["odom_drift_m"] = val
    return out


def sim_car_mismatch(case):
    """Return subset of plant_mismatch targeting agc_sim car.yaml."""
    return {k: v for k, v in resolve_plant_mismatch(case).items() if k in SIM_CAR_MISMATCH_KEYS}


def odom_mismatch(case):
    """Return subset of plant_mismatch targeting ground_odom_adapter GT relay."""
    return {k: v for k, v in resolve_plant_mismatch(case).items() if k in ODOM_MISMATCH_KEYS}


def resolve_plant_mismatch(case):
    """Extract and validate plant_mismatch dict from a benchmark case (empty if nominal)."""
    if not isinstance(case, dict):
        return validate_plant_mismatch(case)
    raw = {}
    fault_mm = (case.get("fault") or {}).get("plant_mismatch")
    if isinstance(fault_mm, dict):
        raw.update(fault_mm)
    case_mm = case.get("plant_mismatch")
    if isinstance(case_mm, dict):
        raw.update(case_mm)
    return validate_plant_mismatch(raw)


def moving_obstacle_schedule(route, fault):
    """Resolve open-loop moving_obstacle timing schedule ('travel' or two-phase 'lunge')."""
    lunge_raw = fault.get("lunge_duration_s", route.get("lunge_duration_s"))
    if lunge_raw is not None:
        lunge_s = float(lunge_raw)
        if not math.isfinite(lunge_s) or lunge_s <= 0.0:
            raise ValueError(f"lunge_duration_s must be > 0, got {lunge_raw!r}")
        hold_s = float(fault.get("lunge_hold_s", route.get("lunge_hold_s", 0.35)))
        if not math.isfinite(hold_s) or hold_s < 0.0:
            raise ValueError(f"lunge_hold_s must be >= 0, got {hold_s!r}")
        exit_lat = float(fault.get("exit_lateral_m", route.get("exit_lateral_m", 0.0)))
        exit_spd = float(fault.get("exit_speed_mps", route.get("exit_speed_mps", 1.2)))
        if not math.isfinite(exit_lat) or not math.isfinite(exit_spd) or exit_spd <= 0.0:
            raise ValueError(f"invalid exit lateral spec: {exit_lat!r}, {exit_spd!r}")
        exit_s = abs(exit_lat) / exit_spd if abs(exit_lat) > 1e-6 else 0.0
        return {
            "mode": "lunge",
            "lunge_s": lunge_s,
            "hold_s": hold_s,
            "exit_lateral_m": exit_lat,
            "exit_speed_mps": exit_spd,
            "exit_s": exit_s,
            "total_s": lunge_s + hold_s + exit_s,
        }
    speed = float(fault["speed_mps"])
    if not math.isfinite(speed) or speed <= 0.0:
        raise ValueError(f"moving_obstacle speed_mps must be > 0, got {fault.get('speed_mps')!r}")
    travel = float(route["obstacle_travel_m"])
    return {"mode": "travel", "total_s": travel / speed}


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


def map_delay_control(protocol):
    """Resolve the isolated map-age control from the high-delay benchmark settings."""
    case = {"treatment": protocol["arms"]["envelope_directional"]}
    params = treatment_safety_params(protocol, case)
    params.update(v_cap=protocol["speed_caps_mps"]["high"], expect_lidar_source=False)
    return {"delay_s": protocol["scenes"]["map_delay"]["high"]["delay_s"],
            "wall_x_m": protocol["map_delay_positive_control"]["wall_x_m"], "params": params}


def resolve_trigger_gate(route, event):
    """Return normalized spatial trigger gate dict for an event, or None if time-based.

    Supported schemas:
    - {"type": "halfplane", "point": [gx, gy], "normal": [nx, ny], "radius_m": optional}
    - {"type": "circle", "center": [cx, cy], "radius_m": r}
    Legacy fallback: when event == "moving_obstacle" and spawn_at_trigger is True with
    trigger_at_y_m set, synthesizes the equivalent southbound half-plane car_y <= trigger_at_y_m.
    """
    if event == "none":
        return None
    raw = route.get("trigger_gate")
    if raw is not None:
        if not isinstance(raw, dict):
            raise ValueError(f"trigger_gate must be a dict, got {raw!r}")
        kind = str(raw.get("type", "halfplane")).strip()
        if kind == "halfplane":
            pt = raw.get("point")
            normal = raw.get("normal")
            if not (isinstance(pt, (list, tuple)) and len(pt) == 2
                    and isinstance(normal, (list, tuple)) and len(normal) == 2):
                raise ValueError(f"halfplane trigger_gate requires 2D point and normal: {raw!r}")
            nx, ny = float(normal[0]), float(normal[1])
            mag = math.hypot(nx, ny)
            if mag <= 1e-9:
                raise ValueError(f"halfplane trigger_gate normal cannot be zero: {raw!r}")
            gate = {"type": "halfplane", "point": [float(pt[0]), float(pt[1])],
                    "normal": [nx / mag, ny / mag]}
            if raw.get("radius_m") is not None:
                radius = float(raw["radius_m"])
                if radius <= 0.0:
                    raise ValueError(f"trigger_gate radius_m must be > 0: {raw!r}")
                gate["radius_m"] = radius
            return gate
        if kind == "circle":
            center = raw.get("center")
            radius = raw.get("radius_m")
            if not (isinstance(center, (list, tuple)) and len(center) == 2 and radius is not None):
                raise ValueError(f"circle trigger_gate requires 2D center and radius_m: {raw!r}")
            r = float(radius)
            if r <= 0.0:
                raise ValueError(f"circle trigger_gate radius_m must be > 0: {raw!r}")
            return {"type": "circle", "center": [float(center[0]), float(center[1])], "radius_m": r}
        raise ValueError(f"unsupported trigger_gate type: {kind!r}")
    if event == "moving_obstacle" and route.get("spawn_at_trigger", False) and route.get("trigger_at_y_m") is not None:
        return {"type": "halfplane", "point": [0.0, float(route["trigger_at_y_m"])], "normal": [0.0, -1.0]}
    return None


def gate_reached(gate, car_pose):
    """Evaluate whether a car pose [x, y, ...] has crossed or entered the spatial trigger gate."""
    x, y = float(car_pose[0]), float(car_pose[1])
    kind = gate["type"]
    if kind == "halfplane":
        gx, gy = gate["point"]
        nx, ny = gate["normal"]
        if (x - gx) * nx + (y - gy) * ny < 0.0:
            return False
        radius = gate.get("radius_m")
        return radius is None or math.hypot(x - gx, y - gy) <= radius
    if kind == "circle":
        cx, cy = gate["center"]
        return math.hypot(x - cx, y - cy) <= gate["radius_m"]
    raise ValueError(f"unsupported trigger_gate type: {kind!r}")


def _resolve_route_entry(base, routes_catalog, entry, scene):
    if isinstance(entry, str):
        if entry not in routes_catalog:
            raise ValueError(f"unknown route_id '{entry}' referenced by scene '{scene}'")
        return {**base, **routes_catalog[entry], "route_id": entry}
    if isinstance(entry, dict):
        route_id = entry.get("route_id")
        if route_id is not None:
            if route_id not in routes_catalog:
                raise ValueError(f"unknown route_id '{route_id}' referenced by scene '{scene}'")
            return {**base, **routes_catalog[route_id], **entry}
        return {**base, **entry}
    raise ValueError(f"unsupported route spec {entry!r} for scene '{scene}'")


def resolve_route(protocol, scene, index=0, route_override=None):
    """Resolve effective route dict for a scene, supporting named catalogs and balanced route pools."""
    base = dict(protocol.get("route", {}))
    routes_catalog = protocol.get("routes", {})
    if route_override is not None:
        return _resolve_route_entry(base, routes_catalog, route_override, scene)
    override = protocol.get("scene_routes", {}).get(scene)
    if override is None:
        return base
    if isinstance(override, (list, tuple)):
        if not override:
            raise ValueError(f"empty route pool for scene '{scene}'")
        chosen = override[int(index) % len(override)]
        return _resolve_route_entry(base, routes_catalog, chosen, scene)
    return _resolve_route_entry(base, routes_catalog, override, scene)


def resolve_perturbation(protocol, scene, level, route):
    """Merge optional perturbation specs (scene-level -> route-level -> fault-level)."""
    merged = {}
    scene_spec = (protocol.get("perturbations") or {}).get(scene)
    if isinstance(scene_spec, dict):
        merged.update(scene_spec)
    route_spec = route.get("perturbation")
    if isinstance(route_spec, dict):
        merged.update(route_spec)
    level_spec = (protocol.get("scenes", {}).get(scene, {}).get(level) or {}).get("perturbation")
    if isinstance(level_spec, dict):
        merged.update(level_spec)
    # Remove explicitly nulled keys so level/route can disable a scene default (e.g. speed jitter on over_bound).
    cleaned = {k: v for k, v in merged.items() if v is not None}
    return cleaned or None


def config(path):
    raw = path.read_bytes()
    protocol = json.loads(raw)
    if protocol["schema"] != 1:
        raise ValueError("unsupported protocol schema")
    return protocol, sha256(raw).hexdigest()


def protocol_definition_sha256(protocol):
    definition = {key: value for key, value in protocol.items() if key not in {"status", "preflight"}}
    return sha256(json.dumps(definition, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def resolve_cell_arms(protocol, scene, level, speed):
    scene_arms = protocol.get("scene_arms", {})
    for key in (f"{scene}/{level}/{speed}", f"{scene}/{level}", scene):
        if scene_arms.get(key) is not None:
            return tuple(scene_arms[key])
    return tuple(protocol.get("main_arms", MAIN_ARMS))


def cases(protocol, digest, phase, *, allow_draft=False):
    if phase == "formal" and protocol["status"] != "frozen" and not allow_draft:
        raise ValueError("formal runs require the protocol frozen after real Gazebo preflight")
    if phase == "preflight":
        specs = []
        for entry in protocol["preflight_cases"]:
            if len(entry) == 4:
                scene, level, speed, route_override = entry
            else:
                scene, level, speed = entry
                route_override = None
            specs.append((scene, level, speed, 1, route_override))
    elif "formal_cells" in protocol:
        specs = [(scene, level, speed, int(count), None)
                 for scene, level, speed, count in protocol["formal_cells"]]
    else:
        default_count = int(protocol["formal_pairs_per_cell"])
        specs = [(scene, level, speed, default_count, None)
                 for scene, levels in protocol["scenes"].items()
                 for level in levels for speed in protocol["speed_caps_mps"]]
    ablations = tuple(protocol.get("ablations", ABLATIONS))
    next_seed = protocol["formal_first_seed"]
    for cell_index, (scene, level, speed, count, route_override) in enumerate(specs):
        cell_main = resolve_cell_arms(protocol, scene, level, speed)
        for index in range(count):
            if phase == "formal":
                seed = next_seed
                next_seed += 1
            else:
                seed = protocol["preflight_seed"] + (cell_index if route_override is not None else 0)
            base_route = resolve_route(protocol, scene, index=index, route_override=route_override)
            base_fault = dict(protocol["scenes"][scene][level])
            perturbation = resolve_perturbation(protocol, scene, level, base_route)
            if phase == "preflight" and protocol.get("perturb_preflight") is False:
                perturbation = None
            # Strip config-only perturbation blocks from the materialized fault/route before realization.
            plant_mismatch = validate_plant_mismatch(base_fault.pop("plant_mismatch", None))
            base_fault.pop("perturbation", None)
            base_route_clean = {k: v for k, v in base_route.items() if k != "perturbation"}
            realization = None
            if perturbation:
                from routes import realize_route_and_fault

                route, fault, realization = realize_route_and_fault(
                    base_route_clean,
                    base_fault,
                    perturbation,
                    seed=seed,
                    scene=scene,
                    level=level,
                    speed=speed,
                    speed_cap_mps=protocol["speed_caps_mps"][speed],
                    calibration=protocol["calibration"],
                )
            else:
                route, fault = base_route_clean, base_fault
            arms = cell_main if (index + cell_index) % 2 == 0 else cell_main[::-1]
            if [scene, level, speed] == protocol["primary"]:
                arms = tuple(dict.fromkeys([*arms, *ablations]))
            pair = f"{scene}-{level}-{speed}-{seed}"
            for order, arm in enumerate(arms, 1):
                treatment = protocol["arms"][arm]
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
                       **({"plant_mismatch": plant_mismatch} if plant_mismatch else {}),
                       **({"realization": realization} if realization is not None else {}),
                       **({"repeat_for_reset": True} if case_id == protocol.get("repeat_for_reset") else {})}
