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
    main_arms = tuple(protocol.get("main_arms", MAIN_ARMS))
    ablations = tuple(protocol.get("ablations", ABLATIONS))
    next_seed = protocol["formal_first_seed"]
    for cell_index, (scene, level, speed, count, route_override) in enumerate(specs):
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
            scene_arms = protocol.get("scene_arms", {}).get(scene)
            cell_main = tuple(scene_arms) if scene_arms is not None else main_arms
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
                       **({"realization": realization} if realization is not None else {}),
                       **({"repeat_for_reset": True} if case_id == protocol.get("repeat_for_reset") else {})}
