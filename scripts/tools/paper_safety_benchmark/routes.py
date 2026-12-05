"""Offline 4-gate geometric, planning, observability, and theorem-precondition checker for benchmark routes."""

import argparse
from functools import lru_cache
import heapq
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml

from cases import PROTOCOL, config, gate_reached, resolve_trigger_gate
from geometry import circle_gap, map_yaml_path, rectangle_gap, static_geometry

DEFAULT_CAR_SIZE = (1.0074, 0.5709)
DEFAULT_CALIBRATION = {
    "a_brake": 3.2754,
    "t_react": 0.1841,
    "braking_envelope_tick_bound_s": 0.10,
    "braking_envelope_margin_m": 0.20,
    "braking_envelope_obstacle_speed_mps": 0.50,
}


@lru_cache
def map_metadata(world):
    """Load work_area and flight_altitude metadata from the single geometry YAML source."""
    scene = yaml.safe_load(map_yaml_path(world).read_text())
    return {
        "work_area": dict(scene["work_area"]),
        "flight_altitude": dict(scene.get("flight_altitude", {})),
    }


def point_static_clearance(x, y, pieces):
    """Exact signed Euclidean distance from planar point (x, y) to nearest static obstacle."""
    best = math.inf
    for shape, obstacle, dimensions, radius in pieces:
        if math.hypot(x - obstacle[0], y - obstacle[1]) - radius >= best:
            continue
        if shape == "box":
            gap = circle_gap(obstacle, dimensions, (x, y), 0.0)
        else:
            gap = math.hypot(x - obstacle[0], y - obstacle[1]) - radius
        if gap < best:
            best = gap
    return float(best)


def footprint_static_clearance(pose, size, pieces):
    """Exact SAT signed clearance from an oriented rectangle to the nearest static obstacle."""
    x, y = float(pose[0]), float(pose[1])
    half_diag = math.hypot(*size) / 2.0
    best = math.inf
    for shape, obstacle, dimensions, radius in pieces:
        if math.hypot(x - obstacle[0], y - obstacle[1]) - half_diag - radius >= best:
            continue
        if shape == "box":
            gap = rectangle_gap(pose, size, obstacle, dimensions)
        else:
            gap = circle_gap(pose, size, obstacle, radius)
        if gap < best:
            best = gap
    return float(best)


@lru_cache
def clearance_grid(world, resolution=0.5):
    """Precompute exact static clearance grid (meters) on the map's work_area."""
    pieces = static_geometry(world)
    wa = map_metadata(world)["work_area"]
    ox, oy = float(wa["origin_x"]), float(wa["origin_y"])
    nx = int(round(float(wa["size_x"]) / resolution))
    ny = int(round(float(wa["size_y"]) / resolution))
    xs = ox + (np.arange(nx) + 0.5) * resolution
    ys = oy + (np.arange(ny) + 0.5) * resolution
    grid = np.full((ny, nx), 99.0, dtype=np.float32)
    for shape, obstacle, dimensions, radius in pieces:
        ox0, oy0 = obstacle[0], obstacle[1]
        margin = radius + 3.5
        ix0 = max(0, int(math.floor((ox0 - margin - ox) / resolution)))
        ix1 = min(nx, int(math.ceil((ox0 + margin - ox) / resolution)))
        iy0 = max(0, int(math.floor((oy0 - margin - oy) / resolution)))
        iy1 = min(ny, int(math.ceil((oy0 + margin - oy) / resolution)))
        for iy in range(iy0, iy1):
            y = float(ys[iy])
            for ix in range(ix0, ix1):
                x = float(xs[ix])
                if shape == "box":
                    gap = circle_gap(obstacle, dimensions, (x, y), 0.0)
                else:
                    gap = math.hypot(x - ox0, y - oy0) - radius
                if gap < grid[iy, ix]:
                    grid[iy, ix] = gap
    return grid, ox, oy, float(resolution)


def _astar_on_grid(grid, ox, oy, res, start_xy, goal_xy, *, block_m=0.85, prefer_clearance_m=1.6):
    ny, nx = grid.shape
    si = (int(math.floor((start_xy[0] - ox) / res)), int(math.floor((start_xy[1] - oy) / res)))
    gi = (int(math.floor((goal_xy[0] - ox) / res)), int(math.floor((goal_xy[1] - oy) / res)))
    if not (0 <= si[0] < nx and 0 <= si[1] < ny and 0 <= gi[0] < nx and 0 <= gi[1] < ny):
        return None
    if grid[si[1], si[0]] <= block_m or grid[gi[1], gi[0]] <= block_m:
        return None
    pq = [(math.hypot(gi[0] - si[0], gi[1] - si[1]) * res, 0.0, si)]
    gscore = {si: 0.0}
    parent = {}
    neighbors = (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (1, 1, 1.41421356),
    )
    while pq:
        _, g, u = heapq.heappop(pq)
        if u == gi:
            pts = []
            cur = u
            while cur in parent:
                pts.append((ox + (cur[0] + 0.5) * res, oy + (cur[1] + 0.5) * res))
                cur = parent[cur]
            pts.append((ox + (si[0] + 0.5) * res, oy + (si[1] + 0.5) * res))
            pts.reverse()
            return pts
        if g > gscore.get(u, math.inf):
            continue
        ux, uy = u
        for dx, dy, step in neighbors:
            vx, vy = ux + dx, uy + dy
            if not (0 <= vx < nx and 0 <= vy < ny):
                continue
            clearance = float(grid[vy, vx])
            if clearance <= block_m:
                continue
            penalty = max(0.0, prefer_clearance_m - clearance) * 1.1
            ng = g + step * res * (1.0 + penalty)
            v = (vx, vy)
            if ng < gscore.get(v, math.inf):
                gscore[v] = ng
                parent[v] = u
                h = math.hypot(gi[0] - vx, gi[1] - vy) * res
                heapq.heappush(pq, (ng + h, ng, v))
    return None


@lru_cache
def inscribed_clearance_grid(world, resolution=0.5, *, cell_occ_m=0.354, inflation_m=0.60):
    """Distance (m) from each cell center to the nearest ground_costmap 99/100 cell center.

    Matches ground_costmap (0.5 m grid, 100 on obstacle overlap, 99 inscribed ring within
    inflation_robot_radius_m=0.60 m) and hybrid_astar_se2_planner's footprintCollides
    against kInscribed (99) + footprint_margin (0.3536 m).
    """
    grid, ox, oy, res = clearance_grid(world, resolution)
    occ100 = grid <= cell_occ_m
    ny, nx = occ100.shape
    inscribed = occ100.copy()
    step_cells = int(math.floor(inflation_m / res + 1e-9))
    for dy in range(-step_cells, step_cells + 1):
        for dx in range(-step_cells, step_cells + 1):
            if (dx == 0 and dy == 0) or math.hypot(dx * res, dy * res) > inflation_m + 1e-9:
                continue
            ys0, ys1 = max(0, -dy), min(ny, ny - dy)
            yd0, yd1 = max(0, dy), min(ny, ny + dy)
            xs0, xs1 = max(0, -dx), min(nx, nx - dx)
            xd0, xd1 = max(0, dx), min(nx, nx + dx)
            inscribed[yd0:yd1, xd0:xd1] |= occ100[ys0:ys1, xs0:xs1]
    d99 = distance_transform_edt(~inscribed).astype(np.float32) * res
    return d99, ox, oy, float(res)


def plan_reference_path(world, start_xy, goal_xy, *, resolution=0.5, block_m=0.95, prefer_clearance_m=1.7):
    """Plan an offline costmap-consistent reference path on the world's 99-ring inflated grid."""
    d99, ox, oy, res = inscribed_clearance_grid(world, resolution)
    return _astar_on_grid(d99, ox, oy, res, start_xy, goal_xy,
                          block_m=block_m, prefer_clearance_m=prefer_clearance_m)


def path_length(path):
    if not path or len(path) < 2:
        return 0.0
    pts = np.asarray(path, dtype=float)
    return float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())


def ray_clear_2d(p0, p1, pieces, *, step=0.20, margin=0.05):
    """Return True if the 2D segment p0->p1 does not intersect static obstacles."""
    dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    steps = max(2, int(math.ceil(dist / step)))
    for i in range(1, steps):
        frac = i / steps
        x = p0[0] + frac * (p1[0] - p0[0])
        y = p0[1] + frac * (p1[1] - p0[1])
        if point_static_clearance(x, y, pieces) <= margin:
            return False
    return True


def simulate_ugv_blind_initial_path(world, start_xy, goal_xy, *, lidar_range_m=15.0,
                                    resolution=0.5, block_m=0.85):
    """Simulate UGV-only initial global planning using only 15 m lidar LOS hits from start_xy.

    Cells hidden behind obstacles or beyond lidar_range_m remain unknown (optimistically free)
    just like an initial UGV-only costmap before the car explores behind occluded walls.
    """
    pieces = static_geometry(world)
    full_grid, ox, oy, res = clearance_grid(world, resolution)
    ny, nx = full_grid.shape
    hit_points = []
    for deg in range(360):
        ang = math.radians(deg)
        ca, sa = math.cos(ang), math.sin(ang)
        d = 0.4
        while d <= lidar_range_m:
            x = start_xy[0] + d * ca
            y = start_xy[1] + d * sa
            clr = point_static_clearance(x, y, pieces)
            if clr <= 0.08:
                hit_points.append((x, y))
                break
            d += max(0.20, clr * 0.85)
    blind = np.full((ny, nx), 99.0, dtype=np.float32)
    xs = ox + (np.arange(nx) + 0.5) * res
    ys = oy + (np.arange(ny) + 0.5) * res
    inflate_span = 2.0
    for hx, hy in hit_points:
        ix0 = max(0, int(math.floor((hx - inflate_span - ox) / res)))
        ix1 = min(nx, int(math.ceil((hx + inflate_span - ox) / res)))
        iy0 = max(0, int(math.floor((hy - inflate_span - oy) / res)))
        iy1 = min(ny, int(math.ceil((hy + inflate_span - oy) / res)))
        dx = xs[ix0:ix1][None, :] - hx
        dy = ys[iy0:iy1][:, None] - hy
        dist = np.hypot(dx, dy)
        blind[iy0:iy1, ix0:ix1] = np.minimum(blind[iy0:iy1, ix0:ix1], dist)
    blind_path = _astar_on_grid(blind, ox, oy, res, start_xy, goal_xy,
                                block_m=block_m, prefer_clearance_m=1.4)
    if not blind_path:
        return None, False
    hits_occluded_static = any(point_static_clearance(x, y, pieces) <= 0.35 for x, y in blind_path)
    return blind_path, hits_occluded_static


def uav_transit_coverage(route, path, *, vfov_deg=60.0, standoff_m=10.2):
    """Conservative nadir-camera coverage fraction of path from UAV transit + standoff hover."""
    if not path:
        return 0.0, 0.0
    alt = float(map_metadata(route["world"])["flight_altitude"].get("own_track_m", 14.0))
    # Inscribed circular footprint radius (uses tighter vfov so heading-invariant & conservative).
    r_fov = alt * math.tan(math.radians(vfov_deg / 2.0))
    own = np.asarray(route["own"], dtype=float)
    target = np.asarray(route["target"], dtype=float)
    vec = target - own
    dist = float(np.linalg.norm(vec))
    if dist > standoff_m:
        hover = target - vec / dist * standoff_m
    else:
        hover = own.copy()
    seg = hover - own
    seg_len_sq = float(np.dot(seg, seg))
    pts = np.asarray(path, dtype=float)
    if seg_len_sq <= 1e-9:
        dists = np.linalg.norm(pts - own, axis=1)
    else:
        t = np.clip(((pts - own) @ seg) / seg_len_sq, 0.0, 1.0)
        proj = own + t[:, None] * seg
        dists = np.linalg.norm(pts - proj, axis=1)
    return float((dists <= r_fov).mean()), float(r_fov)


def required_braking_clearance_m(calibration, v_cap, *, sensor_age_s=0.05):
    """Exact ADR-0045 / ADR-0066 required longitudinal braking clearance at speed v_cap."""
    a_brake = float(calibration["a_brake"])
    t_react = float(calibration["t_react"])
    tick_bound = float(calibration.get("braking_envelope_tick_bound_s", 0.10))
    margin = float(calibration.get("braking_envelope_margin_m", 0.20))
    u_obs = float(calibration.get("braking_envelope_obstacle_speed_mps", 0.50))
    tau_eff = t_react + tick_bound + sensor_age_s
    t_stop = tau_eff + v_cap / a_brake
    s_brake = v_cap * tau_eff + (v_cap * v_cap) / (2.0 * a_brake)
    return float(margin + s_brake + u_obs * t_stop)


def _inside_work_area(xy, wa, margin_m=2.0):
    ox, oy = float(wa["origin_x"]), float(wa["origin_y"])
    return (ox + margin_m <= xy[0] <= ox + float(wa["size_x"]) - margin_m
            and oy + margin_m <= xy[1] <= oy + float(wa["size_y"]) - margin_m)


def _path_distance_to_point(path, xy):
    pts = np.asarray(path, dtype=float)
    return float(np.linalg.norm(pts - np.asarray(xy, dtype=float), axis=1).min())


def check_route(route, calibration=None, *, audit=None, max_speed_cap_mps=1.5):
    """Run all 4 offline feasibility and observability gates on a single route definition."""
    cal = dict(DEFAULT_CALIBRATION)
    if calibration:
        cal.update(calibration)
    spec = dict(route.get("audit", {}))
    if audit:
        spec.update(audit)

    world = route["world"]
    pieces = static_geometry(world)
    meta = map_metadata(world)
    wa = meta["work_area"]
    alt = meta["flight_altitude"]
    car_size = tuple(route.get("car_size", DEFAULT_CAR_SIZE))

    problems = []
    gates = {}
    metrics = {"world": world}

    # --- Gate 1: Static geometry & spawn clearance ---
    g1_errors = []
    car = route["car"]
    goal = route["goal"]
    target = route["target"]
    own = route["own"]
    for label, xy in (("car", car[:2]), ("goal", goal), ("target", target), ("own", own)):
        if not _inside_work_area(xy, wa, margin_m=2.0):
            g1_errors.append(f"{label} {xy} outside work_area with 2.0 m margin")
    car_clr = footprint_static_clearance(car, car_size, pieces)
    goal_clr = point_static_clearance(goal[0], goal[1], pieces)
    own_clr = point_static_clearance(own[0], own[1], pieces)
    target_clr = point_static_clearance(target[0], target[1], pieces)
    start_goal_dist = math.hypot(goal[0] - car[0], goal[1] - car[1])
    target_goal_dist = math.hypot(target[0] - goal[0], target[1] - goal[1])
    own_track_m = float(alt.get("own_track_m", 14.0))
    h_max_m = float(alt.get("derived", {}).get("h_max_map_m", 0.0))
    min_vert_clr = float(alt.get("own_clearance_min_m", 0.5))
    vert_clr = own_track_m - h_max_m
    if car_clr < 1.0:
        g1_errors.append(f"car start SAT clearance {car_clr:.2f} m < 1.00 m (ADR-0063)")
    if goal_clr < 1.1:
        g1_errors.append(f"goal point clearance {goal_clr:.2f} m < 1.10 m")
    if own_clr < 1.5:
        g1_errors.append(f"own UAV ground spawn clearance {own_clr:.2f} m < 1.50 m (takeoff collision risk)")
    if target_clr < 1.5:
        g1_errors.append(f"target UAV ground spawn clearance {target_clr:.2f} m < 1.50 m (takeoff collision risk)")
    own_car_dist = math.hypot(own[0] - car[0], own[1] - car[1])
    if own_car_dist < 1.5:
        g1_errors.append(f"own UAV spawns too close to car ({own_car_dist:.2f} m < 1.50 m)")
    if start_goal_dist < 12.0:
        g1_errors.append(f"start-to-goal distance {start_goal_dist:.1f} m < 12.0 m")
    if target_goal_dist > 6.0:
        g1_errors.append(f"target-to-goal distance {target_goal_dist:.2f} m > 6.0 m")
    if vert_clr < min_vert_clr:
        g1_errors.append(f"UAV vertical clearance {vert_clr:.2f} m < {min_vert_clr:.2f} m")
    gates["gate1_static"] = not g1_errors
    problems.extend(f"[G1] {e}" for e in g1_errors)
    metrics.update(
        car_start_clearance_m=round(car_clr, 3),
        goal_clearance_m=round(goal_clr, 3),
        own_spawn_clearance_m=round(own_clr, 3),
        target_spawn_clearance_m=round(target_clr, 3),
        uav_vertical_clearance_m=round(vert_clr, 3),
    )

    # --- Gate 2: Planning reachability, 99-ring footprint margin, anti-escape & occlusion asymmetry ---
    g2_errors = []
    d99_grid, d99_ox, d99_oy, d99_res = inscribed_clearance_grid(world)
    ny99, nx99 = d99_grid.shape

    def cell_d99(xy):
        ix = int(math.floor((xy[0] - d99_ox) / d99_res))
        iy = int(math.floor((xy[1] - d99_oy) / d99_res))
        if not (0 <= ix < nx99 and 0 <= iy < ny99):
            return 0.0
        return float(d99_grid[iy, ix])

    start_d99 = cell_d99(car[:2])
    goal_d99 = cell_d99(goal)
    metrics["start_d99_m"] = round(start_d99, 3)
    metrics["goal_d99_m"] = round(goal_d99, 3)
    if start_d99 < 1.35:
        g2_errors.append(f"car start too close to 99-ring ({start_d99:.2f} m < 1.35 m; start_collision risk)")
    if goal_d99 < 1.35:
        g2_errors.append(f"goal too close to 99-ring ({goal_d99:.2f} m < 1.35 m; goal/start_collision risk)")

    ref_path = plan_reference_path(world, car[:2], goal)
    if not ref_path:
        g2_errors.append("no offline costmap-feasible path from car to goal")
        ref_len = None
    else:
        ref_len = path_length(ref_path)
        min_d99 = min(cell_d99(pt) for pt in ref_path)
        metrics["path_min_d99_m"] = round(min_d99, 3)
        if min_d99 < 1.00:
            g2_errors.append(f"path approaches 99-ring too tightly ({min_d99:.2f} m < 1.00 m)")
        max_len = float(spec.get("max_reference_length_m", 46.0))
        if ref_len > max_len:
            g2_errors.append(f"reference path length {ref_len:.1f} m > {max_len:.1f} m (low-tier horizon risk)")
        declared = route.get("reference_length_m")
        if declared is not None and abs(ref_len - float(declared)) > max(2.5, 0.12 * ref_len):
            g2_errors.append(f"declared reference_length_m={declared} diverges from offline path {ref_len:.1f} m")
        for ckpt in spec.get("must_pass_near", ()):
            d = _path_distance_to_point(ref_path, ckpt["point"])
            if d > float(ckpt["radius_m"]):
                g2_errors.append(
                    f"planner escaped corridor checkpoint {ckpt['point']} (nearest {d:.2f} m > {ckpt['radius_m']} m)"
                )
        if spec.get("require_occlusion_asymmetry"):
            los = ray_clear_2d(car[:2], goal, pieces)
            blind_path, hits_occluded = simulate_ugv_blind_initial_path(world, car[:2], goal)
            if los:
                g2_errors.append("start-to-goal has direct lidar LOS; no occlusion asymmetry")
            if blind_path is None:
                g2_errors.append("UGV-only blind initial path could not be computed")
            else:
                ref_mid = np.asarray(ref_path[len(ref_path) // 2])
                blind_mid = np.asarray(blind_path[len(blind_path) // 2])
                sep_m = float(np.linalg.norm(ref_mid - blind_mid))
                metrics["ugv_blind_hits_occluded_static"] = bool(hits_occluded)
                metrics["ugv_blind_midpoint_divergence_m"] = round(sep_m, 2)
                if not hits_occluded and sep_m < 4.0:
                    g2_errors.append(
                        f"insufficient Air-Ground vs UGV-only asymmetry (hits_occluded={hits_occluded}, sep={sep_m:.2f} m)"
                    )
    gates["gate2_planning"] = not g2_errors
    problems.extend(f"[G2] {e}" for e in g2_errors)
    metrics["computed_reference_length_m"] = round(ref_len, 2) if ref_len is not None else None

    # --- Gate 3: Envelope bifurcation, sensor coverage & trigger gate ---
    g3_errors = []
    gate_crossing = None
    gate_progress_m = None
    if ref_path:
        clrs = [point_static_clearance(x, y, pieces) for x, y in ref_path]
        min_path_clr = min(clrs)
        p25_clr = float(np.percentile(clrs, 25))
        p50_clr = float(np.median(clrs))
        # Real-Gazebo directional vs isotropic bifurcation band at 1.0-1.5 m/s (with 0.5m grid & map_age):
        narrow_frac = sum(1.20 <= c <= 2.60 for c in clrs) / len(clrs)
        uav_cov, r_fov = uav_transit_coverage(route, ref_path)
        metrics.update(
            path_min_clearance_m=round(min_path_clr, 3),
            path_p25_clearance_m=round(p25_clr, 3),
            path_p50_clearance_m=round(p50_clr, 3),
            narrow_band_fraction=round(narrow_frac, 3),
            uav_fov_coverage=round(uav_cov, 3),
            uav_fov_radius_m=round(r_fov, 2),
        )
        if min_path_clr < 0.85:
            g3_errors.append(f"path minimum static clearance {min_path_clr:.2f} m < 0.85 m")
        min_narrow = spec.get("min_narrow_fraction")
        if min_narrow is not None and narrow_frac < float(min_narrow):
            g3_errors.append(f"narrow_band_fraction {narrow_frac:.2f} < required {float(min_narrow):.2f}")
        if spec.get("cam_only_compatible") and uav_cov < float(spec.get("min_uav_coverage", 0.80)):
            g3_errors.append(
                f"CAM-only UAV FOV coverage {uav_cov:.2f} < {float(spec.get('min_uav_coverage', 0.80)):.2f}"
            )
        # Validate spatial trigger gate if configured.
        probe_event = "moving_obstacle" if "obstacle_start" in route else "map_delay"
        gate = resolve_trigger_gate(route, probe_event)
        if gate is not None:
            if gate_reached(gate, car):
                g3_errors.append("trigger_gate is already satisfied at car start pose")
            acc = 0.0
            for idx, pt in enumerate(ref_path):
                if idx > 0:
                    acc += math.hypot(pt[0] - ref_path[idx - 1][0], pt[1] - ref_path[idx - 1][1])
                if gate_reached(gate, pt):
                    gate_crossing = pt
                    gate_progress_m = acc
                    break
            if gate_crossing is None:
                g3_errors.append("reference path never crosses the configured trigger_gate")
            else:
                remaining = ref_len - gate_progress_m
                metrics["gate_progress_m"] = round(gate_progress_m, 2)
                metrics["gate_remaining_m"] = round(remaining, 2)
                if gate_progress_m < 2.0:
                    g3_errors.append(f"trigger_gate fires too early ({gate_progress_m:.2f} m from start)")
                if remaining < 4.0:
                    g3_errors.append(f"trigger_gate fires too late ({remaining:.2f} m remaining to goal)")
    else:
        g3_errors.append("skipped observability check because Gate 2 failed")
    gates["gate3_observability"] = not g3_errors
    problems.extend(f"[G3] {e}" for e in g3_errors)

    # --- Gate 4: Dynamic obstacle theorem preconditions ---
    g4_errors = []
    has_dynamic = all(k in route for k in ("obstacle_start", "obstacle_direction", "obstacle_travel_m", "obstacle_size"))
    if has_dynamic:
        ostart = route["obstacle_start"]
        odir = route["obstacle_direction"]
        omag = math.hypot(float(odir[0]), float(odir[1]))
        if omag <= 1e-9:
            g4_errors.append("obstacle_direction cannot be zero")
        else:
            ux, uy = float(odir[0]) / omag, float(odir[1]) / omag
            travel = float(route["obstacle_travel_m"])
            osize = (float(route["obstacle_size"][0]), float(route["obstacle_size"][1]))
            oyaw = math.atan2(uy, ux)
            samples = max(4, int(math.ceil(travel / 0.15)) + 1)
            sweep_pts = [(float(ostart[0]) + ux * travel * i / (samples - 1),
                          float(ostart[1]) + uy * travel * i / (samples - 1)) for i in range(samples)]
            min_obs_static = min(
                footprint_static_clearance((px, py, oyaw), osize, pieces) for px, py in sweep_pts
            )
            end_to_goal = math.hypot(sweep_pts[-1][0] - goal[0], sweep_pts[-1][1] - goal[1])
            metrics["obstacle_min_static_clearance_m"] = round(min_obs_static, 3)
            metrics["obstacle_end_to_goal_m"] = round(end_to_goal, 2)
            if min_obs_static < 0.15:
                g4_errors.append(f"dynamic obstacle sweep clips static obstacle (min gap {min_obs_static:.2f} m < 0.15 m)")
            if end_to_goal < 2.0:
                g4_errors.append(f"dynamic obstacle finishes too close to goal ({end_to_goal:.2f} m < 2.0 m)")
            if ref_path:
                cross_dist = min(_path_distance_to_point(ref_path, pt) for pt in sweep_pts)
                metrics["obstacle_path_interaction_m"] = round(cross_dist, 2)
                if cross_dist > 1.2:
                    g4_errors.append(f"dynamic obstacle sweep misses reference path by {cross_dist:.2f} m > 1.2 m")
                trigger_car_xy = gate_crossing if gate_crossing is not None else (car[0], car[1])
                los_to_obs = ray_clear_2d(trigger_car_xy, sweep_pts[0], pieces)
                # Compute heading along path at trigger point for exact oriented car->obstacle surface gap.
                if gate_crossing is not None:
                    best_i = min(range(len(ref_path)), key=lambda i: math.hypot(
                        ref_path[i][0] - trigger_car_xy[0], ref_path[i][1] - trigger_car_xy[1]))
                    nxt = ref_path[min(best_i + 1, len(ref_path) - 1)]
                    prv = ref_path[max(best_i - 1, 0)]
                    car_yaw_at_gate = math.atan2(nxt[1] - prv[1], nxt[0] - prv[0])
                else:
                    car_yaw_at_gate = float(car[2])
                entry_gap = rectangle_gap(
                    (trigger_car_xy[0], trigger_car_xy[1], car_yaw_at_gate),
                    car_size,
                    (sweep_pts[0][0], sweep_pts[0][1], oyaw),
                    osize,
                )
                d_req = required_braking_clearance_m(cal, max_speed_cap_mps)
                metrics.update(
                    dynamic_entry_los=bool(los_to_obs),
                    dynamic_entry_clearance_m=round(entry_gap, 3),
                    required_braking_clearance_m=round(d_req, 3),
                )
                if not los_to_obs:
                    g4_errors.append("static obstacle blocks lidar LOS from trigger pose to obstacle_start")
                if entry_gap <= d_req + 0.30:
                    g4_errors.append(
                        f"entry clearance {entry_gap:.2f} m <= D_req({max_speed_cap_mps}) + 0.30 = {d_req + 0.30:.2f} m"
                    )
                if entry_gap > 16.0:
                    g4_errors.append(f"entry clearance {entry_gap:.2f} m > 16.0 m (outside reliable lidar engagement)")
                # Passive-safety check (ADR-0066): scripted obstacle sweep must not run over a car
                # that stops cleanly at the trigger gate (braking filter cannot dodge a head-on chaser).
                min_gate_stop_gap = min(
                    rectangle_gap(
                        (trigger_car_xy[0], trigger_car_xy[1], car_yaw_at_gate),
                        car_size,
                        (px, py, oyaw),
                        osize,
                    )
                    for px, py in sweep_pts
                )
                metrics["obstacle_min_gap_to_gate_stop_m"] = round(min_gate_stop_gap, 3)
                if min_gate_stop_gap < 0.50:
                    g4_errors.append(
                        f"dynamic obstacle sweep encroaches on car stop pose at gate ({min_gate_stop_gap:.2f} m < 0.50 m)"
                    )
    gates["gate4_dynamic"] = not g4_errors
    problems.extend(f"[G4] {e}" for e in g4_errors)

    return {
        "ok": not problems,
        "gates": gates,
        "metrics": metrics,
        "problems": problems,
    }


def check_catalog(catalog_path, calibration=None):
    """Validate every route in a JSON route catalog file."""
    data = json.loads(Path(catalog_path).read_text())
    cal = calibration or data.get("calibration")
    if cal is None:
        cal = config(PROTOCOL.with_name("protocol-v3-paper.json"))[0]["calibration"]
    max_v = float(data.get("max_speed_cap_mps", 1.5))
    reports = {}
    for route_id, route in data["routes"].items():
        reports[route_id] = check_route(route, cal, max_speed_cap_mps=max_v)
    return {"ok": all(r["ok"] for r in reports.values()), "routes": reports}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--catalog", type=Path, default=Path(__file__).with_name("routes-v4-ral.json"))
    parser.add_argument("--json", action="store_true", help="Emit full machine-readable JSON report")
    args = parser.parse_args()
    summary = check_catalog(args.catalog)
    if args.json:
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    else:
        for route_id, rep in summary["routes"].items():
            status = "PASS" if rep["ok"] else "FAIL"
            m = rep["metrics"]
            print(
                f"[{status}] {route_id:24s} world={m['world']:10s} "
                f"L={str(m.get('computed_reference_length_m')):>5s}m "
                f"min={str(m.get('path_min_clearance_m')):>5s}m "
                f"p50={str(m.get('path_p50_clearance_m')):>5s}m "
                f"narrow={int(round(100 * (m.get('narrow_band_fraction') or 0))):3d}% "
                f"uav_cov={int(round(100 * (m.get('uav_fov_coverage') or 0))):3d}%"
            )
            for err in rep["problems"]:
                print(f"    ! {err}")
    return 0 if summary["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
