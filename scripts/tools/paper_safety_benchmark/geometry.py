"""Signed planar separation for the benchmark's Gazebo collision geometry."""

from functools import lru_cache
import math
import os
from pathlib import Path
import sys

import numpy as np
import yaml

from cases import ROOT


def rectangle_gap(pose, size, other, other_size):
    """Signed footprint separation, using Euclidean distance when disjoint."""
    def corners(position, dimensions):
        x, y, yaw = position
        a, b = (dimension / 2 for dimension in dimensions)
        axes = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
        return np.array([[a, b], [-a, b], [-a, -b], [a, -b]]) @ axes + [x, y], axes

    a, ax = corners(pose, size)
    b, bx = corners(other, other_size)
    axes = np.vstack((ax, bx))
    pa, pb = a @ axes.T, b @ axes.T
    gap = np.maximum(pa.min(0) - pb.max(0), pb.min(0) - pa.max(0)).max()
    if gap <= 0:
        return float(gap)

    def vertex_edge(vertices, polygon):
        edges = np.roll(polygon, -1, axis=0) - polygon
        offsets = vertices[:, None, :] - polygon
        fraction = np.clip((offsets * edges).sum(-1) / (edges * edges).sum(-1), 0, 1)
        return np.linalg.norm(offsets - fraction[..., None] * edges, axis=-1).min()

    return float(min(vertex_edge(a, b), vertex_edge(b, a)))


def circle_gap(pose, size, center, radius):
    x, y, yaw = pose
    dx, dy = center[0] - x, center[1] - y
    local = [math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy]
    u, v = (abs(coord) - side / 2 for coord, side in zip(local, size))
    return math.hypot(max(0, u), max(0, v)) + min(0, max(u, v)) - radius


def map_yaml_path(world):
    """Resolve the geometry YAML path for any registered AGC world_map."""
    sim = ROOT / "src/agc_sim"
    sys.path.insert(0, str(sim))
    try:
        from agc_sim import world_map
        _, path = world_map.geometry_path(sim, world)
    finally:
        sys.path.pop(0)
    raw_map_overrides = os.environ.get("AGC_BENCHMARK_MAP_YAML")
    if raw_map_overrides:
        if raw_map_overrides.strip().startswith("{"):
            import json
            overrides = json.loads(raw_map_overrides)
            if world in overrides:
                return Path(overrides[world])
        else:
            for item in raw_map_overrides.split(os.pathsep):
                if "=" in item:
                    key, val = item.split("=", 1)
                    if key.strip() == world:
                        return Path(val.strip())
    override = os.environ.get("AGC_BENCHMARK_YARD_YAML")
    if override and world == "yard":
        return Path(override)
    return Path(path)


@lru_cache
def static_geometry(world):
    sim = ROOT / "src/agc_sim"
    sys.path.insert(0, str(sim))
    try:
        from agc_sim import world_map
    finally:
        sys.path.pop(0)
    path = map_yaml_path(world)
    scene = yaml.safe_load(Path(path).read_text())
    pieces = []
    for model in scene["obstacles"]:
        for part in world_map.obstacle_parts(model):
            shape = world_map.obstacle_shape(part)
            sx, sy, sz = world_map.obstacle_size(part, part)
            top = float(part["z"]) + (sx if shape == "sphere" else sz / 2)
            bottom = 2 * float(part["z"]) - top
            if bottom > .6 or top < 0:
                continue
            x, y, yaw = (float(part.get(k, 0)) for k in ("x", "y", "yaw"))
            if world_map.is_composite(model):
                anchor = float(model.get("yaw", 0))
                x, y = (float(model["x"]) + math.cos(anchor) * x - math.sin(anchor) * y,
                        float(model["y"]) + math.sin(anchor) * x + math.cos(anchor) * y)
                yaw += anchor
            bound = math.hypot(sx, sy) / 2 if shape == "box" else sx
            pieces.append((shape, (x, y, yaw), (sx, sy), bound))
    return tuple(pieces)


def minimum_static_gap(poses, size, pieces):
    """Prune using bounding circles before evaluating exact footprint separation."""
    if not pieces:
        return None
    minimum = math.inf
    car_radius = math.hypot(*size) / 2
    for shape, obstacle, dimensions, radius in pieces:
        bounds = np.linalg.norm(poses[:, :2] - obstacle[:2], axis=1) - car_radius - radius
        nearest = np.argmin(bounds)
        if bounds[nearest] > minimum:
            continue
        if shape == "box":
            value = rectangle_gap(poses[nearest], size, obstacle, dimensions)
        else:
            value = circle_gap(poses[nearest], size, obstacle, radius)
        minimum = min(minimum, value)
        # Circle bounds are only for separated shapes. Intersections have signed SAT depth.
        candidate_limit = max(0.0, minimum)
        for index in np.flatnonzero(bounds <= candidate_limit):
            if index == nearest:
                continue
            if shape == "box":
                value = rectangle_gap(poses[index], size, obstacle, dimensions)
            else:
                value = circle_gap(poses[index], size, obstacle, radius)
            minimum = min(minimum, value)
    return minimum
