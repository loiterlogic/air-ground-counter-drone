import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_scene_geometry as geometry  # noqa: E402
from agc_sim import world_map  # noqa: E402


def test_compound_part_offset_rotates_with_model():
    obstacle = {
        'id': 'rotated', 'x': 10.0, 'y': 20.0, 'z': 0.0, 'yaw': math.pi / 2,
        'parts': [{'x': 3.0, 'y': 2.0, 'size': [2.0, 1.0, 1.0]}],
    }
    part = world_map.obstacle_parts(obstacle)[0]
    polygon = geometry._part_h_poly(part, obstacle, world_map)
    bounds = [(min(axis), max(axis)) for axis in zip(*polygon)]

    assert bounds[0] == pytest.approx((7.5, 8.5))
    assert bounds[1] == pytest.approx((22.0, 24.0))
    assert geometry._obb_clearance(8.0, 23.0, obstacle, world_map) == 0.0
    assert geometry._obb_clearance(8.0, 25.0, obstacle, world_map) == pytest.approx(1.0)
