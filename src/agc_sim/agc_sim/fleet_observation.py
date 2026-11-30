"""Wire format for static, visual-only Gazebo fleet observer poses."""

import json
import math
import re


OBSERVER_SDF = ('<sdf version="1.9"><model name="agc_observer"><static>true</static>'
                '<link name="body"><visual name="body">'
                '<geometry><box><size>0.30 0.30 0.08</size></box></geometry>'
                '<material><ambient>0.15 0.7 1 1</ambient><diffuse>0.15 0.7 1 1</diffuse>'
                '</material></visual></link></model></sdf>')


def observer_spawns(raw):
    """Re-validate at the world launch boundary; only non-colliding static markers."""
    try:
        rows = json.loads(raw)
    except (TypeError, ValueError) as exc:
        raise RuntimeError('fleet_observer_spawns must be a JSON list') from exc
    if not isinstance(rows, list) or len(rows) > 1:
        raise RuntimeError('world supports at most one kinematic fleet observer')
    for row in rows:
        if (not isinstance(row, dict) or set(row) != {'model', 'x', 'y', 'z', 'yaw'}
                or not isinstance(row['model'], str)
                or not re.fullmatch(r'agc_observer_[A-Za-z][A-Za-z0-9_]*', row['model'], re.ASCII)):
            raise RuntimeError('malformed fleet observer model/pose')
        try:
            valid_pose = all(type(row[k]) in (int, float) and math.isfinite(row[k])
                             for k in ('x', 'y', 'z', 'yaw')) and row['z'] >= 0
        except OverflowError:
            valid_pose = False
        if not valid_pose:
            raise RuntimeError('fleet observer pose must be finite and above the ground')
    return rows
