"""Expand a versioned protocol into ordered, repeatable episode identities."""

from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PROTOCOL = Path(__file__).with_name("protocol.json")
CAMPAIGN = ROOT / "experiments/paper-safety-benchmark"
MAIN_ARMS = ("fixed", "envelope")
ABLATIONS = ("observe", "no_release", "no_lidar_veto")
TERMINAL = {"TRACKING_SUCCESS", "MISSION_FAILED", "CAPTURE_CONFIRMED", "ABORTED", "INFRA_FAILURE"}
NS = 1_000_000_000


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
        cells = protocol["preflight_cases"]
    else:
        cells = [(scene, level, speed) for scene, levels in protocol["scenes"].items()
                 for level in levels for speed in protocol["speed_caps_mps"]]
    count = protocol["formal_pairs_per_cell"] if phase == "formal" else 1
    for cell_index, (scene, level, speed) in enumerate(cells):
        route = {**protocol["route"], **protocol.get("scene_routes", {}).get(scene, {})}
        for index in range(count):
            seed = (protocol["formal_first_seed"] + cell_index * count + index
                    if phase == "formal" else protocol["preflight_seed"])
            arms = MAIN_ARMS if (index + cell_index) % 2 == 0 else MAIN_ARMS[::-1]
            if [scene, level, speed] == protocol["primary"]:
                arms += ABLATIONS
            pair = f"{scene}-{level}-{speed}-{seed}"
            for order, arm in enumerate(arms, 1):
                case_id = f"{pair}-{arm}"
                yield {"id": case_id, "pair": pair, "phase": phase,
                       "protocol_sha256": digest, "scene": scene, "level": level, "speed": speed,
                       "route": route, "runtime": protocol.get("runtime"),
                       "seed": seed, "arm": arm, "order": order,
                       "treatment": protocol["arms"][arm], "fault": protocol["scenes"][scene][level],
                       "speed_cap_mps": protocol["speed_caps_mps"][speed],
                       **({"repeat_for_reset": True} if case_id == protocol.get("repeat_for_reset") else {})}
