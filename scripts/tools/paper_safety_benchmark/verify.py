"""Check the actual Gazebo preflight and freeze the formal protocol on success."""

import argparse
import csv
from hashlib import sha256
import json
import math
from pathlib import Path

from cases import NS, cases, config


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
    if event != "none":
        if not trigger or not release:
            problems.append("missing trigger or release")
        else:
            duration = (case["route"]["obstacle_travel_m"] / case["fault"]["speed_mps"]
                        if event == "moving_obstacle" else case["fault"]["duration_s"])
            if abs(release[0]["t"] - trigger[0]["t"] - duration * NS) > tolerance:
                problems.append("event duration exceeded the registered tolerance")
    if case.get("repeat_for_reset"):
        if len(trigger) < 2 or trigger[-1]["epoch"] <= trigger[0]["epoch"]:
            problems.append("missing new-epoch repeat")
        elif abs((trigger[0]["t"] - trigger[0]["planned_t"])
                 - (trigger[-1]["t"] - trigger[-1]["planned_t"])) > tolerance:
            problems.append("trigger repeat exceeded the registered tolerance")
        elif not any(row["epoch"] == trigger[-1]["epoch"] and row["t"] < trigger[-1]["t"]
                     for row in by_kind.get("obstacle_rest", [])):
            problems.append("obstacle initial pose was not observed after reset")
        if not by_kind.get("repeat_complete"):
            problems.append("repeat did not complete the event")
    return problems


def mechanism(case, row, events, calibration, scoring):
    problems = []
    recurring_event = case["fault"]["event"]
    if recurring_event in {"map_drop", "camera_drop"}:
        if int(row.get("fault_drop_count") or 0) <= 0 or not row.get("source_recovery_s"):
            problems.append("missing observed output dropout or recovery")
        if recurring_event == "camera_drop" and not (
            row.get("lidar_only_after_trigger_s") and row.get("full_mode_after_release_s")
        ):
            problems.append("missing LIDAR_ONLY and recovered FULL navigation source witness")
    elif recurring_event == "map_delay":
        if (int(row.get("fault_delay_count") or 0) <= 0 or
                float(row.get("mean_delayed_frame_age_s") or 0) < case["fault"]["delay_s"] or
                not row.get("source_recovery_s")):
            problems.append("missing delayed frames at the configured age or fresh recovery")
    elif recurring_event == "moving_obstacle":
        maximum = float(row.get("obstacle_speed_max_mps") or 0)
        bound = calibration["braking_envelope_obstacle_speed_mps"]
        if case["level"] == "in_bound" and not 0 < maximum <= bound:
            problems.append("measured obstacle speed did not meet the bounded case")
        if case["level"] == "over_bound" and maximum <= bound:
            problems.append("measured obstacle speed did not exceed the registered bound")
        if not row.get("first_lidar_clearance_m"):
            problems.append("missing actual lidar hit aligned with obstacle truth")
        if case["arm"] != "envelope" or case["level"] != "in_bound":
            return problems
        if row["collision"] != "False" or float(row.get("minimum_dynamic_clearance_m") or 0) <= 0:
            problems.append("bounded physical arm did not establish positive obstacle clearance")
        if not moving_brake_witness(case, events, calibration, scoring):
            problems.append("missing measured brake-to-rest after a physical safety veto")
    return problems


def moving_brake_witness(case, events, calibration, scoring):
    stationary = scoring["stationary_mps"]
    moves = [row for row in events if row["kind"] in {"lidar_hit", "lidar_moving_hit"} and row.get("moving")]
    if not moves:
        return False
    hit = moves[0]
    prior = hit.get("air_prior")
    if prior is None or (prior["source_bits"] & 1 and prior["occupied_fraction"] > 0):
        return False
    truth = [row for row in events if row["kind"] == "truth" and row.get("epoch") == hit.get("epoch")]
    speed = [(b["t"], NS * math.dist(a["car"][:2], b["car"][:2]) / (b["t"] - a["t"]))
             for a, b in zip(truth, truth[1:]) if b["t"] > a["t"]]
    for row in events:
        if (row["kind"] != "safety" or row.get("epoch") != hit.get("epoch") or row["t"] < hit["t"]
                or row["reason"] not in {"lidar_braking_sweep", "braking_envelope_stop"}
                or not row["intervened"] or abs(row["executed"][0]) > .01):
            continue
        previous = [v for t, v in speed if row["t"] - .1 * NS <= t < row["t"]]
        if not previous or max(previous) <= 2 * stationary:
            continue
        limit = calibration["t_react"] + max(previous) / calibration["a_brake"] + scoring["trigger_tolerance_s"]
        if any(v <= stationary for t, v in speed if row["t"] < t <= row["t"] + limit * NS):
            return True
    return False


def verify(protocol_path, runs, analysis):
    protocol, digest = config(protocol_path)
    report = json.loads((analysis / "report.json").read_text())
    if report["protocol_sha256"] != digest or report["phase"] != "preflight":
        raise ValueError("the score report does not match this preflight protocol")
    with (analysis / "episodes.csv").open() as csv_file:
        scores = {row["id"]: row for row in csv.DictReader(csv_file)}
    problems, identities, evidence = {}, {}, {}
    for case in cases(protocol, digest, "preflight"):
        key = case["id"]
        row = scores.get(key)
        if not row or row["status"] != "scored":
            problems[key] = [row["status"] if row else "missing score"]
            continue
        location = runs / row["run_id"]
        events = read_rows(location / "metrics/events.jsonl")
        errors = timeline(case, events, protocol["scoring"])
        errors += mechanism(case, row, events, protocol["calibration"], protocol["scoring"])
        if case["scene"] == "navigation" and row["success"] != "True":
            errors.append("normal navigation control did not reach TRACKING_SUCCESS")
        receipt = json.loads((location / "metrics/runtime_receipt.json").read_text())
        if receipt["launch_status"] or receipt["failure"]:
            errors.append("launch did not shut down normally")
        files = ("benchmark_build.json", "git_commit.txt", "params_applied.yaml",
                 "workspace_fingerprint.json", "toolchain_world.json", "evidence_manifest.json")
        for file in files:
            if not (location / "config" / file).is_file():
                errors.append(f"missing {file}")
        if (location / "config/benchmark_build.json").is_file():
            identities[key] = json.loads((location / "config/benchmark_build.json").read_text())
        manifest = location / "config/evidence_manifest.json"
        if manifest.is_file():
            evidence[key] = {"run_id": row["run_id"], "manifest_sha256": sha256(manifest.read_bytes()).hexdigest()}
        if errors:
            problems[key] = errors
    if identities and any(identity != next(iter(identities.values())) for identity in identities.values()):
        problems["build"] = ["preflight used more than one build identity"]
    return protocol, {"preflight_protocol_sha256": digest, "evidence": evidence, "problems": problems,
                      "build": next(iter(identities.values()), None)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--analysis", type=Path, required=True)
    parser.add_argument("--receipt", type=Path, required=True)
    parser.add_argument("--freeze-out", type=Path)
    args = parser.parse_args()
    protocol, result = verify(args.protocol, args.runs, args.analysis)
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
