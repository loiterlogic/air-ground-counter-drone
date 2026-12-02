"""Run the configured Gazebo benchmark cases serially in an isolated namespace."""

import argparse
from datetime import datetime
from hashlib import sha256
import json
import os
from pathlib import Path
from shutil import copytree
import signal
import subprocess
import sys
from time import monotonic
from uuid import uuid4
from zoneinfo import ZoneInfo

from cases import CAMPAIGN, PROTOCOL, ROOT, cases, config

sys.path.insert(0, str(ROOT / "scripts/tools"))
sys.path.insert(0, str(ROOT / "scripts/demo"))
from worker_isolation import build_unshare_command, namespace_mount_evidence


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")


def fingerprint(runtime):
    from ament_index_python.packages import get_package_prefix

    files = {}
    for package, executable in (("agc_ground", "ground_safety_filter"),
                                ("agc_ground", "hybrid_astar_se2_planner"),
                                ("agc_ground", "ground_costmap"), ("agc_task", "task_manager"),
                                ("agc_rl", "ground_policy_rl")):
        binary = Path(get_package_prefix(package)) / "lib" / package / executable
        if binary.is_file():
            files[f"{package}/{executable}"] = sha256(binary.read_bytes()).hexdigest()
    air_library = Path(get_package_prefix("agc_air")) / "lib/libagc_air_components.so"
    files["agc_air/libagc_air_components.so"] = sha256(air_library.read_bytes()).hexdigest()
    cache = (ROOT / "build/agc_ground/CMakeCache.txt").read_text()
    build_line = f'CMAKE_BUILD_TYPE:STRING={runtime["build_type"]}'
    if build_line not in cache.splitlines():
        raise RuntimeError("build does not match the protocol's CMake configuration")
    return {"build_type": runtime["build_type"], "binaries_sha256": files,
            "head": subprocess.check_output(["git", "-C", ROOT, "rev-parse", "HEAD"], text=True).strip()}


def overlay(config_dir, package, changes):
    from ament_index_python.packages import get_package_prefix
    import yaml

    prefix = Path(get_package_prefix(package))
    base = prefix / "share" / package
    layer = config_dir / ("overlay-" + package)
    marker = layer / "share/ament_index/resource_index/packages"
    marker.mkdir(parents=True)
    (marker / package).touch()
    if (prefix / "lib").is_dir():
        (layer / "lib").symlink_to(prefix / "lib", target_is_directory=True)
    share = layer / "share" / package
    (share / "config").mkdir(parents=True)
    for entry in base.iterdir():
        if entry.name == "launch":
            copytree(entry, share / entry.name, ignore=lambda _, names: {"__pycache__"} & set(names))
        elif entry.name != "config":
            (share / entry.name).symlink_to(entry)
    for entry in (base / "config").iterdir():
        target = share / "config" / entry.name
        if entry.name in changes:
            content = yaml.safe_load(entry.read_text())
            changes[entry.name](content)
            target.write_text(yaml.safe_dump(content, sort_keys=False))
        else:
            target.symlink_to(entry)
    return layer


def settings(config_dir, protocol, case):
    from record import DEPTH_RELAY, MAP_RELAY

    def ground(data):
        safety = data["ground_safety_filter"]["ros__parameters"]
        safety.update(protocol["calibration"],
                      braking_envelope_enabled=case["treatment"]["braking_envelope_enabled"])
        ablation = case["treatment"]["ablation"]
        if ablation != "none":
            safety["simulation_ablation"] = ablation
        data["ground_costmap"]["ros__parameters"]["geometry_snapshot_topic"] = MAP_RELAY
        data["hybrid_astar_se2_planner"]["ros__parameters"]["v_cap"] = case["speed_cap_mps"]

    def perception(data):
        data["nadir_projection"]["ros__parameters"]["depth_topic"] = DEPTH_RELAY

    def task(data):
        route = case["route"]
        x, y, yaw = route["car"]
        tx, ty = route["target"]
        gx, gy = route["goal"]
        data["scenes"]["paper_benchmark"] = {
            "label": "论文安全评测",
            "kind": "validation",
            "axes": {"target_motion": "static", "outcome": "tracking"},
            "expected_terminal": "TRACKING_SUCCESS",
            "world_map": route["world"],
            "params": {
                "scenario_reset": {"car_x": x, "car_y": y, "car_yaw": yaw,
                                   "target_x": tx, "target_y": ty, "spawn_randomize": False},
                "task_manager": {"goal_follow_target": False, "goal_x": gx, "goal_y": gy,
                                 "t_max_s": protocol["scoring"]["horizon_s"]},
            },
        }

    def spawn(data):
        x, y = case["route"]["own"]
        data["spawn_layout"]["own_uav"].update(x=x, y=y)

    def tracker(data):
        data["ground_policy_rl"]["ros__parameters"]["tracking"]["v_max"] = case["speed_cap_mps"]

    return [overlay(config_dir, "agc_ground", {"ground.yaml": ground}),
            overlay(config_dir, "agc_perception", {"perception.yaml": perception}),
            overlay(config_dir, "agc_task", {"scenarios.yaml": task, "spawn_layout.yaml": spawn}),
            overlay(config_dir, "agc_rl", {"rl.yaml": tracker})]


def launch_stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            return process.wait(timeout=24)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                return process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
    return process.wait()


def trial(protocol, case, timeout, g0):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    import start
    from record import Recorder

    runtime = case["runtime"]
    identity = fingerprint(runtime)
    stamp = datetime.now(ZoneInfo("Asia/Shanghai"))
    nonce = uuid4().hex[:4]
    name = f'{stamp:%Y%m%d}-{case["id"]}-{stamp:%H%M%S}-{nonce}'
    run_dir = CAMPAIGN / name
    run_dir.mkdir(exist_ok=False)
    cfg, metrics, log_dir = (run_dir / name for name in ("config", "metrics", "log"))
    for path in (cfg, metrics, log_dir):
        path.mkdir()
    write_json(cfg / "case.json", case)
    write_json(cfg / "benchmark_build.json", identity)
    write_json(cfg / "protocol_snapshot.json", protocol)
    (run_dir / "COLCON_IGNORE").touch()
    (log_dir / "contact-g0.log").write_bytes(g0.read_bytes())
    trace = metrics / "safety_trace.jsonl"
    layers = settings(cfg, protocol, case)

    env = start.launch_env()
    env.update(ROS_DOMAIN_ID=str(20 + int(nonce, 16) % 70),
               GZ_PARTITION="paper-" + nonce, GZ_IP="127.0.0.1")
    os.environ.update(env)
    env["AMENT_PREFIX_PATH"] = os.pathsep.join([*map(str, layers), env["AMENT_PREFIX_PATH"]])
    argv = start.launch_argv(
        scene="custom", backend=runtime["backend"], entities="all",
        headless=runtime["mode"] == "headless", viz=False,
        gui_render_backend="auto", world_map=case["route"]["world"],
        planner=runtime["planner"], trajectory_tracker=runtime["tracker"],
        air_follower="", air_controller="",
        safety_enforce=case["treatment"]["enforce"], target_motion="static",
        evidence_config_dir=cfg, core_replay_trace_path="", safety_trace_path=trace,
        px4_run_root=str(log_dir / "px4"),
        extra=[f"run_id_override:={name}"])
    argv = [f"seed:={case['seed']}" if arg.startswith("seed:=") else
            "scene:=paper_benchmark" if arg.startswith("scene:=") else arg for arg in argv]
    write_json(cfg / "launch.json", {"argv": argv, "gz_partition": env["GZ_PARTITION"],
                                     "ros_domain": env["ROS_DOMAIN_ID"],
                                     "namespace": namespace_mount_evidence()})
    started = monotonic()
    failure = None
    rclpy.init(args=[])
    try:
        with (metrics / "events.jsonl").open("x", buffering=1) as events, \
                (log_dir / "launch.log").open("xb") as launch_log:
            recorder = Recorder(case, events, trace, "PASS" in g0.read_text())
            monitor = start.TaskMonitor("all")
            executor = SingleThreadedExecutor()
            executor.add_node(recorder)
            executor.add_node(monitor.node)
            process = subprocess.Popen(argv, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                       stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                while not (recorder.finished or recorder.error or process.poll() is not None):
                    if monotonic() - started > timeout:
                        raise RuntimeError("launch or evidence wall watchdog expired")
                    executor.spin_once(timeout_sec=.05)
                    recorder.poll_ready(monitor.ready_report(True))
                if not recorder.finished:
                    raise RuntimeError(recorder.error or f"launch exited {process.returncode}")
            except Exception as error:
                failure = str(error)
                recorder.write("infrastructure_failure", reason=failure)
            finally:
                return_code = launch_stop(process)
                executor.shutdown()
                monitor.destroy()
                recorder.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    write_json(metrics / "runtime_receipt.json", {
        "run_id": name, "launch_status": return_code, "failure": failure,
        "wall_s": monotonic() - started})
    mission = ROOT / "experiments/mission-eval" / name
    for entry in ("config/git_commit.txt", "config/git_status_porcelain.txt", "config/git_diff.patch",
                  "config/git_untracked.txt", "config/episode_id.txt", "config/workspace_fingerprint.json",
                  "config/toolchain_world.json", "metrics/summary.json"):
        path = mission / entry
        if path.is_file():
            (run_dir / entry).write_bytes(path.read_bytes())
    if trace.exists() and trace.stat().st_size:
        with trace.open() as source:
            write_json(cfg / "effective_safety.json", json.loads(source.readline()))
    print(f"{name}  {failure or 'episode recorded'}", flush=True)
    return 3 if failure or return_code else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, default=PROTOCOL)
    parser.add_argument("--phase", choices=("preflight", "formal"), required=True)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--case", help="Select a single configured case ID")
    selection.add_argument("--pair", help="Select one pair and its configured observation or ablation arms")
    parser.add_argument("--g0", type=Path, required=True)
    parser.add_argument("--wall-timeout", type=float, default=420)
    parser.add_argument("--inside", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    protocol, digest = config(args.protocol)
    selected = [case for case in cases(protocol, digest, args.phase)
                if (not args.case or args.case == case["id"]) and (not args.pair or args.pair == case["pair"])]
    if not selected:
        parser.error("no matching cases")
    if "PASS" not in args.g0.read_text():
        parser.error("G0 must contain a passing Gazebo contact positive control")
    if args.inside:
        if len(selected) != 1 or os.getenv("AGC_WORKER_SHM_ISOLATED") != "1":
            parser.error("one case per measured isolated process")
        return trial(protocol, selected[0], args.wall_timeout, args.g0)
    for case in selected:
        argv = [sys.executable, __file__, "--inside", "--phase", args.phase, "--case", case["id"],
                "--protocol", str(args.protocol), "--g0", str(args.g0),
                "--wall-timeout", str(args.wall_timeout)]
        code = subprocess.call(build_unshare_command(argv, 0, private_tmp=False))
        if code:
            return code
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
