"""Run the configured Gazebo benchmark cases in isolated namespaces (1 or 2 workers)."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from hashlib import sha256
import json
import os
from pathlib import Path
from queue import Empty, Queue
import shlex
from shutil import copytree
import signal
import subprocess
import sys
import threading
from time import monotonic
from uuid import uuid4
from zoneinfo import ZoneInfo

from cases import (
    CAMPAIGN, PROTOCOL, ROOT, cases, config, odom_mismatch, protocol_definition_sha256, resolve_plant_mismatch,
    sim_car_mismatch, treatment_obstacle_sources,
)
from geometry import map_yaml_path

sys.path.insert(0, str(ROOT / "scripts/tools"))
sys.path.insert(0, str(ROOT / "scripts/demo"))
from common import process_scope, reap_process_group
from worker_isolation import (
    _format_cpu_list,
    _parse_cpu_list,
    available_physical_cpus,
    build_unshare_command,
    namespace_mount_evidence,
    plan_worker_resources,
    worker_ports,
)

PX4_BUILD_DIR = ROOT / "toolchain/PX4-Autopilot/build/px4_sitl_default"
YARD_MAP_PATH = ROOT / "src/agc_sim/config/maps/yard.yaml"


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
    deadman_library = Path(get_package_prefix("agc_sim")) / "lib/libagc_cmd_deadman.so"
    if deadman_library.is_file():
        files["agc_sim/libagc_cmd_deadman.so"] = sha256(deadman_library.read_bytes()).hexdigest()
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
    from record import DEPTH_RELAY, GT_CAR_RELAY, MAP_RELAY

    odom_mm = odom_mismatch(case)

    def ground(data):
        from cases import treatment_safety_params

        safety = data["ground_safety_filter"]["ros__parameters"]
        safety.update(treatment_safety_params(protocol, case))
        ablation = case["treatment"].get("ablation", "none")
        if ablation != "none":
            safety["simulation_ablation"] = ablation
        data["ground_costmap"]["ros__parameters"]["geometry_snapshot_topic"] = MAP_RELAY
        data["hybrid_astar_se2_planner"]["ros__parameters"]["v_cap"] = case["speed_cap_mps"]

    def perception(data):
        data["nadir_projection"]["ros__parameters"]["depth_topic"] = DEPTH_RELAY
        data["map_adapter"]["ros__parameters"]["obstacle_sources"] = treatment_obstacle_sources(case)
        if odom_mm:
            data["ground_odom_adapter"]["ros__parameters"]["gt_topic"] = GT_CAR_RELAY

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
        route = case["route"]
        cx, cy, cyaw = route["car"]
        tx, ty = route["target"]
        ox, oy = route["own"]
        layout = data["spawn_layout"]
        layout["car"].update(x=cx, y=cy, yaw=cyaw)
        layout["target"].update(x=tx, y=ty)
        layout["own_uav"].update(x=ox, y=oy)
        # Drop map-level defaults so load_spawn_layout(world_map=sparse_map/dense_map)
        # cannot silently overwrite the route's own_uav pose with per_map.<world>.
        layout.pop("per_map", None)

    def tracker(data):
        data["ground_policy_rl"]["ros__parameters"]["tracking"]["v_max"] = case["speed_cap_mps"]

    layers = [overlay(config_dir, "agc_ground", {"ground.yaml": ground}),
              overlay(config_dir, "agc_perception", {"perception.yaml": perception}),
              overlay(config_dir, "agc_task", {"scenarios.yaml": task, "spawn_layout.yaml": spawn}),
              overlay(config_dir, "agc_rl", {"rl.yaml": tracker})]
    car_mm = sim_car_mismatch(case)
    if car_mm:
        def sim_car(data):
            data["agc_sim"]["car"]["model"].update(car_mm)
        layers.append(overlay(config_dir, "agc_sim", {"car.yaml": sim_car}))
    return layers


def launch_stop(process, *, owner, scope_unit):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=24)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
    # Launch can exit before a process in its group or a detached Gazebo wrapper.
    return reap_process_group(
        process.pid, proc=process, expected=owner, scope_unit=scope_unit,
        include_detached=True, sigint_s=2.0, sigkill_s=2.0,
    )


def worker_extra_launch_args(
    runtime, worker_id, run_name, sim_rtf_override=None, obstacle_sources=None,
):
    ports = worker_ports(worker_id)
    extra = [
        f"run_id_override:={run_name}",
        f"agent0_port:={ports['agent0_port']}",
        f"agent1_port:={ports['agent1_port']}",
    ]
    step_mode = runtime.get("step_mode")
    if step_mode:
        extra.append(f"step_mode:={step_mode}")
    sim_rtf = runtime.get("sim_rtf") if sim_rtf_override is None else sim_rtf_override
    if sim_rtf is not None:
        extra.append(f"sim_rtf:={sim_rtf}")
    if obstacle_sources:
        extra.append(f"obstacle_sources:={','.join(obstacle_sources)}")
    return extra


def worker_unshare_command(inner_argv, worker_id, *, shm_size="512M",
                           frozen_yard=None, frozen_maps=None, cpuset=None, px4_build=PX4_BUILD_DIR):
    ro_binds = [px4_build] if px4_build and Path(px4_build).is_dir() else []
    mounts = {}
    if frozen_yard is not None:
        mounts["yard"] = Path(frozen_yard)
    if frozen_maps:
        for world, path in frozen_maps.items():
            mounts[str(world)] = Path(path)
    setup_lines = []
    for world, src_path in sorted(mounts.items()):
        src = shlex.quote(str(src_path.resolve()))
        dst = shlex.quote(str(map_yaml_path(world).resolve()))
        setup_lines.append(f"mount --bind {src} {dst}\nmount -o remount,ro,bind {dst}")
    extra_setup = "\n".join(setup_lines)
    cmd = build_unshare_command(
        # PX4 SITL locks /tmp/px4_lock-<instance>; a shared host /tmp would make the
        # second worker's PX4 exit 255 ("server already running"), so isolate /tmp too.
        inner_argv, worker_id, shm_size=shm_size, private_tmp=True,
        ro_bind_dirs=ro_binds, extra_setup=extra_setup,
    )
    if cpuset:
        cmd = ["taskset", "-c", cpuset, *cmd]
    return cmd


def require_verified_formal_build(protocol, identity):
    from verify import verify_map_delay_control

    preflight = protocol.get("preflight", {})
    verified_build = preflight.get("build") or {}
    same_build = all(verified_build.get(key) == identity[key] for key in ("build_type", "binaries_sha256"))
    if (not same_build or preflight.get("problems") != {}
        or preflight.get("protocol_definition_sha256") != protocol_definition_sha256(protocol)
        or verify_map_delay_control(protocol, preflight.get("preflight_protocol_sha256"),
                                    preflight.get("map_delay_positive_control"), identity)):
        raise ValueError("formal runs require a passing preflight and map-delay control on this build")


def trial(protocol, case, timeout, g0, *, worker_id=0, out_dir=CAMPAIGN, sim_rtf_override=None,
          startup_timeout=120.0, ready_marker=None):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    import start
    from record import Recorder

    runtime = case["runtime"]
    identity = fingerprint(runtime)
    if "map_delay_positive_control" in protocol and case["phase"] == "formal":
        require_verified_formal_build(protocol, identity)
    stamp = datetime.now(ZoneInfo("Asia/Shanghai"))
    nonce = uuid4().hex[:4]
    name = f'{stamp:%Y%m%d}-{case["id"]}-{stamp:%H%M%S}-{nonce}'
    out_dir.mkdir(parents=True, exist_ok=True)
    run_dir = out_dir / name
    run_dir.mkdir(exist_ok=False)
    cfg, metrics, log_dir = (run_dir / name for name in ("config", "metrics", "log"))
    for path in (cfg, metrics, log_dir):
        path.mkdir()
    tmp_dir, ros_log = log_dir / "tmp", log_dir / "ros"
    tmp_dir.mkdir()
    ros_log.mkdir()
    write_json(cfg / "case.json", case)
    write_json(cfg / "benchmark_build.json", identity)
    write_json(cfg / "protocol_snapshot.json", protocol)
    (run_dir / "COLCON_IGNORE").touch()
    (log_dir / "contact-g0.log").write_bytes(g0.read_bytes())
    trace = metrics / "safety_trace.jsonl"
    layers = settings(cfg, protocol, case)

    env = start.launch_env()
    env.update(ROS_DOMAIN_ID=str(20 + worker_id),
               GZ_PARTITION=f"paper-w{worker_id}-{nonce}", GZ_IP="127.0.0.1",
               TMPDIR=str(tmp_dir), ROS_LOG_DIR=str(ros_log))
    os.environ.update(env)
    env["AMENT_PREFIX_PATH"] = os.pathsep.join([*map(str, layers), env["AMENT_PREFIX_PATH"]])
    launch_owner = {"AGC_EPISODE_OWNER": str(ROOT), "AGC_EPISODE_RUN": name}
    scope_unit = process_scope(os.getpid())
    sources = treatment_obstacle_sources(case)
    extra = worker_extra_launch_args(
        runtime, worker_id, name, sim_rtf_override=sim_rtf_override, obstacle_sources=sources,
    )
    argv = start.launch_argv(
        scene="custom", backend=runtime["backend"], entities="all",
        headless=runtime["mode"] == "headless", viz=False,
        gui_render_backend="auto", world_map=case["route"]["world"],
        planner=runtime["planner"], trajectory_tracker=runtime["tracker"],
        air_follower="", air_controller="",
        safety_enforce=case["treatment"]["enforce"], target_motion="static",
        evidence_config_dir=cfg, core_replay_trace_path="", safety_trace_path=trace,
        px4_run_root=str(log_dir / "px4"),
        extra=extra)
    argv = [f"seed:={case['seed']}" if arg.startswith("seed:=") else
            "scene:=paper_benchmark" if arg.startswith("scene:=") else arg for arg in argv]
    sim_rtf_effective = runtime.get("sim_rtf") if sim_rtf_override is None else sim_rtf_override
    world_name = case["route"]["world"]
    active_map_path = map_yaml_path(world_name)
    mismatch = resolve_plant_mismatch(case)
    write_json(cfg / "launch.json", {
        "argv": argv, "worker_id": worker_id, "sim_rtf": sim_rtf_effective,
        "world": world_name,
        "obstacle_sources": sources,
        **({"plant_mismatch": mismatch} if mismatch else {}),
        "cpus": sorted(os.sched_getaffinity(0)),
        "gz_partition": env["GZ_PARTITION"], "ros_domain": env["ROS_DOMAIN_ID"],
        "map_sha256": sha256(active_map_path.read_bytes()).hexdigest(),
        "yard_sha256": sha256(YARD_MAP_PATH.read_bytes()).hexdigest(),
        "namespace": namespace_mount_evidence(),
        "process_owner": launch_owner,
    })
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
            process = subprocess.Popen(argv, cwd=ROOT, env={**env, **launch_owner}, stdin=subprocess.DEVNULL,
                                       stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                ready_signaled = False
                while not (recorder.finished or recorder.error or process.poll() is not None):
                    elapsed = monotonic() - started
                    if elapsed > timeout:
                        raise RuntimeError("launch or evidence wall watchdog expired")
                    if startup_timeout > 0 and not recorder.start_ack and elapsed > startup_timeout:
                        raise RuntimeError(
                            f"startup watchdog expired after {startup_timeout:g}s before start_receipt"
                        )
                    executor.spin_once(timeout_sec=.05)
                    recorder.poll_ready(monitor.ready_report(True))
                    if ready_marker is not None and not ready_signaled and recorder.start_ack:
                        ready_marker.touch()
                        ready_signaled = True
                if not recorder.finished:
                    raise RuntimeError(recorder.error or f"launch exited {process.returncode}")
            except Exception as error:
                failure = str(error)
                recorder.write("infrastructure_failure", reason=failure)
            finally:
                cleanup = launch_stop(process, owner=launch_owner, scope_unit=scope_unit)
                return_code = cleanup["returncode"]
                if not failure and (not cleanup["confirmed"] or cleanup["sigkill_sent"]):
                    failure = ("launch process cleanup unconfirmed" if not cleanup["confirmed"]
                               else "launch process cleanup required SIGKILL")
                executor.shutdown()
                monitor.destroy()
                recorder.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    write_json(metrics / "runtime_receipt.json", {
        "run_id": name, "launch_status": return_code, "failure": failure, "launch_cleanup": cleanup,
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
    import evidence_archive
    write_json(cfg / "evidence_manifest.json",
               evidence_archive.build_manifest(str(run_dir), out_dir.name, name))
    print(f"{name}  {failure or 'episode recorded'}", flush=True)
    return 3 if failure or return_code else 0


def completed_case_ids(out_dir, protocol, digest, selected):
    """Return case IDs that already have one valid scored attempt in out_dir."""
    if not out_dir.is_dir():
        return set()
    import score as score_mod
    import zlib

    case_by_id = {case["id"]: case for case in selected}
    slots = {}
    for path in sorted(out_dir.glob("*/config/case.json")):
        try:
            executed = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        if executed.get("protocol_sha256") == digest and executed.get("id") in case_by_id:
            slots.setdefault(executed["id"], []).append((path.parents[1], executed))

    scored = set()
    for case_id, attempts in slots.items():
        case = case_by_id[case_id]
        valid = []
        for run_dir, executed in attempts:
            try:
                if executed != case:
                    raise ValueError("case snapshot differs from protocol")
                if case["runtime"] is not None:
                    runtime = json.loads((run_dir / "metrics/runtime_receipt.json").read_text())
                    if runtime.get("failure") or runtime.get("launch_status"):
                        raise ValueError("infrastructure failure")
                with (run_dir / "metrics/events.jsonl").open() as source:
                    ep = score_mod.episode(
                        case, map(json.loads, source), protocol["scoring"],
                        calibration=protocol.get("calibration"),
                    )
                if case["runtime"] is not None:
                    score_mod.trace_check(
                        run_dir / "metrics/safety_trace.jsonl", case, protocol,
                        window=(ep["episode_start_s"], ep["episode_end_s"]),
                    )
                valid.append(run_dir.name)
            except (ValueError, OSError, KeyError, IndexError, TypeError, EOFError, zlib.error):
                continue
        if len(valid) > 1:
            raise RuntimeError(f"ambiguous duplicate scored runs for {case_id}: {valid}")
        if len(valid) == 1:
            scored.add(case_id)
    return scored


_LPT_ARM_WEIGHT = {
    "envelope_directional_m35": 110.0,
    "no_lidar_veto": 106.0,
    "fixed_tuned": 105.0,
    "envelope_isotropic": 90.0,
    "no_release": 76.0,
    "envelope_directional": 76.0,
    "ugv_only": 75.0,
    "cbf_qp": 75.0,
    "cam_only": 72.0,
    "cbf_qp_robust": 69.0,
    "observe": 66.0,
    "envelope_directional_m10": 66.0,
}

_LPT_SCENE_WEIGHT = {
    "camera_dropout": 109.0,
    "margin_mismatch": 94.0,
    "map_dropout": 90.0,
    "dynamic_obstacle": 85.0,
    "perception_mismatch": 85.0,
    "actuation_mismatch": 83.0,
    "air_ground_synergy": 79.0,
    "narrow_navigation": 76.0,
    "map_delay": 74.0,
    "single_source_overhead": 68.0,
    "boundary_phase": 63.0,
}


def load_pairs_file(path):
    """Load ordered unique pair IDs from a batch manifest file (one pair per line)."""
    pairs = []
    seen = set()
    for raw in Path(path).read_text().splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if line in seen:
            raise ValueError(f"duplicate pair {line!r} in {path}")
        seen.add(line)
        pairs.append(line)
    if not pairs:
        raise ValueError(f"pairs file is empty: {path}")
    return pairs


def order_cases(selected, mode="protocol"):
    """Order cases for dispatch without altering case definitions or counts."""
    if mode == "protocol":
        return list(selected)
    if mode == "lpt":
        return sorted(
            selected,
            key=lambda c: -(
                _LPT_ARM_WEIGHT.get(c.get("arm", ""), 80.0)
                + _LPT_SCENE_WEIGHT.get(c.get("scene", ""), 80.0)
            ),
        )
    raise ValueError(f"unsupported dispatch order: {mode!r}")


def _smt_siblings(cpu):
    """Return all allowed logical CPUs sharing the physical core of `cpu`."""
    allowed = os.sched_getaffinity(0)
    path = Path(f"/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list")
    if not path.is_file():
        return (cpu,)
    return tuple(sorted(c for c in _parse_cpu_list(path.read_text()) if c in allowed))


def _l3_cache_id(cpu):
    """Return L3 cache domain ID for `cpu`, or None if unavailable."""
    for idx in ("index3", "index2"):
        path = Path(f"/sys/devices/system/cpu/cpu{cpu}/cache/{idx}/id")
        if path.is_file():
            try:
                return int(path.read_text().strip())
            except ValueError:
                pass
    return None


def resolve_worker_cpusets(physical_cpus, n_workers, cores_per_worker, *, sim_rtf=1.0, pinning="smt"):
    """Compute per-worker CPU sets; `smt` keeps each worker within one L3 CCD when possible."""
    if pinning == "none":
        return [None] * n_workers
    plan = plan_worker_resources(
        physical_cpus, n_workers=n_workers,
        cores_per_worker=cores_per_worker, sim_rtf=sim_rtf,
    )
    if pinning == "physical":
        return list(plan.cpusets)
    if pinning != "smt":
        raise ValueError(f"unsupported cpu_pinning mode: {pinning!r}")

    # Prefer grouping each worker onto a single L3 cache domain (CCD) so dual-CCD CPUs
    # never split a worker across Infinity Fabric while still keeping workers hardware-isolated.
    by_l3 = {}
    for cpu in sorted(physical_cpus):
        by_l3.setdefault(_l3_cache_id(cpu), []).append(cpu)
    width = min(cores_per_worker, len(physical_cpus))
    domains = [cpus for _, cpus in sorted(by_l3.items(), key=lambda kv: (-len(kv[1]), str(kv[0])))]
    if len(domains) >= n_workers and all(len(d) >= width for d in domains[:n_workers]):
        selected_cores = [domains[i][:width] for i in range(n_workers)]
    else:
        selected_cores = [_parse_cpu_list(spec) for spec in plan.cpusets]

    expanded = []
    for cores in selected_cores:
        logical = sorted({sib for cpu in cores for sib in _smt_siblings(cpu)})
        expanded.append(_format_cpu_list(logical))
    return expanded


def _dispatch_cases(selected, args, protocol):
    n_workers = args.workers
    if n_workers < 1 or n_workers > 4:
        raise ValueError("--workers must be in [1, 4]")
    cpusets = [None] * n_workers
    if n_workers > 1:
        sim_rtf = (args.sim_rtf if args.sim_rtf is not None
                   else protocol.get("runtime", {}).get("sim_rtf", 1.0))
        cpusets = resolve_worker_cpusets(
            available_physical_cpus(), n_workers, args.cores_per_worker,
            sim_rtf=sim_rtf, pinning=getattr(args, "cpu_pinning", "smt"),
        )

    startup_timeout = getattr(args, "startup_timeout", 120.0)

    def build_inner(case_id, wid, ready_marker=None):
        inner = [
            sys.executable, __file__, "--inside", "--phase", args.phase, "--case", case_id,
            "--protocol", str(args.protocol), "--g0", str(args.g0),
            "--wall-timeout", str(args.wall_timeout),
            "--startup-timeout", str(startup_timeout),
            "--worker-id", str(wid),
            "--out-dir", str(args.out_dir),
        ]
        if args.sim_rtf is not None:
            inner.extend(["--sim-rtf", str(args.sim_rtf)])
        if ready_marker is not None:
            inner.extend(["--ready-marker", str(ready_marker)])
        return inner

    frozen_maps = getattr(args, "frozen_maps", None) or None
    if n_workers == 1:
        for case in selected:
            cmd = worker_unshare_command(
                build_inner(case["id"], args.worker_id), args.worker_id,
                shm_size=args.shm_size, frozen_yard=args.frozen_yard,
                frozen_maps=frozen_maps,
            )
            code = subprocess.call(cmd)
            if code:
                return code
        return 0

    Path(args.out_dir).mkdir(parents=True, exist_ok=True)
    work = Queue()
    for case in selected:
        work.put(case)
    stop_event = threading.Event()
    bringup_lock = threading.Lock()
    first_error = []
    lock = threading.Lock()

    def run_gated(cmd, gate_s, ready_marker=None):
        with bringup_lock:
            if stop_event.is_set():
                return 0
            proc = subprocess.Popen(cmd)
            if gate_s > 0:
                deadline = monotonic() + gate_s
                while proc.poll() is None and not stop_event.is_set():
                    if ready_marker is not None and ready_marker.exists():
                        break
                    remaining = deadline - monotonic()
                    if remaining <= 0:
                        break
                    stop_event.wait(min(0.2, remaining))
        return proc.wait()

    def worker_loop(slot):
        wid = args.worker_id + slot
        while not stop_event.is_set():
            try:
                case = work.get_nowait()
            except Empty:
                return
            ready_marker = Path(args.out_dir) / f".bringup-w{wid}-{uuid4().hex[:8]}.ready"
            cmd = worker_unshare_command(
                build_inner(case["id"], wid, ready_marker=ready_marker), wid,
                shm_size=args.shm_size, frozen_yard=args.frozen_yard,
                frozen_maps=frozen_maps, cpuset=cpusets[slot],
            )
            try:
                code = run_gated(cmd, args.stagger_s, ready_marker=ready_marker)
            finally:
                ready_marker.unlink(missing_ok=True)
            if code:
                with lock:
                    if not first_error:
                        first_error.append(code)
                stop_event.set()
                return

    with ThreadPoolExecutor(max_workers=n_workers) as pool:
        futures = [pool.submit(worker_loop, slot) for slot in range(n_workers)]
        for fut in futures:
            fut.result()
    return first_error[0] if first_error else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, default=PROTOCOL)
    parser.add_argument("--phase", choices=("preflight", "formal"), required=True)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--case", help="Select a single configured case ID")
    selection.add_argument("--pair", help="Select one pair and its configured observation or ablation arms")
    selection.add_argument("--pairs-file", type=Path,
                           help="Select all pairs listed in a batch file (one pair ID per line)")
    parser.add_argument("--g0", type=Path, required=True)
    parser.add_argument("--wall-timeout", type=float, default=420)
    parser.add_argument("--startup-timeout", type=float, default=120.0,
                        help="Fast-fail watchdog (seconds) if start_receipt is not reached; 0 disables")
    parser.add_argument("--out-dir", type=Path, default=CAMPAIGN)
    parser.add_argument("--worker-id", type=int, default=0)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--cores-per-worker", type=int, default=7)
    parser.add_argument("--cpu-pinning", choices=("smt", "physical", "none"), default="smt",
                        help="Multi-worker CPU pinning: smt (L3-aligned cores+SMT, default), physical, or none")
    parser.add_argument("--stagger-s", type=float, default=40.0,
                        help="Maximum cold-start mutex window (seconds); released early once worker reaches start_receipt")
    parser.add_argument("--order", choices=("protocol", "lpt"), default="protocol",
                        help="Case dispatch order within the selected batch (lpt runs longer scenarios first)")
    parser.add_argument("--shm-size", default="512M")
    parser.add_argument("--sim-rtf", type=float, default=None)
    parser.add_argument("--frozen-yard", type=Path, default=None)
    parser.add_argument("--frozen-map", action="append", default=[],
                        help="Repeatable WORLD=PATH bind-mount override (e.g. sparse_map=/path/to/sparse.yaml)")
    parser.add_argument("--skip-scored", action="store_true",
                        help="Skip cases that already have a single valid scored run in --out-dir")
    parser.add_argument("--inside", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--ready-marker", type=Path, default=None, help=argparse.SUPPRESS)
    args = parser.parse_args()
    frozen_maps = {}
    for spec in args.frozen_map:
        if "=" not in spec:
            parser.error(f"--frozen-map expects WORLD=PATH, got {spec!r}")
        world_key, map_file = spec.split("=", 1)
        frozen_maps[world_key.strip()] = Path(map_file.strip())
    args.frozen_maps = frozen_maps
    protocol, digest = config(args.protocol)
    all_cases = list(cases(protocol, digest, args.phase))
    if args.pairs_file is not None:
        wanted_pairs = load_pairs_file(args.pairs_file)
        available_pairs = {case["pair"] for case in all_cases}
        missing_pairs = [pair for pair in wanted_pairs if pair not in available_pairs]
        if missing_pairs:
            parser.error(f"unknown pair(s) in {args.pairs_file}: {missing_pairs[:5]}")
        pair_rank = {pair: idx for idx, pair in enumerate(wanted_pairs)}
        selected = [case for case in all_cases if case["pair"] in pair_rank]
        selected.sort(key=lambda case: pair_rank[case["pair"]])
    else:
        selected = [case for case in all_cases
                    if (not args.case or args.case == case["id"]) and (not args.pair or args.pair == case["pair"])]
    if not selected:
        parser.error("no matching cases")
    if "PASS" not in args.g0.read_text():
        parser.error("G0 must contain a passing Gazebo contact positive control")
    if args.inside:
        if len(selected) != 1 or os.getenv("AGC_WORKER_SHM_ISOLATED") != "1":
            parser.error("one case per measured isolated process")
        return trial(protocol, selected[0], args.wall_timeout, args.g0,
                     worker_id=args.worker_id, out_dir=args.out_dir, sim_rtf_override=args.sim_rtf,
                     startup_timeout=args.startup_timeout, ready_marker=args.ready_marker)
    if args.skip_scored:
        done = completed_case_ids(args.out_dir, protocol, digest, selected)
        if done:
            selected = [case for case in selected if case["id"] not in done]
            print(f"skip-scored: skipped {len(done)} already-scored case(s), {len(selected)} remaining", flush=True)
        if not selected:
            return 0
    selected = order_cases(selected, args.order)
    return _dispatch_cases(selected, args, protocol)


if __name__ == "__main__":
    raise SystemExit(main())
