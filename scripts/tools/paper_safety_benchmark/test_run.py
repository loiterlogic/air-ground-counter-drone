"""Offline tests for multi-worker isolation and sim_rtf launch wiring in run.py."""

from argparse import Namespace
import json
import os
from pathlib import Path
import subprocess
import sys
from time import monotonic, sleep

import pytest

import run as bench_run
from cases import PROTOCOL, cases, config
from run import worker_extra_launch_args, worker_unshare_command


def test_launch_stop_reaps_only_owned_detached_processes(tmp_path):
    owner = {"AGC_EPISODE_OWNER": str(tmp_path), "AGC_EPISODE_RUN": "cleanup-test"}
    # Place the wrapped launcher and detached simulator in separate process groups.
    wait = "import signal; print('ready', flush=True); signal.pause()"
    detached_wait = (
        "import signal; signal.signal(signal.SIGINT, signal.SIG_IGN); "
        "print('ready', flush=True); signal.pause()"
    )
    processes = []
    try:
        for code, tag in ((wait, owner), (detached_wait, owner),
                          (detached_wait, {**owner, "AGC_EPISODE_RUN": "another-run"})):
            proc = subprocess.Popen(
                [sys.executable, "-c", code], env={**os.environ, **tag},
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, start_new_session=True,
            )
            processes.append(proc)
            assert proc.stdout.readline() == b"ready\n"
        launch, detached, unrelated = processes
        result = bench_run.launch_stop(launch, owner=owner, scope_unit=bench_run.process_scope(os.getpid()))
        assert result["confirmed"] and result["sigkill_sent"]
        assert detached.wait(timeout=1) != 0
        assert unrelated.poll() is None
    finally:
        for proc in processes:
            if proc.poll() is None:
                proc.kill()
            proc.wait(timeout=2)
            proc.stdout.close()


def test_worker_extra_launch_args_distinct_ports_and_sim_rtf():
    runtime = {"backend": "full", "mode": "headless", "sim_rtf": 2.0}
    a0 = worker_extra_launch_args(runtime, 0, "run-a")
    a1 = worker_extra_launch_args(runtime, 1, "run-b")
    assert "agent0_port:=8888" in a0 and "agent1_port:=8889" in a0
    assert "agent0_port:=8898" in a1 and "agent1_port:=8899" in a1
    assert "sim_rtf:=2.0" in a0 and "sim_rtf:=2.0" in a1
    a_override = worker_extra_launch_args(runtime, 0, "run-c", sim_rtf_override=1.5)
    assert "sim_rtf:=1.5" in a_override
    a_ugv = worker_extra_launch_args(runtime, 0, "run-ugv", obstacle_sources=["car_lidar"])
    assert "obstacle_sources:=car_lidar" in a_ugv
    a_cam = worker_extra_launch_args(runtime, 0, "run-cam", obstacle_sources=["nadir_projection"])
    assert "obstacle_sources:=nadir_projection" in a_cam
    a_dual = worker_extra_launch_args(
        runtime, 0, "run-dual", obstacle_sources=["nadir_projection", "car_lidar"],
    )
    assert "obstacle_sources:=nadir_projection,car_lidar" in a_dual


def test_worker_unshare_command_binds_frozen_yard_px4_and_cpuset(tmp_path):
    px4 = tmp_path / "px4"
    px4.mkdir()
    yard = tmp_path / "yard.yaml"
    yard.write_text("map: yard\n")
    cmd = worker_unshare_command(
        ["python3", "run.py"], 1, shm_size="512M",
        frozen_yard=yard, cpuset="6-11", px4_build=px4,
    )
    assert cmd[:3] == ["taskset", "-c", "6-11"]
    script = cmd[cmd.index("-c", 3) + 1]
    assert "size=512M tmpfs /dev/shm" in script
    assert "tmpfs /tmp" in script and "TMPDIR=/tmp" in script
    assert str(px4.resolve()) in script and "remount,ro,bind" in script
    assert str(yard.resolve()) in script
    assert cmd[-1] == "agc-worker-1"


def test_worker_unshare_command_binds_multiple_frozen_maps(tmp_path):
    px4 = tmp_path / "px4"
    px4.mkdir()
    sparse = tmp_path / "sparse.yaml"
    sparse.write_text("map: sparse_map\n")
    cmd = worker_unshare_command(
        ["python3", "run.py"], 0, shm_size="512M",
        frozen_maps={"sparse_map": sparse}, px4_build=px4,
    )
    script = cmd[cmd.index("-c") + 1]
    assert str(sparse.resolve()) in script
    assert "sparse_map.yaml" in script
    assert "remount,ro,bind" in script


def test_dispatch_cases_serializes_worker_cold_start_window(monkeypatch, tmp_path):
    starts = []

    class FakeProc:
        def __init__(self, cmd):
            starts.append(monotonic())
            self._end = monotonic() + 0.25

        def poll(self):
            return 0 if monotonic() >= self._end else None

        def wait(self):
            rem = self._end - monotonic()
            if rem > 0:
                sleep(rem)
            return 0

    monkeypatch.setattr(bench_run, "available_physical_cpus", lambda: tuple(range(16)))
    monkeypatch.setattr(bench_run, "worker_unshare_command", lambda inner, wid, **kw: [str(wid)])
    monkeypatch.setattr(bench_run.subprocess, "Popen", FakeProc)
    args = Namespace(
        workers=2, worker_id=0, cores_per_worker=6, stagger_s=0.12, shm_size="512M",
        frozen_yard=None, sim_rtf=1.5, phase="preflight", protocol=tmp_path / "p.json",
        g0=tmp_path / "g0.log", wall_timeout=200, out_dir=tmp_path,
    )
    selected = [{"id": f"case-{i}"} for i in range(4)]
    assert bench_run._dispatch_cases(selected, args, {"runtime": {"sim_rtf": 1.5}}) == 0
    assert len(starts) == 4
    deltas = [b - a for a, b in zip(starts, starts[1:])]
    assert all(d >= 0.10 for d in deltas), deltas


def test_settings_writes_single_source_perception_and_safety_overlays(tmp_path):
    pytest = __import__("pytest")
    pytest.importorskip("ament_index_python")
    yaml = __import__("yaml")
    from cases import PROTOCOL, config

    protocol, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    for sources, exp_over, exp_lidar in (
        (["car_lidar"], False, True),
        (["nadir_projection"], True, False),
        (["nadir_projection", "car_lidar"], True, True),
    ):
        case = {
            "route": protocol["route"],
            "speed_cap_mps": 1.5,
            "treatment": {
                "enforce": True,
                "safety_mode": "envelope_directional",
                "obstacle_sources": sources,
                "ablation": "none",
            },
        }
        cfg_dir = tmp_path / ("cfg-" + "-".join(sources))
        cfg_dir.mkdir()
        bench_run.settings(cfg_dir, protocol, case)
        perc_yaml = cfg_dir / "overlay-agc_perception/share/agc_perception/config/perception.yaml"
        ground_yaml = cfg_dir / "overlay-agc_ground/share/agc_ground/config/ground.yaml"
        perc = yaml.safe_load(perc_yaml.read_text())
        ground = yaml.safe_load(ground_yaml.read_text())
        assert perc["map_adapter"]["ros__parameters"]["obstacle_sources"] == sources
        safety = ground["ground_safety_filter"]["ros__parameters"]
        assert safety["expect_overhead_source"] is exp_over
        assert safety["expect_lidar_source"] is exp_lidar
        assert not (cfg_dir / "overlay-agc_sim").exists()


def test_settings_applies_robust_cbf_overrides_only_in_the_registered_tier(tmp_path):
    pytest.importorskip("ament_index_python")
    yaml = __import__("yaml")
    protocol, digest = config(PROTOCOL.with_name("protocol-v4.1-ral.json"))
    protocol["formal_cells"] = [
        ["map_delay", "moderate", "high", 1], ["map_delay", "moderate", "nominal", 1],
    ]
    overrides = {"cbf_gamma": 1.0, "cbf_obstacle_speed_mps": .50, "cbf_use_sensor_age": True}
    expanded = list(cases(protocol, digest, "formal", allow_draft=True))
    robust = [case for case in expanded if case["arm"] == "cbf_qp_robust"]
    assert [case["speed"] for case in robust] == ["high"]
    for case in [*robust, next(case for case in expanded if case["arm"] == "cbf_qp" and case["speed"] == "high")]:
        cfg_dir = tmp_path / case["arm"]
        cfg_dir.mkdir()
        bench_run.settings(cfg_dir, protocol, case)
        ground_yaml = cfg_dir / "overlay-agc_ground/share/agc_ground/config/ground.yaml"
        safety = yaml.safe_load(ground_yaml.read_text())["ground_safety_filter"]["ros__parameters"]
        assert safety["safety_mode"] == "cbf_qp"
        assert safety["braking_envelope_enabled"] is False
        if case["arm"] == "cbf_qp_robust":
            assert {key: safety[key] for key in overrides} == overrides
        else:
            assert safety["cbf_gamma"] == 1.0
            assert safety["cbf_use_sensor_age"] is False
            assert safety["cbf_obstacle_speed_mps"] == 0.0


def test_settings_writes_agc_sim_car_yaml_overlay_for_plant_mismatch(tmp_path):
    pytest = __import__("pytest")
    pytest.importorskip("ament_index_python")
    yaml = __import__("yaml")
    from cases import PROTOCOL, config

    protocol, _ = config(PROTOCOL.with_name("protocol-v3-paper.json"))
    mismatch = {
        "wheel_mu": 0.38,
        "wheel_mu2": 0.14,
        "cmd_delay_s": 0.12,
    }
    case = {
        "route": protocol["route"],
        "speed_cap_mps": 1.5,
        "plant_mismatch": mismatch,
        "treatment": {
            "enforce": True,
            "safety_mode": "envelope_directional",
            "obstacle_sources": ["nadir_projection", "car_lidar"],
            "ablation": "none",
            "safety_overrides": {"braking_envelope_margin_m": 0.35},
        },
    }
    cfg_dir = tmp_path / "cfg-mismatch"
    cfg_dir.mkdir()
    layers = bench_run.settings(cfg_dir, protocol, case)
    assert any(layer.name == "overlay-agc_sim" for layer in layers)
    car_yaml = cfg_dir / "overlay-agc_sim/share/agc_sim/config/car.yaml"
    car_model = yaml.safe_load(car_yaml.read_text())["agc_sim"]["car"]["model"]
    for key, val in mismatch.items():
        assert car_model[key] == val
    ground_yaml = cfg_dir / "overlay-agc_ground/share/agc_ground/config/ground.yaml"
    safety = yaml.safe_load(ground_yaml.read_text())["ground_safety_filter"]["ros__parameters"]
    assert safety["braking_envelope_margin_m"] == 0.35

    # Pure odom_mismatch redirects ground_odom_adapter gt_topic without creating overlay-agc_sim.
    odom_case = {
        "route": protocol["route"],
        "speed_cap_mps": 1.5,
        "plant_mismatch": {"odom_bias_m": [-0.15, 0.12], "odom_bias_yaw_rad": 0.0873, "odom_drift_m": 0.05},
        "treatment": {
            "enforce": True,
            "safety_mode": "envelope_directional",
            "obstacle_sources": ["nadir_projection", "car_lidar"],
            "ablation": "none",
        },
    }
    cfg_odom = tmp_path / "cfg-odom-mm"
    cfg_odom.mkdir()
    odom_layers = bench_run.settings(cfg_odom, protocol, odom_case)
    assert not any(layer.name == "overlay-agc_sim" for layer in odom_layers)
    perc_yaml = cfg_odom / "overlay-agc_perception/share/agc_perception/config/perception.yaml"
    perc = yaml.safe_load(perc_yaml.read_text())
    assert perc["ground_odom_adapter"]["ros__parameters"]["gt_topic"] == "/agc/experiment/paper_safety/gt_car"


def test_settings_spawn_layout_overrides_per_map_for_sparse_map(tmp_path):
    pytest.importorskip("ament_index_python")
    from ament_index_python.packages import get_package_share_directory
    from agc_task.scene_spawn import load_spawn_layout

    protocol, digest = config(PROTOCOL.with_name("protocol-v4.1-ral.json"))
    sparse_case = next(
        case for case in cases(protocol, digest, "preflight", allow_draft=True)
        if case["route"]["world"] == "sparse_map" and case["arm"] == "cam_only"
    )
    cfg_dir = tmp_path / "cfg-sparse-cam-only"
    cfg_dir.mkdir()
    bench_run.settings(cfg_dir, protocol, sparse_case)
    spawn_yaml = cfg_dir / "overlay-agc_task/share/agc_task/config/spawn_layout.yaml"
    layout = load_spawn_layout(
        get_package_share_directory("agc_task"),
        path=str(spawn_yaml),
        world_map="sparse_map",
        sim_share=get_package_share_directory("agc_sim"),
    )
    exp_own = sparse_case["route"]["own"]
    exp_car = sparse_case["route"]["car"]
    exp_target = sparse_case["route"]["target"]
    assert layout["own_uav"]["x"] == pytest.approx(exp_own[0])
    assert layout["own_uav"]["y"] == pytest.approx(exp_own[1])
    assert layout["car"]["x"] == pytest.approx(exp_car[0])
    assert layout["car"]["y"] == pytest.approx(exp_car[1])
    assert layout["target"]["x"] == pytest.approx(exp_target[0])
    assert layout["target"]["y"] == pytest.approx(exp_target[1])


def test_completed_case_ids_skips_valid_retries_invalid_and_rejects_duplicate(tmp_path):
    protocol = json.loads((PROTOCOL.with_name("protocol-v4.1-ral.json")).read_text())
    protocol["runtime"] = None
    proto_path = tmp_path / "proto.json"
    proto_path.write_text(json.dumps(protocol))
    loaded, digest = config(proto_path)
    selected = list(cases(loaded, digest, "preflight", allow_draft=True))[:2]
    c0, c1 = selected

    def write_attempt(name, case, *, valid_events=True):
        run_dir = tmp_path / "runs" / name
        (run_dir / "config").mkdir(parents=True)
        (run_dir / "metrics").mkdir(parents=True)
        (run_dir / "config/case.json").write_text(json.dumps(case))
        if valid_events:
            rows = [
                {"kind": "start_receipt", "epoch": 1, "t": 1_000_000_000, "ok": True},
                {"kind": "approach", "epoch": 1, "t": 1_000_000_000},
                {"kind": "truth", "epoch": 1, "t": 1_050_000_000, "car": list(case["route"]["car"]), "obstacle": None},
                {"kind": "truth", "epoch": 1, "t": 1_100_000_000, "car": [case["route"]["car"][0] + 0.1, case["route"]["car"][1], case["route"]["car"][2]], "obstacle": None},
                {"kind": "safety", "epoch": 1, "t": 1_050_000_000, "enforce": case["treatment"]["enforce"], "intervened": False, "reason": "braking_envelope_pass", "executed": [0.5, 0.0]},
                {"kind": "terminal", "epoch": 1, "t": 1_100_000_000, "state": "TRACKING_SUCCESS", "reason": "tracking_milestone"},
                {"kind": "end_receipt", "epoch": 1, "t": 1_100_000_000, "contact_ok": True, "trace_ok": True},
            ]
            # For dynamic_obstacle cases, provide obstacle pose to pass episode()
            if case["fault"]["event"] == "moving_obstacle":
                obs = list(case["route"]["obstacle_start"][:2]) + [0.0]
                rows.insert(2, {"kind": "trigger", "epoch": 1, "t": 1_050_000_000, "planned_t": 1_050_000_000})
                rows[3]["obstacle"] = obs
                rows[4]["obstacle"] = obs
            (run_dir / "metrics/events.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
        else:
            (run_dir / "metrics/events.jsonl").write_text(json.dumps({"kind": "infrastructure_failure"}) + "\n")

    write_attempt("run-c0-bad", c0, valid_events=False)
    write_attempt("run-c0-ok", c0, valid_events=True)
    write_attempt("run-c1-bad", c1, valid_events=False)

    done = bench_run.completed_case_ids(tmp_path / "runs", loaded, digest, selected)
    assert done == {c0["id"]}

    # Adding a second valid run for c0 must raise immediately instead of hiding ambiguity.
    write_attempt("run-c0-dup", c0, valid_events=True)
    with pytest.raises(RuntimeError, match="ambiguous duplicate"):
        bench_run.completed_case_ids(tmp_path / "runs", loaded, digest, selected)


def test_load_pairs_file_and_lpt_ordering(tmp_path):
    pairs_file = tmp_path / "batch.pairs.txt"
    pairs_file.write_text("# batch 01\n\npair-b\npair-a  # trailing comment\n")
    assert bench_run.load_pairs_file(pairs_file) == ["pair-b", "pair-a"]

    dup_file = tmp_path / "dup.pairs.txt"
    dup_file.write_text("pair-a\npair-a\n")
    with pytest.raises(ValueError, match="duplicate pair"):
        bench_run.load_pairs_file(dup_file)

    empty_file = tmp_path / "empty.pairs.txt"
    empty_file.write_text("# only comment\n\n")
    with pytest.raises(ValueError, match="empty"):
        bench_run.load_pairs_file(empty_file)

    sample = [
        {"id": "short", "scene": "boundary_phase", "arm": "observe"},
        {"id": "long", "scene": "camera_dropout", "arm": "fixed_tuned"},
        {"id": "mid", "scene": "map_delay", "arm": "envelope_directional"},
    ]
    assert [c["id"] for c in bench_run.order_cases(sample, "protocol")] == ["short", "long", "mid"]
    assert [c["id"] for c in bench_run.order_cases(sample, "lpt")] == ["long", "mid", "short"]


def test_dispatch_cases_releases_bringup_gate_early_on_ready_marker(monkeypatch, tmp_path):
    starts = []

    class ReadySignalingProc:
        def __init__(self, cmd):
            starts.append(monotonic())
            marker = Path(cmd[cmd.index("--ready-marker") + 1])
            marker.write_text("")
            self._end = monotonic() + 0.15

        def poll(self):
            return 0 if monotonic() >= self._end else None

        def wait(self):
            rem = self._end - monotonic()
            if rem > 0:
                sleep(rem)
            return 0

    monkeypatch.setattr(bench_run, "available_physical_cpus", lambda: tuple(range(16)))
    monkeypatch.setattr(bench_run, "worker_unshare_command", lambda inner, wid, **kw: inner)
    monkeypatch.setattr(bench_run.subprocess, "Popen", ReadySignalingProc)
    args = Namespace(
        workers=3, worker_id=0, cores_per_worker=4, stagger_s=10.0, shm_size="512M",
        frozen_yard=None, sim_rtf=1.0, phase="preflight", protocol=tmp_path / "p.json",
        g0=tmp_path / "g0.log", wall_timeout=200, startup_timeout=90.0, out_dir=tmp_path,
    )
    selected = [{"id": f"case-{i}"} for i in range(6)]
    t0 = monotonic()
    assert bench_run._dispatch_cases(selected, args, {"runtime": {"sim_rtf": 1.0}}) == 0
    elapsed = monotonic() - t0
    assert len(starts) == 6
    # With stagger_s=10.0, fixed sleep would take >= 50s; ready_marker must release immediately.
    assert elapsed < 2.0, f"bringup gate did not release early: {elapsed:.2f}s"
    assert not list(tmp_path.glob(".bringup-*.ready"))


def test_archive_batch_matches_restore_scoring_view_byte_for_byte(tmp_path):
    import archive_batch

    runs_dir = tmp_path / "runs"
    run_id = "20261209-demo-case-000001-abcd"
    run_dir = runs_dir / run_id
    (run_dir / "config").mkdir(parents=True)
    (run_dir / "metrics").mkdir(parents=True)
    (run_dir / "config/case.json").write_text('{"id": "demo"}\n')
    (run_dir / "metrics/runtime_receipt.json").write_text('{"failure": null, "launch_status": 0}\n')
    (run_dir / "metrics/events.jsonl").write_text('{"kind": "ready", "t": 1}\n')
    (run_dir / "metrics/summary.json").write_text('{"terminal_state": "TRACKING_SUCCESS"}\n')
    (run_dir / "metrics/safety_trace.jsonl").write_text('{"kind": "header"}\n' * 100)

    archive_dir = tmp_path / "archives"
    view_parallel = tmp_path / "view-parallel"
    archives, restored = archive_batch.run_batch(
        runs_dir=runs_dir, archive_dir=archive_dir, scoring_view=view_parallel,
        jobs=2, zstd_threads=1,
    )
    assert len(archives) == 1 and len(restored) == 1
    assert (archive_dir / f"{run_id}.tar.zst.sha256").is_file()

    # Cross-check byte-exact output against the frozen campaign restore-scoring-view.py.
    frozen_restore = Path(__file__).resolve().parents[3] / "experiments/paper-safety-v4.1/restore-scoring-view.py"
    if frozen_restore.is_file():
        view_ref = tmp_path / "view-ref"
        subprocess.run([sys.executable, str(frozen_restore), str(view_ref), str(archives[0])], check=True)
        for rel in ("config/case.json", "metrics/runtime_receipt.json", "metrics/events.jsonl",
                    "metrics/summary.json", "metrics/safety_trace.jsonl.gz"):
            assert (view_parallel / run_id / rel).read_bytes() == (view_ref / run_id / rel).read_bytes()

    # Corrupted archive must be rejected.
    bad_view = tmp_path / "view-bad"
    bad_view.mkdir()
    archives[0].write_bytes(archives[0].read_bytes() + b"corrupt")
    with pytest.raises(ValueError, match="checksum mismatch"):
        archive_batch.restore_one(archives[0], bad_view)


def test_resolve_worker_cpusets_smt_aligns_l3_domains(monkeypatch):
    # Simulate a 16-core / 32-thread dual-CCD CPU: cores 0..7 -> L3 0, cores 8..15 -> L3 1.
    phys = tuple(range(0, 32, 2))
    monkeypatch.setattr(bench_run, "_smt_siblings", lambda c: (c, c + 1))
    monkeypatch.setattr(bench_run, "_l3_cache_id", lambda c: 0 if c < 16 else 1)

    smt = bench_run.resolve_worker_cpusets(phys, 2, 7, sim_rtf=1.0, pinning="smt")
    assert smt == ["0-13", "16-29"]

    phys_only = bench_run.resolve_worker_cpusets(phys, 2, 6, sim_rtf=1.0, pinning="physical")
    assert phys_only == ["0,2,4,6,8,10", "12,14,16,18,20,22"]

    unpinned = bench_run.resolve_worker_cpusets(phys, 2, 6, sim_rtf=1.0, pinning="none")
    assert unpinned == [None, None]
