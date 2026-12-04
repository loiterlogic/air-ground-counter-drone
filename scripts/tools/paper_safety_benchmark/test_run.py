"""Offline tests for multi-worker isolation and sim_rtf launch wiring in run.py."""

from pathlib import Path

from run import worker_extra_launch_args, worker_unshare_command


def test_worker_extra_launch_args_distinct_ports_and_sim_rtf():
    runtime = {"backend": "full", "mode": "headless", "sim_rtf": 2.0}
    a0 = worker_extra_launch_args(runtime, 0, "run-a")
    a1 = worker_extra_launch_args(runtime, 1, "run-b")
    assert "agent0_port:=8888" in a0 and "agent1_port:=8889" in a0
    assert "agent0_port:=8898" in a1 and "agent1_port:=8899" in a1
    assert "sim_rtf:=2.0" in a0 and "sim_rtf:=2.0" in a1
    a_override = worker_extra_launch_args(runtime, 0, "run-c", sim_rtf_override=1.5)
    assert "sim_rtf:=1.5" in a_override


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
