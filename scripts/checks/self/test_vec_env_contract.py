"""Gymnasium spawn, command ownership, and isolated adapter RPC (no simulator startup)."""

from pathlib import Path
import socket
import sys
import threading
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/agc_rl'))

# Optional dependency: a module-level skip would discard every test in this directory
# during collection, so the import is deferred into the tests that need it.
def _require_vector_stack():
    gym = pytest.importorskip('gymnasium')
    pytest.importorskip('rclpy')
    pytest.importorskip('agc_msgs.msg')
    from agc_rl import vec_env, vec_runtime
    return gym, vec_env, vec_runtime


def test_space_probe_never_starts_simulation_or_ros(monkeypatch):
    gym, vec_env, _ = _require_vector_stack()
    monkeypatch.setattr(vec_env.GroundAgcEnv, '__init__', lambda *args: pytest.fail('starts ROS'))
    monkeypatch.setattr(vec_env.subprocess, 'Popen', lambda *args, **kwargs: pytest.fail('starts sim'))
    env = vec_env.GymGroundAgcEnv(ROOT, 'custom', 0, '0-3', 2.0)
    assert isinstance(env.action_space, gym.spaces.Discrete)
    assert env.observation_space.high[12] == 2.0
    assert env.observation_space.dtype.name == 'float32'
    with pytest.raises(gym.error.ResetNeeded):
        env.step(0)
    env.close()


def test_factory_uses_real_spawn_shared_memory(monkeypatch):
    _, vec_env, _ = _require_vector_stack()
    worker = SimpleNamespace(available_physical_cpus=lambda: tuple(range(8)),
                             plan_worker_resources=lambda *a, **k: SimpleNamespace(
                                 n_workers=2, sim_rtf=2., cpusets=('0-3', '4-7')),
                             memory_limit_bytes=lambda v: None, worker_ports=lambda i: None,
                             probe_unshare_capability=lambda: (True, 'test'))
    monkeypatch.setattr(vec_env, 'workspace_tools', lambda root: (worker, None, None))
    vector = vec_env.make_async_vec_env(ROOT, 'custom')
    try:
        assert vector.shared_memory
        assert all(proc.__class__.__name__ == 'SpawnProcess' for proc in vector.processes)
        assert vector.num_envs == 2
    finally:
        vector.close(timeout=5)


def test_private_transport_is_lossless_and_eof_stops_worker():
    _, _, vec_runtime = _require_vector_stack()
    class Env:
        def reset(self, **kwargs):
            return [-1.5, 2.0], {'started': True, 'fresh_gate': True, 'paused_at_reset': True}

        def step(self, action):
            return [action, 1.75], 0.0, False, True, {'outcome': {'classification': 'infra'}}

    parent, child = socket.socketpair()
    with parent, child, parent.makefile('rb') as inbox, child.makefile('rb') as requests:
        worker = threading.Thread(target=vec_runtime._serve,
                                  args=(child, requests, Env(), SimpleNamespace(poll=lambda: None), 7))
        worker.start()
        try:
            obs, info = vec_runtime.exchange(parent, inbox, ['reset', 7, {}])
            assert obs == [-1.5, 2.0] and info['paused_at_reset']
            assert vec_runtime.exchange(parent, inbox, ['step', 3]) == [
                [3, 1.75], 0.0, False, True, {'outcome': {'classification': 'infra'}}]
        finally:
            parent.shutdown(socket.SHUT_WR)
            worker.join(timeout=2)
        assert not worker.is_alive()


def test_reset_does_not_send_task_start_before_cold_readiness():
    _, _, vec_runtime = _require_vector_stack()
    class Env:
        def reset(self, **kwargs):
            pytest.fail('task start sent before readiness')

    parent, child = socket.socketpair()
    with parent, child, child.makefile('rb') as requests:
        vec_runtime.send_message(parent, ['reset', 7, {}])
        with pytest.raises(RuntimeError, match='cold startup gates'):
            vec_runtime._serve(child, requests, Env(), SimpleNamespace(poll=lambda: None), 7,
                               wait_ready=lambda: False)


def test_launch_uses_single_safe_command_source_and_private_px4(tmp_path):
    _, _, vec_runtime = _require_vector_stack()
    argv = vec_runtime._launch_args(ROOT, 'custom', {'agent0_port': 8898, 'agent1_port': 8899},
                                    2.5, 123, 'vec-id', tmp_path, Path('/sim/world.sdf'))
    assert argv[:4] == ['ros2', 'launch', 'agc_task', 'main.launch.py']
    assert {'command_source:=rl_external', 'safety_enforce:=true', 'step_mode:=lockstep_sync',
            'sim_rtf:=2.5', 'seed:=123', f'px4_run_root:={tmp_path / "px4"}'} <= set(argv)
