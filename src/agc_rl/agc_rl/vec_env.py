"""Optional Gymnasium adapter around the same isolated ROS/Gazebo environment."""

from functools import partial
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import uuid

import gymnasium as gym
import numpy as np

from agc_rl.env import GroundAgcEnv
from agc_rl.vec_runtime import exchange, read_message, send_message, workspace_tools


class GymGroundAgcEnv(gym.Env):
    """A cold-reset, discrete-action sampler; the core does not define a reward."""

    def __init__(self, root, scene, worker_id, cpuset, sim_rtf, memory_max='8G'):
        self.root, self.scene = Path(root).resolve(), scene
        self.worker_id, self.cpuset = worker_id, cpuset
        self.sim_rtf, self.memory_max = sim_rtf, memory_max
        cfg, self.metadata, action, obs = GroundAgcEnv.describe(scene, step_mode='lockstep_sync')
        self.action_space = gym.spaces.Discrete(action.n)
        low = np.full(obs.dim, obs.low, dtype=np.float32)
        high = np.full(obs.dim, obs.high, dtype=np.float32)
        for field in ('pose_x_over_norm', 'pose_y_over_norm'):
            high[obs.fields.index(field)] = 2.0  # Actual bound of the frozen observation builder.
        if float(cfg['obs_noise_sigma']) > 0:
            low[:], high[:] = -np.inf, np.inf  # Gaussian noise must not be clipped by the wrapper.
        self.observation_space = gym.spaces.Box(low, high, dtype=np.float32)
        self._proc = self._scope = self._conn = self._stream = self._environment = None

    def _launch(self, seed):
        worker, lifecycle, _ = workspace_tools(self.root)
        worker.worker_ports(self.worker_id)
        if not 0 < float(self.sim_rtf) <= 15:
            raise ValueError('simulation requires a positive RTF cap ≤ 15')
        build = self.root / 'toolchain/PX4-Autopilot/build/px4_sitl_default'
        if any(path.is_relative_to('/tmp') for path in (self.root, build.resolve())):
            raise ValueError('workspace and PX4 build must be outside the worker’s private /tmp')
        if not (build / 'bin/px4').is_file():
            raise FileNotFoundError(build / 'bin/px4')
        out = self.root / 'experiments' / 'rl-vector'
        out.mkdir(parents=True, exist_ok=True)
        run_id = 'vec-w%d-%s' % (self.worker_id, uuid.uuid4().hex)
        run_dir = out / run_id
        run_dir.mkdir(mode=0o700)
        # /tmp is private inside the worker; the socket must be on a shared, private path.
        self._environment = tempfile.TemporaryDirectory(prefix='.v-', dir=out)
        address = str(Path(self._environment.name) / 's')
        if len(os.fsencode(address)) >= 108:
            raise ValueError('workspace path is too long for a Unix socket')
        env = dict(os.environ, AGC_WORKER_ID=str(self.worker_id))
        cmd = worker.build_unshare_command([
            'unshare', '--pid', '--fork', '--kill-child', '--mount-proc',
            sys.executable, '-m', 'agc_rl.vec_runtime', str(self.root), self.scene,
            str(self.worker_id), str(self.sim_rtf), str(seed), run_id, str(run_dir), address,
        ], self.worker_id, ro_bind_dirs=[build])
        cmd, env, self._scope, _, reason = worker.prepare_worker_scope(
            cmd, env, worker_id=self.worker_id, run_id=run_id, cpuset=self.cpuset,
            memory_max=self.memory_max)
        if not self._scope:
            raise RuntimeError(f'vector sampling requires a user cgroup scope: {reason}')
        self._lifecycle = lifecycle
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
            listener.bind(address)
            listener.listen(1)
            listener.settimeout(0.25)
            with (run_dir / 'launch.log').open('x') as log:
                self._proc = subprocess.Popen(cmd, cwd=self.root, env=env, stdout=log,
                                              stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline and self._proc.poll() is None:
                try:
                    self._conn, _ = listener.accept()
                    break
                except TimeoutError:
                    continue
            else:
                raise RuntimeError(f'isolated vector worker failed to connect; see {run_dir / "launch.log"}')
        self._conn.settimeout(540)  # Cold readiness + deferred start + fresh-input watchdog.
        self._stream = self._conn.makefile('rb')
        ready = read_message(self._stream)
        if ready != {'ready': True}:
            raise RuntimeError(f'isolated vector launch failed: {ready}; see {run_dir / "launch.log"}')

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.close()
        # Every Gym reset is a cold simulator reset, including autoreset and same seed calls.
        effective_seed = int(self.np_random.integers(0, 2**31) if seed is None else seed)
        if not 0 <= effective_seed < 2**31:
            raise ValueError('seed must fit a nonnegative signed 32-bit ROS parameter')
        try:
            self._launch(effective_seed)
            obs, info = exchange(self._conn, self._stream, ['reset', effective_seed, options or {}])
            return np.asarray(obs, dtype=self.observation_space.dtype), info
        except BaseException:
            self.close()
            raise

    def step(self, action):
        if not self.action_space.contains(action):
            raise ValueError(f'invalid discrete action: {action!r}')
        if self._conn is None:
            raise gym.error.ResetNeeded('reset the isolated simulation before step')
        try:
            obs, reward, terminated, truncated, info = exchange(
                self._conn, self._stream, ['step', int(action)])
        except BaseException:
            self.close()
            raise
        return np.asarray(obs, dtype=self.observation_space.dtype), reward, terminated, truncated, info

    def close(self):
        if self._stream is not None:
            self._stream.close()
            self._stream = None
        if self._conn is not None:
            self._conn.close()  # EOF also stops the isolated runtime if this Gym worker dies.
            self._conn = None
        if self._proc is not None:
            try:
                self._proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                pass
            result = self._lifecycle.reap_scope(self._scope, proc=self._proc)
            if not result['confirmed']:
                raise RuntimeError(f'vector worker cleanup unconfirmed: {result.get("error")}')
            self._proc = self._scope = None
        if self._environment is not None:
            self._environment.cleanup()
            self._environment = None


def make_async_vec_env(root, scene, n_workers=2, *, first_worker_id=0, cores_per_worker=4,
                       sim_rtf='auto', memory_max='8G'):
    """Spawn Gym workers; each lazily runs a separate net/mount/SHM namespace."""
    root = Path(root).resolve()
    worker, _, _ = workspace_tools(root)
    resources = worker.plan_worker_resources(worker.available_physical_cpus(), n_workers,
                                            cores_per_worker, sim_rtf=sim_rtf)
    worker.memory_limit_bytes(memory_max)
    if resources.sim_rtf <= 0:
        raise ValueError('vector sampling requires a positive sim_rtf cap')
    for i in range(resources.n_workers):
        worker.worker_ports(first_worker_id + i)
    ok, reason = worker.probe_unshare_capability()
    if not ok:
        raise RuntimeError(f'vector sampling requires private net/SHM namespaces: {reason}')
    factories = [partial(GymGroundAgcEnv, root, scene, first_worker_id + i, cpuset,
                         resources.sim_rtf, memory_max) for i, cpuset in enumerate(resources.cpusets)]
    return gym.vector.AsyncVectorEnv(factories, shared_memory=True, context='spawn')
