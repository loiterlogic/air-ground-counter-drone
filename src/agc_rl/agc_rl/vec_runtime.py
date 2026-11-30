"""Private transport for the Gym process and its AGC network/mount namespace."""

import json
import math
import os
from pathlib import Path
import select
import shlex
import signal
import socket
import subprocess
import sys
import threading

_LIMIT = 1 << 20


def _interrupt_on_peer_exit(conn):
    # POLLRDHUP does not consume requests and fires even while ROS reset is in flight.
    poller = select.poll()
    poller.register(conn, select.POLLRDHUP | select.POLLHUP | select.POLLERR)
    if poller.poll():
        os.kill(os.getpid(), signal.SIGUSR1)


def _interrupt(_signum, _frame):
    raise KeyboardInterrupt


def workspace_tools(root):
    root = Path(root).resolve()
    if not (root / 'scripts/tools/worker_isolation.py').is_file():
        raise ValueError('root must be an AGC workspace with worker_isolation.py')
    sys.path.insert(0, str(root / 'scripts/tools'))
    import worker_isolation
    lifecycle = worker_isolation.lifecycle_module()
    import dds_transport
    return worker_isolation, lifecycle, dds_transport


def read_message(stream):
    raw = stream.readline(_LIMIT + 1)
    if not raw:
        return None
    if len(raw) > _LIMIT or not raw.endswith(b'\n'):
        raise ValueError('invalid vector IPC message size')
    return json.loads(raw)


def send_message(conn, value):
    raw = json.dumps(value, allow_nan=False, separators=(',', ':')).encode() + b'\n'
    if len(raw) > _LIMIT:
        raise ValueError('vector IPC message too large')
    conn.sendall(raw)


def exchange(conn, stream, request):
    send_message(conn, request)
    response = read_message(stream)
    if response is None:
        raise RuntimeError('isolated vector worker disconnected; see launch.log')
    if 'error' in response:
        raise RuntimeError(response['error'])
    return response['result']


def _launch_args(root, scene, ports, sim_rtf, seed, run_id, run_dir, world):
    return ['ros2', 'launch', 'agc_task', 'main.launch.py', f'agc_root:={root}',
            f'gz_args:=-s -r -v 3 --headless-rendering {shlex.quote(str(world))}', 'fidelity_preset:=train_headless',
            'backend:=full', 'command_source:=rl_external', 'safety_enforce:=true',
            'step_mode:=lockstep_sync', 'start_paused:=false', f'sim_rtf:={sim_rtf}',
            f'seed:={seed}', f'scene:={scene}', f'run_id_override:={run_id}',
            f'px4_run_root:={run_dir / "px4"}', f'agent0_port:={ports["agent0_port"]}',
            f'agent1_port:={ports["agent1_port"]}']


def _serve(conn, stream, env, proc, seed, wait_ready=lambda: True):
    ready = False
    for request in iter(lambda: read_message(stream), None):
        if proc.poll() is not None:
            raise RuntimeError(f'launch exited with status {proc.returncode}; see launch.log')
        if request[0] == 'reset' and not ready:
            options = request[2]
            if not isinstance(options, dict) or options.keys() - {'service_wait_s'}:
                raise ValueError('reset options support only service_wait_s for the task services')
            wait = float(options.get('service_wait_s', 60.0))
            if not math.isfinite(wait) or not 0 < wait <= 60:
                raise ValueError('service_wait_s must be in (0, 60]')
            if request[1] != seed:
                raise ValueError('reset seed must match the cold launch seed')
            if not wait_ready():
                raise RuntimeError('full simulation did not pass the cold startup gates; see launch.log')
            obs, info = env.reset(seed=seed, options={
                'service_wait_s': wait, 'single_start_request': True, 'start_wait_s': 90.0})
            if not all(info.get(key) for key in ('started', 'fresh_gate', 'paused_at_reset')):
                raise RuntimeError(f'isolated environment reset did not pass gates: {info}')
            ready = True
            result = obs, info
        elif request[0] == 'step' and ready:
            result = env.step(request[1])
            if result[2] or result[3]:
                ready = False
        else:
            raise ValueError('unexpected vector operation')
        send_message(conn, {'result': result})


def main(argv):
    root, scene, wid, sim_rtf, seed, run_id, run_dir, address = argv
    run_dir = Path(run_dir)
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
        conn.connect(address)
        with conn.makefile('rb') as stream:
            proc = env = monitor = None
            try:
                worker, _, dds = workspace_tools(root)
                if os.environ.get(worker.ENV_SHM_ISOLATED) != '1':
                    raise RuntimeError('isolated worker is missing its private SHM mount')
                worker.apply_worker_dds_env(os.environ, wid, dds, policy='discovery-server')
                os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
                os.environ.pop('ROS_LOCALHOST_ONLY', None)
                os.environ['DISPLAY'] = ''
                # No ROS participant exists before the namespace and DDS environment are ready.
                from ament_index_python.packages import get_package_share_directory
                from agc_rl.env import GroundAgcEnv
                from episode_runner import Monitor, wait_ready
                world = Path(get_package_share_directory('agc_sim')) / 'worlds/agc_world.sdf'
                launch = _launch_args(root, scene, worker.worker_ports(wid), sim_rtf,
                                      seed, run_id, run_dir, world)
                proc = subprocess.Popen(launch, cwd=root)
                env = GroundAgcEnv(scene, step_mode='lockstep_sync')
                monitor = Monitor()
                signal.signal(signal.SIGUSR1, _interrupt)
                watcher = threading.Thread(target=_interrupt_on_peer_exit, args=(conn,), daemon=True)
                watcher.start()
                send_message(conn, {'ready': True})
                _serve(conn, stream, env, proc, int(seed), wait_ready=lambda: wait_ready(
                    monitor, 120.0, require_air=True, require_map_valid=True, launch_proc=proc))
            except (BrokenPipeError, ConnectionResetError, KeyboardInterrupt):
                pass  # Parent closed or was terminated.
            except Exception as exc:
                print(f'[vector] {exc}', file=sys.stderr, flush=True)
                try:
                    send_message(conn, {'error': str(exc)})
                except OSError:
                    pass
                return 1
            finally:
                signal.signal(signal.SIGUSR1, signal.SIG_IGN)
                try:
                    try:
                        if monitor is not None:
                            monitor.destroy_node()
                    finally:
                        if env is not None:
                            env.close()
                finally:
                    if proc is not None and proc.poll() is None:
                        proc.send_signal(signal.SIGINT)
                        try:
                            proc.wait(timeout=15)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait()
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
