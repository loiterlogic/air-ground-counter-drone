#!/usr/bin/env python3
"""Opt-in Linux/ROS/Gazebo resilience gate; each live fault runs in a new isolated stack."""
from __future__ import annotations

import argparse
from collections import deque
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
for subdir in ('demo', 'lib', 'tools'):
    sys.path.insert(0, str(ROOT / 'scripts' / subdir))

import blackbox
import checklib
import common
import dds_transport
from evidence import launch_log_evidence
import worker_isolation
from summary_schema import load_summary

FAULTS = {
    'perception': ('agc_perception_container', 'BODY_INVALID', 'odom_progress_timeout'),
    'planner': ('ground_policy_rl', 'NO_COMMAND', 'command_progress_timeout'),
    'bridge': ('ros_gz_bridge', 'CLOCK_ANOMALY', 'clock_progress_timeout'),
}


def children(pid):
    listing = Path(f'/proc/{pid}/task/{pid}/children')
    try:
        return [int(v) for v in listing.read_text().split()]
    except FileNotFoundError:
        return []


def direct_children(proc):
    """Only this Popen'd ros2 launch's direct children, never a host process-name sweep."""
    for pid in children(proc.pid) if proc.poll() is None else ():
        try:
            args = (Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\x00'))
        except FileNotFoundError:
            continue
        executable = os.fsdecode(args[0]).rsplit('/', 1)[-1]
        names = {os.fsdecode(x).removeprefix('__node:=') for x in args if x.startswith(b'__node:=')}
        yield pid, names or {executable}


def fault_child(proc, name):
    matches = [pid for pid, names in direct_children(proc) if name in names]
    if len(matches) != 1:
        raise RuntimeError(f'expected exactly one owned {name} child, got {matches}')
    pid = matches[0]
    fd = os.pidfd_open(pid)
    try:
        # Recheck after opening the pidfd; verify real parent, not cached launch output or argv alone.
        if not any(p == pid and name in names for p, names in direct_children(proc)):
            raise RuntimeError(f'{name} changed ownership before injection')
        started = time.monotonic()
        signal.pidfd_send_signal(fd, signal.SIGKILL)
        return pid, started
    finally:
        os.close(fd)


def stop_launch(proc):
    # Gracefully stop the exact launch leader; the host scope verifies/reaps the entire tree.
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
    return proc.wait(timeout=12)


def zero_twist(msg):
    return all(abs(getattr(v, k)) <= 1e-9 for v in (msg.linear, msg.angular) for k in ('x', 'y', 'z'))


def deadman_evidence(line):
    """A native Gazebo *execution* message, not a ROS-side command or wall-to-sim estimate."""
    try:
        data = json.loads(line)
        stopped = all(abs(group.get(k, 0)) <= 1e-9
                      for group in (data.get('linear', {}), data.get('angular', {}))
                      for k in ('x', 'y', 'z'))
        if not stopped:
            return False, None
        for meta in data.get('header', {}).get('data', []):
            if meta.get('key') == 'deadman_intent_age_ns':
                ns = int(meta['value'][0])
                return True, ns / 1_000_000_000 if ns >= 0 else None
        return True, None
    except (ValueError, TypeError, AttributeError, IndexError, KeyError):
        return None, None


def read_gz(rows, proc):
    for line in proc.stdout:
        stopped, elapsed = deadman_evidence(line)
        if stopped is not None:
            rows.append((time.monotonic(), stopped, elapsed))


def wait_until(node, predicate, timeout, *, watching=None):
    import rclpy

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if watching is not None and watching.poll() is not None:
            raise RuntimeError(f'launch exited early ({watching.returncode})')
        value = predicate()
        if value is not None and value is not False:
            return value
        rclpy.spin_once(node, timeout_sec=min(0.01, max(0.0, deadline - time.monotonic())))
    raise TimeoutError(f'no expected observation within {timeout} s')


def future_result(node, future, timeout, proc):
    wait_until(node, future.done, timeout, watching=proc)
    return future.result()


def rss_kib(proc):
    """Read stable long-lived processes; never treat missing RSS as zero."""
    metrics = {}
    for pid, names in direct_children(proc):
        name = next(iter(names & {'agc_perception_container', 'agc_air_container', 'task_manager',
                                 'run_logger', 'ground_safety_filter'}), None)
        if name:
            for line in Path(f'/proc/{pid}/status').read_text().splitlines():
                if line.startswith('VmRSS:'):
                    metrics[name] = int(line.split()[1])
                    break
    return metrics


def reset_soak(node, proc, args, mission, abort, permits, epochs, result, state):
    from agc_msgs.action import RunMission
    from agc_msgs.msg import AgcTaskState, AirControlPermit
    from std_srvs.srv import Trigger

    rounds = result['rounds'] = []
    for i in range(args.resets):
        row = {'round': i + 1, 'passed': False}
        rounds.append(row)
        started = time.monotonic()
        prev = epochs[-1][1] if epochs else -1
        goal = future_result(node, mission.send_goal_async(RunMission.Goal(start_only=True)),
                             10.0, proc)
        if not goal.accepted:
            raise RuntimeError('RunMission rejected start')
        action = future_result(node, goal.get_result_async(), args.timeout, proc).result
        row.update(episode_epoch=action.episode_epoch, start_message=action.message)
        if not action.success or action.episode_epoch <= prev:
            raise RuntimeError(f'round {i + 1} did not complete a fresh reset: {action.message}')

        def handoff():
            epoch_event = next((t for t, e in epochs if e == action.episode_epoch and t >= started), None)
            if epoch_event is None:
                return None
            candidate = [(t, p) for t, p in permits if t >= started]
            for _, hold in candidate:
                if hold.mode == AirControlPermit.HOLD and not hold.allowed:
                    for _, track in candidate:
                        if track.mode == AirControlPermit.TRACK and track.allowed and track.epoch_id > hold.epoch_id:
                            return hold.epoch_id, track.epoch_id
            return None

        row['air_epochs'] = wait_until(node, handoff, 2.0, watching=proc)
        if len(rounds) > 1 and row['air_epochs'][0] <= rounds[-2]['air_epochs'][1]:
            raise RuntimeError('reset did not revoke the preceding flight epoch')
        response = future_result(node, abort.call_async(Trigger.Request()), 10.0, proc)
        if not response.success:
            raise RuntimeError(f'abort failed after reset: {response.message}')
        wait_until(node, lambda: state[-1:] == [AgcTaskState.ABORTED], 5.0, watching=proc)
        row['rss_kib'] = rss_kib(proc)
        row['passed'] = True
        common.write_json(str(args.out / 'live.json'), result)

    samples = [row['rss_kib'] for row in rounds]
    required = {'agc_perception_container', 'agc_air_container', 'task_manager',
                'run_logger', 'ground_safety_filter'}
    if not all(required <= sample.keys() for sample in samples):
        raise RuntimeError('missing long-lived process RSS sample')
    if len(samples) >= 3:
        result['rss_growth_kib'] = {k: samples[-1][k] - samples[1][k] for k in sorted(required)}
        if any(delta > args.rss_growth_mib * 1024 for delta in result['rss_growth_kib'].values()):
            raise RuntimeError('RSS growth exceeded configured post-warmup budget')


def live(args):
    import rclpy
    from agc_control.qos_profiles import control_cmd_qos, state_latched_qos
    from agc_msgs.action import RunMission
    from agc_msgs.msg import AgcTaskState, AirControlPermit, AirVehicleStatus, GroundSafetyStatus
    from geometry_msgs.msg import TwistStamped
    from rclpy.action import ActionClient
    from std_msgs.msg import Bool, Int32
    from std_srvs.srv import Trigger

    # A live injection is never permitted on a regular dev/demo graph, even when called directly.
    host_netns = os.environ.get('AGC_SOAK_HOST_NETNS')
    if (not args.run_id or not worker_isolation.is_shm_isolated()
            or not host_netns or os.readlink('/proc/self/ns/net') == host_netns
            or os.environ.get('AGC_SOAK_TOKEN') != args.run_id
            or common.inherited_scope() is None):
        raise RuntimeError('live checks require the private worker envelope and an owned user scope')
    dds_transport.apply(os.environ, policy='discovery-server')
    world = ROOT / 'install/agc_sim/share/agc_sim/worlds/agc_world.sdf'
    command = ['ros2', 'launch', 'agc_task', 'main.launch.py', f'agc_root:={ROOT}',
               f'gz_args:=-s -r -v 3 --headless-rendering {world}', 'backend:=full',
               f'scene:={args.scene}', 'command_source:=rl', 'isolate_gz_bridge:=true',
               f'run_id_override:={args.run_id}', f'px4_run_root:={args.out / "px4"}']
    summary = ROOT / 'experiments' / 'mission-eval' / args.run_id / 'metrics' / 'summary.json'
    result = {'case': args.inner, 'run_id': args.run_id, 'passed': False, 'summary': str(summary)}
    rec = None
    rclpy.init()
    node = rclpy.create_node('resilience_soak_probe')
    mission = ActionClient(node, RunMission, '/agc/task/run_mission')
    abort = node.create_client(Trigger, '/agc/task/abort')
    reset_phase = node.create_client(Trigger, '/agc/air/reset_phase')
    readiness = {}

    def mark_ready(name, value):
        readiness[name] = time.monotonic(), value

    node.create_subscription(Bool, '/agc/scenario/ready', lambda m: mark_ready('scenario', m.data),
                             state_latched_qos())
    node.create_subscription(AirVehicleStatus, '/agc/air/status', lambda m: mark_ready(
        'air', m.schema_version == AirVehicleStatus.VERSION and m.ekf_valid and m.preflight_pass),
        control_cmd_qos())
    status, commands, permits, epochs = (deque(maxlen=512) for _ in range(4))
    state = []
    node.create_subscription(AgcTaskState, '/agc/task/state', lambda m: state.__setitem__(slice(None), [m.state]),
                             state_latched_qos())
    node.create_subscription(Int32, '/agc/scenario/reset_epoch',
                             lambda m: epochs.append((time.monotonic(), m.data)), state_latched_qos())
    node.create_subscription(AirControlPermit, '/agc/air/control_permit',
                             lambda m: permits.append((time.monotonic(), m)), state_latched_qos())
    node.create_subscription(GroundSafetyStatus, '/agc/ground/safety_status',
                             lambda m: status.append((time.monotonic(), m)), state_latched_qos())
    node.create_subscription(TwistStamped, '/agc/ground/cmd_vel',
                             lambda m: commands.append((time.monotonic(), zero_twist(m.twist))), control_cmd_qos())
    try:
        with ExitStack() as resources:
            log = resources.enter_context((args.out / 'launch.log').open('x'))
            proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            resources.callback(stop_launch, proc)
            def ready():
                air_time, air_ok = readiness.get('air', (0, False))
                return (mission.server_is_ready() and abort.service_is_ready() and reset_phase.service_is_ready()
                        and readiness.get('scenario', (0, False))[1]
                        and air_ok and time.monotonic() - air_time < 2.0)
            wait_until(node, ready, args.timeout, watching=proc)
            if args.inner == 'resets':
                reset_soak(node, proc, args, mission, abort, permits, epochs, result, state)
            else:
                label, expected, reason = FAULTS[args.inner]
                gz_rows = deque(maxlen=2048)
                gz = None
                if args.inner == 'bridge':
                    rec = blackbox.BlackboxRecorder(mode='ring', bag_name='bridge_fault', use_sim_time=False)
                    result['blackbox_start'] = rec.start()
                    gz = resources.enter_context(subprocess.Popen(
                        ['stdbuf', '-oL', 'gz', 'topic', '-e', '--json-output', '-t', '/model/agc_car/cmd_vel'],
                        env=os.environ, stdout=subprocess.PIPE, stderr=log, text=True))
                    def stop_gz():
                        if gz.poll() is None:
                            gz.kill()
                        gz.wait(timeout=3)
                    resources.callback(stop_gz)
                    threading.Thread(target=read_gz, args=(gz_rows, gz), daemon=True).start()
                start = future_result(node, mission.send_goal_async(RunMission.Goal(start_only=True)), 10.0, proc)
                if not start.accepted:
                    raise RuntimeError('RunMission rejected start before injection')
                action = future_result(node, start.get_result_async(), args.timeout, proc).result
                if not action.success:
                    raise RuntimeError(f'mission start failed before injection: {action.message}')
                def driving():
                    recent = commands and not commands[-1][1] and time.monotonic() - commands[-1][0] < 0.15
                    return recent and (gz is None or (gz_rows and not gz_rows[-1][1]
                                                       and time.monotonic() - gz_rows[-1][0] < 0.15))
                wait_until(node, driving, args.timeout, watching=proc)
                pid, started = fault_child(proc, label)
                result.update(injected_pid=pid, expected=expected)
                if rec is not None:
                    rec.note_trigger(blackbox.TRIGGER_INFRA_FAILURE)
                def stopped():
                    diagnoses = [(t, m) for t, m in status if t >= started and m.state == expected
                                 and m.enforced and m.v_out == 0 and m.w_out == 0
                                 and m.reason.split(' ', 1)[0] == reason]
                    if diagnoses and commands and commands[-1][0] >= started and commands[-1][1]:
                        return max(diagnoses[0][0], commands[-1][0]) - started
                    return None
                elapsed = wait_until(node, stopped, 0.5, watching=proc)
                result['ros_stop_wall_s'] = elapsed
                result['survivors'] = {n for _, names in direct_children(proc) for n in names} & {'task_manager', 'run_logger'}
                result['survivors'] = sorted(result['survivors'])
                if len(result['survivors']) != 2 or elapsed > 0.5:
                    raise RuntimeError('missing required survivors or ROS stop exceeded 0.5 s')
                if gz is not None:
                    age = wait_until(node, lambda: next((age for t, stopped, age in tuple(gz_rows)
                                                         if t >= started and stopped and age is not None), None),
                                     3.0, watching=proc)
                    result['gazebo_stop_sim_s'] = age
                    if not 0 < age <= 0.3:
                        raise RuntimeError('Gazebo deadman stop exceeded 0.3 sim s')
                if args.inner != 'bridge' and state and state[0] in (1, 2, 3):
                    future_result(node, abort.call_async(Trigger.Request()), 5.0, proc)
        exits = launch_log_evidence(args.out).get('nonzero_child_exits', ())
        crashes = [item for item in exits if item['exit_code'] < 0
                   and item['exit_code'] not in (-signal.SIGINT, -signal.SIGTERM)
                   and item['pid'] != result.get('injected_pid')]
        result['unexpected_child_crashes'] = crashes
        if crashes:
            raise RuntimeError('unplanned signal exit during run or shutdown')
        doc = load_summary(summary)
        if doc.get('run_id') != args.run_id:
            raise RuntimeError('run_logger did not persist this run summary')
        result['passed'] = True
    except (OSError, RuntimeError, ValueError, TimeoutError, subprocess.TimeoutExpired) as exc:
        result['error'] = str(exc)
    finally:
        if rec is not None:
            result['blackbox'] = rec.finish(args.out / 'bags', metrics_dir=args.out)
            if not result['blackbox'].get('persisted') or not result['blackbox'].get('mcap_files'):
                result['passed'] = False
        if args.inner == 'resets':
            rounds = result.get('rounds', ())
            result['reset_failure_rate'] = 1.0 - sum(row['passed'] for row in rounds) / args.resets
        common.write_json(str(args.out / 'live.json'), result)
        mission.destroy()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if result['passed'] else 1


def cold_result(report, expected):
    rows = (report or {}).get('episodes', [])
    is_infra = [row.get('classification') != 'mission' or not row.get('layer_integrity') or
                bool(row.get('unexpected_child_crashes')) for row in rows]
    infra = sum(is_infra)
    crashes = sum(len(row.get('unexpected_child_crashes', ())) for row in rows)
    failures = sum(not failed_infra and (row.get('terminal_state') != 'TRACKING_SUCCESS' or not row.get('pass'))
                   for row, failed_infra in zip(rows, is_infra))
    return {'episodes': len(rows), 'infra_failure_rate': (infra + max(0, expected - len(rows))) / expected,
            'mission_failures': failures, 'crashes': crashes,
            'passed': len(rows) == expected and infra / expected <= 0.01 and not failures and not crashes}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True, help='new absolute evidence directory')
    p.add_argument('--injections', choices=['all', *FAULTS, 'timestamps'])
    p.add_argument('--resets', type=int, default=0)
    p.add_argument('--episodes', type=int, default=0)
    p.add_argument('--timeout', type=float, default=90.0, help='wall timeout per readiness/mission stage')
    p.add_argument('--rss-growth-mib', type=int, default=64)
    p.add_argument('--scene', default='irregular_track')
    p.add_argument('--bond', action='store_true')
    p.add_argument('--inner', choices=[*FAULTS, 'resets'], help=argparse.SUPPRESS)
    p.add_argument('--run-id', help=argparse.SUPPRESS)
    args = p.parse_args(argv)
    if not args.out.is_absolute() or args.resets < 0 or args.episodes < 0 or args.rss_growth_mib < 0 or not 0 < args.timeout <= 600:
        p.error('absolute --out, nonnegative counts/growth and 0 < timeout <= 600 required')
    if args.inner:
        return live(args)
    if not (args.injections or args.resets or args.episodes or args.bond):
        p.error('choose --injections, --resets, --episodes or --bond')
    args.out.mkdir(parents=True, exist_ok=False)
    results = {}
    run_id = 'resilience-' + uuid.uuid4().hex[:16]
    ok, reason = worker_isolation.probe_unshare_capability(private_tmp=False)
    if not ok:
        common.write_json(str(args.out / 'resilience.json'), {'passed': False, 'error': reason})
        return 1

    def run_isolated(case, command, budget):
        env = dict(os.environ, AGC_SOAK_TOKEN=case, ROS_DOMAIN_ID='0', GZ_PARTITION=case,
                   AGC_SOAK_HOST_NETNS=os.readlink('/proc/self/ns/net'),
                   AGC_DDS_TRANSPORT_POLICY='discovery-server')
        env.pop('AGC_WORKER_ID', None)
        plugin = str(ROOT / 'install/agc_sim/lib')
        env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(filter(None, [plugin, env.get('GZ_SIM_SYSTEM_PLUGIN_PATH')]))
        build = ROOT / 'toolchain/PX4-Autopilot/build/px4_sitl_default'
        wrapped = worker_isolation.build_unshare_command(command, worker_id='single', private_tmp=False,
                                                         ro_bind_dirs=[build] if build.is_dir() else [])
        for key in (*dds_transport.MANAGED_ENV_KEYS, 'ROS_LOCALHOST_ONLY'):
            env.pop(key, None)
        cmd, env, identity, backend, note = common.prepare_scope(wrapped, env, run_id=case)
        if identity is None:
            return {'passed': False, 'exit_code': None, 'cleanup_backend': backend,
                    'error': f'owned user scope required for live checks: {note}'}
        with (args.out / f'{case}.log').open('x') as log:
            proc = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                rc = proc.wait(timeout=budget)
            except subprocess.TimeoutExpired:
                rc = None
            finally:
                cleanup = common.reap_scope(identity, proc=proc)
        return {'exit_code': rc, 'cleanup_backend': backend, 'cleanup': cleanup,
                'note': note, 'passed': rc == 0 and cleanup['confirmed']}

    cases = list(FAULTS) if args.injections == 'all' else [args.injections] if args.injections in FAULTS else []
    if args.resets:
        cases.append('resets')
    if args.injections in ('all', 'timestamps'):
        results['timestamps'] = run_isolated(run_id + '-timestamps', [sys.executable,
            str(ROOT / 'scripts/checks/check_safety_layer_live.py'), '--timestamp-faults',
            '--json', str(args.out / 'timestamps.json')], 40.0)
    if args.bond:
        results['bond'] = run_isolated(run_id + '-bond', [sys.executable,
            str(ROOT / 'scripts/checks/check_lifecycle_bond_stop.py'), str(args.out / 'bond')], 150.0)
    for case in cases:
        case_id = run_id + '-' + case
        path = args.out / case
        path.mkdir()
        cmd = [sys.executable, str(Path(__file__).resolve()), '--inner', case, '--run-id', case_id,
               '--out', str(path), '--timeout', str(args.timeout), '--resets', str(args.resets),
               '--scene', args.scene, '--rss-growth-mib', str(args.rss_growth_mib)]
        results[case] = run_isolated(case_id, cmd, (max(1, args.resets) + 3) * (args.timeout + 20))
    if args.episodes:
        cmd = [sys.executable, str(ROOT / 'scripts/tools/episode_runner.py'), '--campaign', 'resilience-soak',
               '--run-id', run_id, '--scenes', args.scene, '--seeds', ','.join(map(str, range(args.episodes))),
               '--backend', 'full', '--command-source', 'rl', '--timeout', str(args.timeout),
               '--ready-timeout-s', str(args.timeout), '--start-timeout-s', str(args.timeout)]
        results['cold'] = run_isolated(run_id + '-cold', cmd, args.episodes * (3 * args.timeout + 30))
        report = ROOT / 'experiments' / 'resilience-soak' / run_id / 'metrics/report.json'
        stats = cold_result(checklib.load_json(report), args.episodes)
        results['cold'].update(report=str(report), **{k: v for k, v in stats.items() if k != 'passed'})
        results['cold']['passed'] &= stats['passed']
    passed = all(row['passed'] for row in results.values())
    common.write_json(str(args.out / 'resilience.json'), {'passed': passed, 'cases': results})
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
