#!/usr/bin/env python3
"""Single-host POSIX campaign queue. Run one worker per isolated ROS environment."""

import argparse
from contextlib import ExitStack, contextmanager
import fcntl
import itertools
import json
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile
import time
import uuid

import runtime_envelope
from worker_isolation import is_shm_isolated, lifecycle_module

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'agc_sim'))
from agc_sim.render_fidelity import (  # noqa: E402
    COMPAT_FIDELITY_PRESET, EVALUATION_PRESETS, FIDELITY_PRESETS, resolve_fidelity_preset,
)

TOOL = Path(__file__).resolve()
DEFAULTS = dict(backend='lightweight', step_mode='realtime', sim_rtf='auto',
                reuse_launch=1, obs_horizon_s=0, mode='headless')
OPTIONAL = dict(command_source={'rl', 'baseline'}, research_arm={'coop', 'noncoop'},
                target_source={'air_fusion', 'gt_adapter'}, safety_enforce={'on', 'off'},
                fidelity_preset={*FIDELITY_PRESETS, COMPAT_FIDELITY_PRESET})
STATES = ('pending', 'running', 'done', 'failed')


def read_json(path):
    with path.open(encoding='utf-8') as stream:
        doc = json.load(stream)
    if not isinstance(doc, dict):
        raise ValueError(f'{path}: expected an object')
    return doc


def sync_dir(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def atomic_text(path, value):
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
        stream.write(value)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(stream.name, path)
    sync_dir(path.parent)


def write_json(path, doc):
    atomic_text(path, json.dumps(doc, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def move(src, dst):
    if dst.exists():  # All queue transitions hold the same short transaction lock.
        raise FileExistsError(dst)
    os.rename(src, dst)
    sync_dir(dst.parent)
    if src.parent != dst.parent:
        sync_dir(src.parent)


@contextmanager
def lock(path, *, blocking=True):
    with path.open('a+b') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | (0 if blocking else fcntl.LOCK_NB))
        except BlockingIOError:
            yield None
        else:
            yield stream.fileno()  # Close, not LOCK_UN: child may still own the open description.


def yaml_grid(text):
    """Restricted YAML: mappings, scalar lists (block or flow), JSON-style quoted strings."""
    def scalar(s):
        try:
            return json.loads(s)
        except ValueError:
            if s.startswith('[') and s.endswith(']'):
                return [scalar(v.strip()) for v in s[1:-1].split(',')]
            if re.fullmatch(r'[A-Za-z_][A-Za-z0-9_.-]*', s):
                return s
            raise ValueError(f'unsupported YAML value: {s!r}') from None

    lines = [(len(s) - len(s.lstrip(' ')), s.strip()) for line in text.splitlines()
             if (s := line.split('#', 1)[0].rstrip()).strip() and s.strip() not in ('---', '...')]

    def block(i, depth):
        is_list = lines[i][1].startswith('- ')
        out = [] if is_list else {}
        while i < len(lines) and lines[i][0] == depth:
            s, i = lines[i][1], i + 1
            if is_list:
                if not s.startswith('- '):
                    raise ValueError(f'invalid YAML list item: {s}')
                out.append(scalar(s[2:].strip()))
                continue
            key, sep, value = s.partition(':')
            if not sep or key.strip() in out:
                raise ValueError(f'invalid or duplicate YAML key: {s}')
            if not value.strip() and i < len(lines) and lines[i][0] > depth:
                out[key.strip()], i = block(i, lines[i][0])
            else:
                out[key.strip()] = scalar(value.strip())
        return out, i

    if not lines or lines[0][0] != 0:
        raise ValueError('YAML grid must start with a top-level mapping')
    doc, end = block(0, 0)
    if end != len(lines):
        raise ValueError('invalid YAML indentation')
    return doc


def component(value, max_len=64):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', value) or len(value) > max_len:
        raise ValueError(f'invalid path component: {value!r}')
    return value


def load_grid(path):
    text = path.read_text(encoding='utf-8')
    doc = yaml_grid(text) if path.suffix.lower() in ('.yaml', '.yml') and not text.lstrip().startswith('{') else json.loads(text)
    if not isinstance(doc, dict) or set(doc) - {'campaign', 'scenes', 'arms', 'seeds', 'defaults', *DEFAULTS, *OPTIONAL}:
        raise ValueError('invalid grid keys')
    scenes, arms, seeds = (doc.get(k) for k in ('scenes', 'arms', 'seeds'))
    if isinstance(arms, list) and all(isinstance(a, str) for a in arms) and len(set(arms)) == len(arms):
        arms = {a: {'research_arm': a} if a in OPTIONAL['research_arm'] else {} for a in arms}
    if not isinstance(arms, dict) or not arms or not isinstance(scenes, list) or not scenes or not isinstance(seeds, list) or not seeds:
        raise ValueError('grid needs nonempty scenes, arms and seeds')
    scenes = [component(s, 40) for s in scenes]
    if any(type(s) is not int or not 0 <= s < 2**31 for s in seeds) or len(set(seeds)) != len(seeds) or len(set(scenes)) != len(scenes):
        raise ValueError('scenes and nonnegative 32-bit seeds must be unique')
    defaults = doc.get('defaults', {})
    if not isinstance(defaults, dict) or set(defaults) - (DEFAULTS.keys() | OPTIONAL.keys()):
        raise ValueError('invalid defaults')
    tasks = {}
    for scene, arm, seed in itertools.product(scenes, arms, seeds):
        overrides = arms[component(arm)]
        if not isinstance(overrides, dict) or set(overrides) - (DEFAULTS.keys() | OPTIONAL.keys()):
            raise ValueError(f'invalid overrides for {arm}')
        selected = {k: doc[k] for k in DEFAULTS.keys() | OPTIONAL.keys() if k in doc} | defaults | overrides
        for key, allowed in (dict(backend={'lightweight', 'full'}, mode={'headless', 'gui'},
                                  step_mode={'realtime', 'lockstep_sync'}) | OPTIONAL).items():
            if key in selected and (not isinstance(selected[key], str) or selected[key] not in allowed):
                raise ValueError(f'invalid {key}: {selected[key]!r}')
        cfg = DEFAULTS | selected
        if 'fidelity_preset' in selected:
            mode = selected.get('mode')
            profile = resolve_fidelity_preset(cfg['fidelity_preset'], backend=selected.get('backend'),
                                              headless=None if mode is None else mode == 'headless',
                                              step_mode=selected.get('step_mode'))
            cfg.update(backend=profile['backend'], step_mode=profile['step_mode'],
                       mode='headless' if profile['headless'] else 'gui')
        for key in ('sim_rtf', 'obs_horizon_s'):
            v = cfg[key]
            if key == 'sim_rtf' and v == 'auto':
                continue
            if type(v) not in (int, float) or not (0 <= v < float('inf')) or (key == 'sim_rtf' and v == 0):
                raise ValueError(f'invalid {key}: {v!r}')
        if cfg['step_mode'] == 'lockstep_sync' and cfg['sim_rtf'] == 'auto':
            raise ValueError('lockstep_sync batch tasks require an explicit positive sim_rtf cap')
        if type(cfg['reuse_launch']) is not int or cfg['reuse_launch'] != 1:
            raise ValueError('batch tasks are single-episode; reuse_launch must be 1')
        task_id = f't{len(tasks):08d}'
        tasks[task_id] = dict(id=task_id, scene=scene, arm=arm, seed=seed, config=cfg)
    return doc.get('campaign'), tasks


class Queue:
    def __init__(self, run_dir):
        self.run_dir = run_dir
        self.path = run_dir / 'queue'
        self.tx = self.path / '.lock'
        self.experiments = run_dir.parents[1]

    def initialize(self, tasks):
        self.run_dir.mkdir(parents=True)  # Exclusive; never repurpose an existing run directory.
        sync_dir(self.run_dir.parent)
        staging = self.run_dir / '.queue-init'
        staging.mkdir()
        for name in (*STATES, 'attempts'):
            (staging / name).mkdir()
        write_json(staging / 'manifest.json', {'schema': 'agc-batch-queue-v1', 'tasks': tasks})
        for task_id in tasks:
            write_json(staging / 'pending' / f'{task_id}.json', {'attempts': []})
        move(staging, self.path)

    def tasks(self):
        doc = read_json(self.path / 'manifest.json')
        if doc.get('schema') != 'agc-batch-queue-v1' or not isinstance(doc.get('tasks'), dict) or not doc['tasks']:
            raise ValueError('invalid queue manifest')
        return doc['tasks']

    def attempt_file(self, run_id):
        return self.path / 'attempts' / (run_id + '.json')

    def artifacts(self, task, run_id):
        base = self.run_dir.parent / run_id
        ep = base / 'episodes' / f"ep_{task['scene']}_{task['seed']}"
        return (base / 'metrics' / 'report.json', ep / 'lifecycle.json',
                ep / 'metrics' / 'startup_timeline.json',
                self.experiments / 'mission-eval' / run_id / 'metrics' / 'summary.json')

    def settle(self, running, doc):
        task_id, _, run_id = running.stem.split('.')
        record = read_json(running)
        outcome = doc['result']['outcome'] if doc else 'not_started'
        if outcome not in ('not_started', 'interrupted', 'infra', 'success', 'mission_failure', 'aborted', 'unsupported'):
            raise ValueError(f'unknown attempt outcome: {outcome!r}')
        if doc and run_id not in record['attempts']:
            record['attempts'].append(run_id)
            write_json(running, record)
        state = 'pending' if outcome in ('not_started', 'interrupted') else ('failed' if outcome == 'infra' else 'done')
        move(running, self.path / state / (task_id + '.json'))

    def recover(self, tasks, lifecycle):
        with lock(self.tx):
            for running in sorted((self.path / 'running').glob('*.json')):
                task_id, _, run_id = running.stem.split('.')
                with lock(self.path / (task_id + '.lock'), blocking=False) as fd:
                    if fd is None:
                        continue
                    meta = self.attempt_file(run_id)
                    doc = read_json(meta) if meta.exists() else None
                    if doc is not None and (doc.get('run_id') != run_id or ('result' in doc and not doc['result'])):
                        raise ValueError(f'invalid attempt metadata: {meta}')
                    if doc and not self.inactive(tasks[task_id], doc, lifecycle):
                        continue
                    if doc and not doc.get('result'):
                        result = self.evidence(tasks[task_id], doc, returncode=doc.get('returncode'))
                        if (result['reason'] == 'runner_report_missing' and doc.get('returncode') is None
                                and not result.get('terminal_summary') and not result.get('summary_invalid')):
                            result.update(outcome='interrupted', reason='lost_owner_before_runner_receipt')
                        elif doc.get('returncode') is None:
                            result.update(outcome='infra', reason='runner_exit_unverified', prior_reason=result['reason'])
                        doc['result'] = result
                        doc.setdefault('ended_unix_s', doc['heartbeat_unix_s'])
                        doc.setdefault('timing_complete', False)
                        write_json(meta, doc)
                    self.settle(running, doc)

    def inactive(self, task, doc, lifecycle):
        boot = lifecycle.boot_id()
        if boot and doc['boot_id'] and doc['boot_id'] != boot:
            return True  # Queue contract is a single host even when workers use separate PID namespaces.
        if doc.get('cleanup_confirmed') is True:
            return True
        if doc.get('scope_identity') and doc['scope_owned']:
            return lifecycle.scope_status(doc['scope_identity'])[0] == 'inactive'
        path = self.artifacts(task, doc['run_id'])[1]
        if not path.exists():
            return True  # Runner persists lifecycle before crossing the launch boundary.
        art = read_json(path)
        return art.get('confirmed') is True or bool(
            art.get('scope_identity') and not art.get('scope_inherited')
            and lifecycle.scope_status(art['scope_identity'])[0] == 'inactive')

    def evidence(self, task, doc, returncode):
        from perf_baseline import batch_evidence
        return batch_evidence(task, doc['run_id'], self.artifacts(task, doc['run_id']),
                              self.experiments, returncode)

    def episode_command(self, task, run_id, worker_id=None):
        cmd = [sys.executable, str(TOOL.with_name('episode_runner.py')), '--campaign', self.run_dir.parent.name,
               '--run-id', run_id, '--episode-run-id', run_id, '--scenes', task['scene'],
               '--seeds', str(task['seed'])]
        if worker_id is not None:
            cmd += ['--worker-id', str(worker_id)]
        for name, value in task['config'].items():
            cmd += ['--' + name.replace('_', '-'), str(value)]
        return cmd

    def execute(self, running, inherited_fds):
        task_id, worker, run_id = running.stem.split('.')
        worker, task, lifecycle = int(worker[1:]), self.tasks()[task_id], lifecycle_module()
        isolated = is_shm_isolated()
        env = dict(os.environ)
        if isolated:
            env['AGC_WORKER_ID'] = str(worker)
        else:
            env.pop('AGC_WORKER_ID', None)
        env.pop('AGC_STARTUP_TIMELINE_PATH', None)
        cmd = self.episode_command(task, run_id, worker if isolated else None)
        scope = lifecycle.inherited_scope(env)
        owns_scope = scope is None
        started, meta, rc = time.monotonic(), self.attempt_file(run_id), None
        doc = dict(run_id=run_id, worker_id=worker, boot_id=lifecycle.boot_id(), pid=os.getpid(),
                   started_unix_s=time.time(), command=cmd, scope_owned=owns_scope)
        try:
            config = task['config']
            native_full = (not isolated and config['backend'] == 'full' and config['mode'] == 'headless'
                           and config.get('fidelity_preset') not in EVALUATION_PRESETS)
            cmd, env = runtime_envelope.build_command(cmd, env, isolate=native_full, resource_scope=False)
            if native_full:
                env['AGC_SINGLE_ISOLATION'] = 'off'  # Resolve the optional wrapper once, outside the runner.
            if owns_scope:
                cmd, env, scope, _, _ = lifecycle.prepare_scope(cmd, env, worker_id=worker, run_id=run_id)
            doc.update(command=cmd, scope_identity=scope, scope_unit=scope['scope_unit'] if scope else None,
                       heartbeat_unix_s=time.time())
            write_json(meta, doc)
            with meta.with_suffix('.log').open('xb') as log:
                proc = subprocess.Popen(cmd, env=env, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                        start_new_session=True, pass_fds=inherited_fds)
                while True:
                    try:
                        rc = proc.wait(timeout=5)
                        break
                    except subprocess.TimeoutExpired:
                        doc.update(heartbeat_unix_s=time.time(), runner_pid=proc.pid)
                        write_json(meta, doc)
            doc.update(returncode=rc, ended_unix_s=time.time(), wall_s=time.monotonic() - started,
                       timing_complete=True)
            if scope and owns_scope:
                cleanup = lifecycle.reap_scope(scope, proc=proc)
                doc['cleanup_confirmed'] = cleanup['confirmed']
            write_json(meta, doc)
            result = self.evidence(task, doc, rc)
        except (OSError, RuntimeError, ValueError) as exc:
            doc.setdefault('heartbeat_unix_s', time.time())
            result = dict(outcome='infra', reason=str(exc))
        doc.update(ended_unix_s=time.time(), wall_s=time.monotonic() - started, timing_complete=True, result=result)
        if not self.inactive(task, doc, lifecycle):
            result.update(outcome='infra', reason='cleanup_unconfirmed', prior_reason=result.get('reason'))
            write_json(meta, doc)
            return 3
        write_json(meta, doc)
        with lock(self.tx):
            self.settle(running, doc)
        return 0

    def work(self, worker, tasks, fds=()):
        with lock(self.path / f'.worker-{worker}.lock', blocking=False) as worker_fd:
            if worker_fd is None:
                return 3
            while True:
                with _claim(self, worker, tasks) as claim:
                    if claim is None:
                        return 0
                    running, task_fd = claim
                    held = (*fds, worker_fd, task_fd)
                    rc = subprocess.run([sys.executable, str(TOOL), '--_execute', str(running),
                                         *map(str, held)], pass_fds=held).returncode
                    if rc:
                        return rc


@contextmanager
def _claim(queue, worker, tasks):
    # Retain the task lock across spawn and execution, but not the queue transaction lock.
    with ExitStack() as held:
        with lock(queue.tx):
            if any((queue.path / 'running').glob(f'*.w{worker}.*.json')):
                raise RuntimeError(f'worker {worker} has an unresolved running claim; resume after ownership is verified')
            candidate = next(iter(sorted((queue.path / 'pending').glob('*.json'))), None)
            claim = None
            if candidate:
                task = tasks[candidate.stem]
                fd = held.enter_context(lock(queue.path / (candidate.stem + '.lock'), blocking=False))
                if fd is None:
                    raise RuntimeError(f'pending task {candidate.stem} is locked')
                run_id = f"{task['scene']}-{task['seed']}-b{uuid.uuid4().hex}"
                dst = queue.path / 'running' / f'{candidate.stem}.w{worker}.{run_id}.json'
                move(candidate, dst)
                claim = (dst, fd)
        yield claim


def main(argv=None):
    from perf_baseline import publish_batch_report
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ['--_execute']:
        path = Path(argv[1])
        queue = Queue(path.parents[2])
        task_id, worker, _ = path.stem.split('.')
        fds = tuple(map(int, argv[2:]))
        if len(fds) not in (2, 3) or path.parent != queue.path / 'running':
            raise ValueError('invalid internal queue invocation')
        for fd, expected in zip(fds[-2:], (queue.path / f'.worker-{worker[1:]}.lock',
                                          queue.path / f'{task_id}.lock')):
            if not os.path.samestat(os.fstat(fd), expected.stat()):
                raise ValueError('missing inherited queue ownership descriptor')
        return queue.execute(path, fds)
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('grid', nargs='?', type=Path, help='JSON or restricted YAML campaign grid')
    ap.add_argument('--campaign')
    run = ap.add_mutually_exclusive_group()
    run.add_argument('--run-id')
    run.add_argument('--resume', metavar='RUN_ID')
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--init-only', action='store_true')
    mode.add_argument('--worker-only', action='store_true')
    ap.add_argument('--worker-id', type=int, choices=range(201), metavar='0..200', default=os.getenv('AGC_WORKER_ID', '0'))
    ap.add_argument('--archive', action='store_true')
    args = ap.parse_args(argv)
    if (args.worker_only and not args.resume) or (args.init_only and (args.resume or args.archive)):
        ap.error('--worker-only requires --resume; --init-only only initializes a new campaign')
    try:
        grid_name, tasks = load_grid(args.grid) if args.grid else (None, None)
        campaign = component(args.campaign or grid_name)
        if campaign == 'mission-eval' or (grid_name and grid_name != campaign):
            raise ValueError('campaign must match the grid and be distinct from mission-eval')
        run_id = component(args.resume or args.run_id or time.strftime('%Y%m%d-%H%M%S-') + uuid.uuid4().hex[:12])
        queue = Queue(ROOT / 'experiments' / campaign / run_id)
        if args.resume:
            frozen = queue.tasks()
            if tasks is not None and tasks != frozen:
                raise ValueError('resume grid differs from the frozen task manifest')
            tasks = frozen
            queue.recover(tasks, lifecycle_module())
        elif tasks is not None:
            queue.initialize(tasks)
        else:
            raise ValueError('a grid is required to initialize the queue')
        print(queue.run_dir, flush=True)
        if args.init_only:
            return 0
        isolated = is_shm_isolated()
        if not isolated and (args.worker_only or args.worker_id != 0):
            raise ValueError('multi-worker queue consumers require the worker isolation wrapper or a container')
        if isolated:
            rc = queue.work(args.worker_id, tasks)
        else:
            with lock(queue.experiments / '.batch-native.lock', blocking=False) as fd:
                if fd is None:
                    return 3
                rc = queue.work(0, tasks, (fd,))
        report = publish_batch_report(queue, tasks, archive=args.archive)
        if report is None and (args.archive or not args.worker_only):
            print('[batch_campaign] batch remains open; check pending/running ownership', file=sys.stderr)
            return rc or 3
        return rc or (1 if report and report['counts']['infra_failure'] else 0)
    except (OSError, KeyError, RuntimeError, ValueError) as exc:
        print(f'[batch_campaign] {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
