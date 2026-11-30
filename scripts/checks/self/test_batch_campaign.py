"""Offline POSIX queue tests; no ROS imports, renderer or launch required."""

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import batch_campaign as batch
from perf_baseline import publish_batch_report


def grid(tmp_path, text=None):
    path = tmp_path / 'grid.yaml'
    path.write_text(text or '''campaign: bench
scenes: [s08, s09]
seeds:
  - 0
  - 1
arms:
  coop:
    research_arm: coop
    step_mode: lockstep_sync
    sim_rtf: 0.5
  noncoop:
    research_arm: noncoop
''')
    return batch.load_grid(path)


def queue(tmp_path, count=1):
    name, all_tasks = grid(tmp_path)
    tasks = dict(list(all_tasks.items())[:count])
    q = batch.Queue(tmp_path / 'experiments' / name / 'run1')
    q.initialize(tasks)
    return q, tasks


def lifecycle(boot='now', status='inactive'):
    return SimpleNamespace(boot_id=lambda: boot, scope_status=lambda _: (status, None))


def write_attempt(q, running, **overrides):
    run_id = running.stem.split('.')[-1]
    path = q.attempt_file(run_id)
    doc = dict(run_id=run_id, boot_id='now', heartbeat_unix_s=2, started_unix_s=1,
               scope_identity=None, scope_owned=False, **overrides)
    batch.write_json(path, doc)
    return path, doc


def test_grid_validates_paths_parameters_and_frozen_manifest(tmp_path):
    name, tasks = grid(tmp_path)
    assert name == 'bench' and len(tasks) == 8
    assert next(iter(tasks.values()))['config']['sim_rtf'] == 0.5
    for src in ('scenes: [../escape]\narms: [a]\nseeds: [1]',
                'scenes: [a]\narms: [a]\nseeds: [1, 1]',
                'scenes: [a]\narms: [a]\nseeds: [1]\nstep_mode: lockstep_sync',
                'scenes: [a]\narms: [a]\nseeds: [1]\nreuse_launch: 2'):
        with pytest.raises(ValueError):
            grid(tmp_path, src)
    q, tasks = queue(tmp_path)
    with pytest.raises(FileExistsError):
        q.initialize({})
    assert q.tasks() == tasks


@pytest.mark.parametrize(('preset', 'step', 'mode'), [
    ('accept_gui', 'realtime', 'gui'),
    ('eval_headless', 'realtime', 'headless'),
    ('train_headless', 'lockstep_sync', 'headless'),
])
def test_grid_preset_is_resolved_and_forwarded(tmp_path, preset, step, mode):
    _, tasks = grid(tmp_path, f'scenes: [s08]\narms: [a]\nseeds: [1]\n'
                            f'defaults:\n  fidelity_preset: {preset}\n  sim_rtf: 1')
    task, = tasks.values()
    assert task['config']['fidelity_preset'] == preset
    q = batch.Queue(tmp_path / 'test' / 'run1')
    q.initialize(tasks)
    assert q.tasks() == tasks
    cmd = q.episode_command(task, 'r1', worker_id=0)
    for flag, value in (('--fidelity-preset', preset), ('--backend', 'full'),
                        ('--step-mode', step), ('--mode', mode), ('--worker-id', '0')):
        assert cmd.count(flag) == 1 and cmd[cmd.index(flag) + 1] == value


@pytest.mark.parametrize('extra', ['fidelity_preset: invalid', 'fidelity_preset: train_headless'])
def test_grid_rejects_invalid_preset_or_uncapped_lockstep(tmp_path, extra):
    with pytest.raises(ValueError):
        grid(tmp_path, f'scenes: [s08]\narms: [a]\nseeds: [1]\n{extra}')


def test_workers_contend_without_duplicate_claims(tmp_path):
    q, tasks = queue(tmp_path, count=8)
    def consume(worker):
        claimed = []
        while True:
            with batch._claim(q, worker, tasks) as claim:
                if claim is None:
                    return claimed
                running, _ = claim
                claimed.append(running.stem.split('.')[0])
                with batch.lock(q.tx):
                    q.settle(running, {'result': {'outcome': 'success'}})
    with ThreadPoolExecutor(4) as pool:
        seen = sum(pool.map(consume, range(4)), [])
    assert sorted(seen) == sorted(tasks)
    assert len(list((q.path / 'done').glob('*.json'))) == len(tasks)


def test_kernel_lock_survives_worker_sigkill_through_inherited_fd(tmp_path):
    q, tasks = queue(tmp_path)
    script = '''import sys, subprocess, time
from pathlib import Path
import batch_campaign as b
q = b.Queue(Path(sys.argv[1]))
with b._claim(q, 1, q.tasks()) as (running, fd):
    run_id = running.stem.split('.')[-1]
    b.write_json(q.attempt_file(run_id), dict(run_id=run_id, boot_id='now', heartbeat_unix_s=2,
                 started_unix_s=1, scope_identity=None, scope_owned=False))
    child = subprocess.Popen([sys.executable, '-c', 'import sys; sys.stdin.read()'], pass_fds=(fd,))
    print(running, flush=True)
    time.sleep(30)
'''
    read_fd, release_fd = os.pipe()
    env = dict(os.environ, PYTHONPATH=str(batch.TOOL.parent))
    with subprocess.Popen([sys.executable, '-c', script, str(q.run_dir)], env=env,
                          stdin=read_fd, stdout=subprocess.PIPE, text=True, start_new_session=True) as owner:
        os.close(read_fd)
        try:
            assert select.select([owner.stdout], [], [], 3)[0]
            running = Path(owner.stdout.readline().rstrip('\n'))
            owner.kill()
            assert owner.wait(timeout=3) == -signal.SIGKILL
            q.recover(tasks, lifecycle())
            assert running.is_file()
            os.close(release_fd)
            release_fd = None
            # The surviving child is now exiting; stdout EOF is a bounded process barrier.
            assert select.select([owner.stdout], [], [], 3)[0] and not owner.stdout.readline()
        finally:
            if owner.poll() is None:
                os.killpg(owner.pid, signal.SIGKILL)
            if release_fd is not None:
                os.close(release_fd)
    q.recover(tasks, lifecycle())
    pending, = (q.path / 'pending').glob('*.json')
    old, = batch.read_json(pending)['attempts']
    assert batch.read_json(q.attempt_file(old))['result']['outcome'] == 'interrupted'
    with batch._claim(q, 2, tasks) as (retry, _):
        assert retry != running and old not in retry.name
        assert batch.read_json(retry)['attempts'] == [old]


def test_ambiguous_scope_and_corrupt_receipt_are_never_requeued(tmp_path):
    q, tasks = queue(tmp_path)
    task = next(iter(tasks.values()))
    with batch._claim(q, 0, tasks) as (running, _):
        meta, doc = write_attempt(q, running)
        doc.update(scope_identity={'scope_unit': 'old'}, scope_owned=True)
        batch.write_json(meta, doc)
        report = q.artifacts(task, doc['run_id'])[0]
        report.parent.mkdir(parents=True)
        report.write_text('{bad')
    q.recover(tasks, lifecycle(status='unknown'))
    assert running.is_file()
    q.recover(tasks, lifecycle(status='inactive'))
    assert not running.exists()
    assert list((q.path / 'failed').glob('*.json'))
    assert batch.read_json(meta)['result']['outcome'] == 'infra'
    assert not list((q.path / 'pending').glob('*.json'))


def test_recovery_retains_failed_attempt_and_never_reopens_done(tmp_path):
    q, tasks = queue(tmp_path)
    with batch._claim(q, 0, tasks) as (running, _):
        meta, old = write_attempt(q, running)
    q.recover(tasks, lifecycle(boot='new'))
    with batch._claim(q, 0, tasks) as (retry, _):
        path, final = write_attempt(q, retry)
        final.update(result={'outcome': 'success', 'summary_verified': True},
                     timing_complete=True, ended_unix_s=3, wall_s=2)
        batch.write_json(path, final)
        with batch.lock(q.tx):
            q.settle(retry, final)
    report = publish_batch_report(q, tasks)
    assert report['counts']['valid_task'] == report['counts']['infra_failure'] == 1
    assert report['throughput']['infra_failure_rate'] == 0.5
    assert report['attempts'][0]['run_id'] == old['run_id']
    assert batch.read_json(meta)['result']['outcome'] == 'interrupted'
    q.recover(tasks, lifecycle())
    with batch._claim(q, 0, tasks) as claim:
        assert claim is None
    assert publish_batch_report(q, tasks) == report


def test_no_report_while_pending_or_running(tmp_path):
    q, tasks = queue(tmp_path)
    assert publish_batch_report(q, tasks) is None
    with batch._claim(q, 0, tasks):
        assert publish_batch_report(q, tasks) is None
    assert not (q.run_dir / 'metrics').exists()
