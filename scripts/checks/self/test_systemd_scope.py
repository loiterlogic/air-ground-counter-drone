"""Synthetic lifecycle tests: no real process signalling or systemctl mutations."""
import io
from pathlib import Path
import signal
import subprocess
import sys

import pytest

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / part) for part in ('demo', 'tools')]
import common
import stop
import worker_isolation


@pytest.fixture
def identity(monkeypatch):
    monkeypatch.setattr(common, 'probe_systemd_user_scope', lambda _: (True, 'mock bus'))
    return common.prepare_scope(['unshare', '-Urnm', 'worker'], {}, worker_id=3, run_id='test')[2]


def show(identity, state, *, owner=None):
    unit = identity['scope_unit']
    if state == 'absent':
        return f'LoadState=not-found\nActiveState=inactive\nDescription={unit}\nControlGroup=\n'
    return (f'LoadState=loaded\nActiveState={state}\n'
            f'Description={owner or identity["scope_owner"]}\nControlGroup=/app.slice/{unit}\n')


def test_prepare_order_limits_and_no_scope_fallback(monkeypatch):
    inner = ['unshare', '-Urnm', 'episode']
    monkeypatch.setattr(common, 'probe_systemd_user_scope', lambda _: (True, 'ok'))
    cmd, env, identity, backend, _ = common.prepare_scope(
        inner, {'AGC_RUN_MEMORY_MAX': '2G'}, worker_id=3, run_id='owned')
    assert cmd[:4] == ['systemd-run', '--user', '--scope', '--collect']
    assert '--unit=' + identity['scope_unit'] in cmd
    assert identity['scope_unit'].startswith('agc-w3-owned-')
    assert {'KillSignal=SIGINT', 'TimeoutStopSec=12s', 'SendSIGKILL=yes', 'MemoryMax=2G'} <= set(cmd)
    assert cmd[cmd.index('--') + 1:] == inner and backend == 'scope'
    monkeypatch.setattr(common, 'process_scope', lambda _: identity['scope_unit'])
    assert common.inherited_scope(env) == identity
    monkeypatch.setattr(common, 'process_scope', lambda _: None)
    assert common.inherited_scope(env) is None
    monkeypatch.setattr(common, 'probe_systemd_user_scope', lambda _: (False, 'bus missing'))
    assert common.prepare_scope(inner, {}, run_id='owned') == (inner, {}, None, 'pgid', 'bus missing')
    with pytest.raises(RuntimeError, match='require a user scope'):
        common.prepare_scope(inner, {'AGC_RUN_MEMORY_MAX': '2G'}, run_id='owned')
    monkeypatch.setattr(common, 'probe_systemd_user_scope', lambda _: (False, 'container PID namespace'))
    assert common.prepare_scope(inner, {}, run_id='owned')[3] == 'container'


@pytest.mark.parametrize('worker_id,run_id', [(201, 'ok'), (1, '../other'), ('--host=x', 'ok')])
def test_invalid_launch_identity_is_rejected(worker_id, run_id):
    with pytest.raises(ValueError):
        common.prepare_scope(['worker'], {}, worker_id=worker_id, run_id=run_id)


def test_colliding_unit_never_receives_signals(monkeypatch, identity):
    calls = []

    def systemd(command, **kwargs):
        calls.append(command[2])
        return subprocess.CompletedProcess(command, 0, show(identity, 'active', owner='not ours'), '')

    monkeypatch.setattr(common, '_user_systemd', systemd)
    reap = common.reap_scope(identity)
    assert not reap['confirmed'] and 'collision' in reap['error']
    assert calls == ['show']
    assert not common.reap_scope({'scope_unit': '--all', 'scope_owner': 'forged'})['confirmed']
    assert calls == ['show']


def test_reap_escalates_and_is_idempotent(monkeypatch, identity):
    calls = []
    states = iter(['active', 'deactivating', 'absent', 'absent'])

    def systemd(command, **kwargs):
        verb = command[2]
        calls.append(verb)
        if verb == 'show':
            return subprocess.CompletedProcess(command, 0, show(identity, next(states)), '')
        if verb == 'stop':
            raise subprocess.TimeoutExpired(command, kwargs['timeout'])
        assert verb == 'kill' and '--signal=SIGKILL' in command
        return subprocess.CompletedProcess(command, 0, '', '')

    monkeypatch.setattr(common, '_user_systemd', systemd)
    result = common.reap_scope(identity)
    assert result['confirmed'] and result['sigkill_sent']
    assert common.reap_scope(identity)['confirmed']
    assert calls == ['show', 'stop', 'show', 'kill', 'show', 'show']


def test_owned_ros_launch_gets_grace_before_scope_sigkill(monkeypatch, identity):
    calls = []
    simulated_time = [0.0]
    monkeypatch.setattr(common.time, 'monotonic', lambda: simulated_time[0])
    monkeypatch.setattr(common.time, 'sleep', lambda seconds: simulated_time.__setitem__(
        0, simulated_time[0] + seconds))
    owner = {'AGC_DEMO_RUN': 'owned'}

    def sigint(unit, pgid, expected):
        assert (unit, pgid, expected) == (identity['scope_unit'], 101, owner)
        calls.append('launch SIGINT')
        return True

    def systemd(command, **_):
        if command[2] == 'kill':
            assert '--signal=SIGKILL' in command and simulated_time[0] >= 9
            calls.append('scope SIGKILL')
        else:
            assert command[2] == 'show'  # No broadcast stop before launch had a chance to exit.
        return subprocess.CompletedProcess(
            command, 0, show(identity, 'absent' if 'scope SIGKILL' in calls else 'active'), '')

    monkeypatch.setattr(common, 'scope_launch_sigint', sigint)
    monkeypatch.setattr(common, '_user_systemd', systemd)
    result = common.reap_scope(identity, launch_pgid=101, launch_owner=owner)
    assert result['confirmed'] and result['sigint_sent'] and result['sigkill_sent']
    assert calls == ['launch SIGINT', 'scope SIGKILL']


def test_cross_terminal_scope_failure_never_falls_back(monkeypatch, tmp_path, identity):
    run_dir = tmp_path / 'results'
    run_dir.mkdir()
    artifact = run_dir / 'summary.json'
    artifact.write_text('{}')
    record = dict(instance_id='test', state='running', run_dir=str(run_dir),
                  scope_unit=identity['scope_unit'], scope_identity=identity, cleanup_backend='scope')
    monkeypatch.setattr(common, 'current_instance', lambda: record.copy())
    monkeypatch.setattr(common, 'update_instance', lambda patch, **_: record.update(patch) or record)
    monkeypatch.setattr(common, 'DEMO_ROOT', str(tmp_path))
    monkeypatch.setattr(common, 'reap_scope', lambda _: {'confirmed': False, 'error': 'bus failed'})
    monkeypatch.setattr(common, 'reap_process_group', lambda *_, **__: pytest.fail('unexpected PGID kill'))
    monkeypatch.setattr(common, 'reap_orphan_processes', lambda *_, **__: pytest.fail('unexpected sweep'))
    monkeypatch.setattr(common, 'signal_owned_pid', lambda *_, **__: pytest.fail('unexpected PID kill'))
    assert stop.stop(io.StringIO()) == 3
    assert record['state'] == 'leaked' and record['scope_identity'] == identity
    assert artifact.read_text() == '{}'


def test_fallback_never_signals_foreign_pgid_or_scope_member(monkeypatch):
    group = [(101, 'ours'), (102, 'reused/foreign'), (103, 'scoped')]
    sent = []
    monkeypatch.setattr(common, 'pgid_members', lambda _: list(group))
    monkeypatch.setattr(common, 'pgid_alive', lambda _: bool(group))
    monkeypatch.setattr(common, 'read_stat', lambda _: {'pgrp': 900, 'state': 'S'})
    monkeypatch.setattr(common, 'process_scope', lambda pid: 'agc-w3-other.scope' if pid == 103 else None)
    monkeypatch.setattr(common, 'process_environment', lambda pid: [b'OWNER=ours' if pid != 102 else b'OWNER=other'])
    monkeypatch.setattr(common.os, 'pidfd_open', lambda pid: pid + 1000)
    monkeypatch.setattr(common.os, 'close', lambda fd: None)

    def send(fd, sig):
        sent.append((fd, sig))
        if sig == signal.SIGKILL:
            group.pop(0)

    monkeypatch.setattr(common.signal, 'pidfd_send_signal', send)
    result = common.reap_process_group(900, sigint_s=0, sigkill_s=0, expected={'OWNER': 'ours'})
    assert not result['confirmed'] and result['cleaned_count'] == 1
    assert [row['pid'] for row in result['members_after']] == [102, 103]
    assert sent == [(1101, signal.SIGINT), (1101, signal.SIGKILL)]
    assert not common.reap_process_group(-1, expected={'OWNER': 'ours'})['confirmed']


def test_episode_group_reaps_detached_members_only_with_exact_ownership(monkeypatch, identity):
    owner = {'AGC_EPISODE_OWNER': '/test', 'AGC_EPISODE_RUN': 'this-run'}
    unit = identity['scope_unit']
    pids = {101, 102, 103}
    sent = []
    monkeypatch.setattr(common, 'pgid_members', lambda _: [])
    monkeypatch.setattr(common, 'pgid_alive', lambda _: False)
    monkeypatch.setattr(common, 'read_stat', lambda pid: {'state': 'S'} if pid in pids else None)
    monkeypatch.setattr(common.os, 'listdir', lambda _: [str(pid) for pid in sorted(pids)])
    monkeypatch.setattr(common, 'proc_cmdline', lambda pid: str(pid))
    monkeypatch.setattr(common, 'process_scope', lambda pid: unit if pid != 103 else 'other.scope')
    monkeypatch.setattr(common, 'process_environment', lambda pid: [
        b'AGC_EPISODE_OWNER=/test', b'AGC_EPISODE_RUN=' + (b'this-run' if pid != 102 else b'other')])

    def send(pid, sig, matches):
        assert matches(pid)
        sent.append((pid, sig))
        if sig == signal.SIGKILL:
            pids.remove(pid)
        return True

    monkeypatch.setattr(common, 'signal_owned_pid', send)
    result = common.reap_process_group(900, sigint_s=0, sigkill_s=0, expected=owner,
                                       scope_unit=unit, include_detached=True)
    assert result['confirmed'] and result['members_after'] == []
    assert result['members_before'] == [{'pid': 101, 'cmd': '101'}]
    assert sent == [(101, signal.SIGINT), (101, signal.SIGKILL)]


def test_group_shutdown_gives_launch_time_to_pause_gazebo(monkeypatch):
    owner = {'OWNER': 'ours'}
    members = [(901, 'launch'), (902, 'flight controller')]
    monkeypatch.setattr(common, 'pgid_members', lambda _: list(members))
    monkeypatch.setattr(common, 'pgid_alive', lambda _: False)

    def send_to_launch(unit, pgid, expected):
        assert (unit, pgid, expected) == (None, 900, owner)
        members.clear()
        return True

    def signal_member(*args):
        pytest.fail(f'flight controller received an early group signal: {args}')

    monkeypatch.setattr(common, 'scope_launch_sigint', send_to_launch)
    monkeypatch.setattr(common, 'signal_owned_pid', signal_member)
    result = common.reap_process_group(900, sigint_s=0, sigkill_s=0, expected=owner)
    assert result['confirmed'] and result['sigint_sent'] and not result['sigkill_sent']


def test_worker_outer_reaps_after_inner_exit(monkeypatch, identity):
    calls = []
    command = ['systemd-run', 'unshare']

    class Proc:
        def wait(self):
            calls.append('wait')
            return 7

    proc = Proc()
    monkeypatch.setattr(worker_isolation.subprocess, 'Popen', lambda argv, **kwargs:
                        proc if argv == command and kwargs['start_new_session'] else None)
    monkeypatch.setattr(common, 'reap_scope', lambda target, **kwargs:
                        {'confirmed': target == identity and kwargs['proc'] is proc and calls == ['wait']})
    assert worker_isolation.run_scope_command(command, {}, identity) == 7
