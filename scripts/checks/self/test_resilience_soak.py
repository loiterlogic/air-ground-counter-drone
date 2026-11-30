import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / 'check_resilience_soak.py'
SPEC = importlib.util.spec_from_file_location('resilience_soak', SCRIPT)
soak = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(soak)


def test_gazebo_stop_requires_zero_and_native_age():
    assert soak.deadman_evidence('{"linear":{"x":1},"header":{"data":[{"key":"deadman_intent_age_ns","value":["300000000"]}]}}') == (False, None)
    assert soak.deadman_evidence('{}') == (True, None)
    stopped, age = soak.deadman_evidence('{"header":{"data":[{"key":"deadman_intent_age_ns","value":["300000000"]}]}}')
    assert stopped and age == 0.3
    assert soak.deadman_evidence('truncated') == (None, None)


def test_injection_rejects_duplicate_and_rechecks_pinned_child(monkeypatch):
    proc = SimpleNamespace(pid=5000)
    monkeypatch.setattr(soak, 'direct_children', lambda _: [(123, {'bridge'}), (124, {'bridge'})])
    opened, signalled, closed = [], [], []
    monkeypatch.setattr(soak.os, 'pidfd_open', lambda pid: opened.append(pid) or 7)
    monkeypatch.setattr(soak.signal, 'pidfd_send_signal', lambda *args: signalled.append(args))
    monkeypatch.setattr(soak.os, 'close', closed.append)
    with pytest.raises(RuntimeError, match='exactly one owned'):
        soak.fault_child(proc, 'bridge')
    assert not opened
    snapshots = iter([[(123, {'bridge'})], []])
    monkeypatch.setattr(soak, 'direct_children', lambda _: next(snapshots))
    with pytest.raises(RuntimeError, match='changed ownership'):
        soak.fault_child(proc, 'bridge')
    assert opened == [123] and closed == [7] and not signalled


def test_cold_soak_distinguishes_infra_and_mission_failures():
    complete = dict(classification='mission', layer_integrity=True, terminal_state='TRACKING_SUCCESS', **{'pass': True})
    mission_timeout = dict(complete, terminal_state='MISSION_FAILED')
    infra = dict(mission_timeout, classification='infra', layer_integrity=False)
    assert soak.cold_result({'episodes': [complete]}, 1)['passed']
    verdict = soak.cold_result({'episodes': [complete, mission_timeout, infra]}, 4)
    assert verdict == {'episodes': 3, 'infra_failure_rate': 0.5, 'mission_failures': 1, 'crashes': 0, 'passed': False}
    crashed = dict(complete, unexpected_child_crashes=[{'exit_code': -11}])
    assert not soak.cold_result({'episodes': [crashed]}, 1)['passed']
