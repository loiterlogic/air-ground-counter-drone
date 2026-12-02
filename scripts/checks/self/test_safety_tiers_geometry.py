import importlib.util
import json
import sys
from pathlib import Path

import pytest


CHECKER = Path(__file__).resolve().parents[1] / 'check_safety_tiers_escape.py'
RUN_ID = 'safety-tiers-geometry-test'


@pytest.fixture
def checker():
    pytest.importorskip('rclpy')
    pytest.importorskip('agc_msgs.msg')
    spec = importlib.util.spec_from_file_location('check_safety_tiers_escape', CHECKER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _unexpected(*args, **kwargs):
    pytest.fail('unexpected geometry scan or ROS initialization')


@pytest.mark.parametrize('passed', [True, False])
def test_preflight_records_only_geometry(tmp_path, monkeypatch, checker, passed):
    receipt = tmp_path / 'receipt.json'
    monkeypatch.setattr(sys, 'argv', [str(CHECKER), '--run-id', RUN_ID,
                                      '--geometry-preflight', str(receipt)])
    monkeypatch.setattr(checker, '_geometry_ok', lambda: (passed, 'geometry log'))
    monkeypatch.setattr(checker.rclpy, 'init', _unexpected)

    assert checker.main() == (0 if passed else 2)
    assert json.loads(receipt.read_text()) == {
        'run_id': RUN_ID, 'scene': 'safety_tiers',
        'scene_geometry_gate': 'pass' if passed else 'fail',
        'geometry_log_tail': 'geometry log',
    }


def test_runtime_uses_preflight_without_rescanning(tmp_path, monkeypatch, checker):
    receipt = tmp_path / 'receipt.json'
    receipt.write_text(json.dumps({
        'run_id': RUN_ID, 'scene': 'safety_tiers', 'scene_geometry_gate': 'pass',
    }))
    monkeypatch.setattr(sys, 'argv', [str(CHECKER), '--run-id', RUN_ID,
                                      '--geometry-receipt', str(receipt)])
    monkeypatch.setattr(checker, '_geometry_ok', _unexpected)

    class ReachedRos(Exception):
        pass

    def init_ros():
        raise ReachedRos

    monkeypatch.setattr(checker.rclpy, 'init', init_ros)
    with pytest.raises(ReachedRos):
        checker.main()


def test_runtime_requires_a_preflight_or_explicit_diagnostic_skip(monkeypatch, checker):
    monkeypatch.setattr(sys, 'argv', [str(CHECKER), '--run-id', RUN_ID])
    monkeypatch.setattr(checker, '_geometry_ok', _unexpected)
    monkeypatch.setattr(checker.rclpy, 'init', _unexpected)

    with pytest.raises(SystemExit) as exc:
        checker.main()
    assert exc.value.code == 2


@pytest.mark.parametrize('changed', [
    {'run_id': 'other-run'}, {'scene': 'other-scene'}, {'scene_geometry_gate': 'fail'},
])
def test_runtime_rejects_wrong_or_failed_preflight(tmp_path, monkeypatch, checker, changed):
    receipt = tmp_path / 'receipt.json'
    receipt.write_text(json.dumps({
        'run_id': RUN_ID, 'scene': 'safety_tiers', 'scene_geometry_gate': 'pass', **changed,
    }))
    monkeypatch.setattr(sys, 'argv', [str(CHECKER), '--run-id', RUN_ID,
                                      '--geometry-receipt', str(receipt),
                                      '--experiments-root', str(tmp_path)])
    monkeypatch.setattr(checker, '_geometry_ok', _unexpected)
    monkeypatch.setattr(checker.rclpy, 'init', _unexpected)

    assert checker.main() == 2
    result = tmp_path / 'ground-nav-safety' / RUN_ID / 'metrics' / 'safety_tiers.json'
    assert json.loads(result.read_text())['scene_geometry_gate'] == 'fail'
