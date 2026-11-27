"""P1 mode equivalence ledger regression checks."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from p1_mode_equivalence import evaluate, schedule


SPEC = {
    'seeds': list(range(233, 243)),
    'min_complete': 9,
    'wall_cap_s': 21600,
    'order_patterns': [[['gui', 'coop'], ['gui', 'noncoop'],
                        ['headless', 'coop'], ['headless', 'noncoop']]],
}


def records():
    return [
        {'seed': seed, 'mode': mode, 'arm': arm, 'classification': 'mission',
         'terminal': 'TRACKING_SUCCESS', 'reason_code': 'tracking_milestone',
         'evidence': 'metrics/report.json', 'hard_failure': None, 'cleanup_ok': True,
         'obs_horizon_reached': True, 'sim_end_s': 82.01,
         'dv': {'definition_version': 'air_tracking_dv_v1',
                'window_s': 60, 'window_start_s': 22, 'samples': 4800, 'applicable': True,
                'ref_source': 'gt_adapter', 'rmse': .038 + ((seed % 3) * .001
                       if (mode, arm) == ('headless', 'noncoop') else 0)}}
        for seed, mode, arm in schedule(SPEC)]


def test_one_lost_seed_can_continue_but_the_second_stops_batch():
    rows = records()
    rows[0]['classification'] = 'infra'
    rows[4]['classification'] = 'infra'
    state = evaluate(SPEC, rows[:4], 400)
    assert state['status'] == 'continue'
    assert state['next']['seed'] == 234
    assert 'primary' not in state
    state = evaluate(SPEC, rows[:5], 500)
    assert state['status'] == 'not_evaluable_as_specified'
    assert state['reason'] == 'complete_quartets_unreachable'
    assert 'next' not in state


def test_primary_window_and_budget_stop_before_next_attempt():
    rows = records()
    rows[0]['sim_end_s'] = 81.99
    assert evaluate(SPEC, rows[:1], 120)['reason'] == 'incomplete_primary_window'
    assert evaluate(SPEC, [], 21600)['reason'] == 'wall_cap'
    with pytest.raises(ValueError, match='prefix'):
        evaluate(SPEC, rows[1:2], 120)


def test_rates_use_all_missions_and_do_not_gate_equivalence():
    pytest.importorskip('scipy')
    rows = records()
    rows[0]['classification'] = 'infra'
    rows[3].update(terminal='MISSION_FAILED', reason_code='TIMEOUT')
    assert evaluate(SPEC, rows[:-1], 3600)['status'] == 'continue'
    result = evaluate(SPEC, rows, 3700)
    assert result['status'] == 'equivalent'
    assert result['primary']['n'] == 9
    assert result['primary']['mean_m'] > 0
    assert result['rates']['coop']['success']['gui']['missions'] == 9
    assert result['rates']['coop']['success']['headless']['missions'] == 10
    assert result['rates']['noncoop']['timeout']['headless']['events'] == 1
    assert result['rates']['noncoop']['timeout']['headless_only'] == 1
