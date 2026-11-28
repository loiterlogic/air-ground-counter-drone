"""P1 headless sigma-pilot ledger regression checks."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from p1_sigma_pilot import evaluate, schedule

SPEC = {
    'seeds': list(range(243, 253)),
    'min_complete': 8,
    'max_lost_seeds': 2,
    'wall_cap_s': 3000,
    'order_patterns': [['coop', 'noncoop'], ['noncoop', 'coop']],
    'alpha': .05,
    'target_power': .8,
    'margins_m': [.005, .010, .020],
    'precision_target': {'one_sided_95_upper_over_sd_max': 1.8},
}


def records():
    rows = []
    for seed, arm in schedule(SPEC):
        base = .035 + (seed % 5) * .0008
        delta = .0015 * (seed - 247) / 2
        rows.append({
            'seed': seed, 'arm': arm, 'mode': 'headless', 'classification': 'mission',
            'terminal': 'TRACKING_SUCCESS', 'reason_code': 'tracking_milestone',
            'evidence': 'metrics/report.json', 'hard_failure': None, 'cleanup_ok': True,
            'obs_horizon_reached': True, 'sim_end_s': 82.01,
            'dv': {'definition_version': 'air_tracking_dv_v1',
                   'metric': 'air_ref_tracking_error_xy_m',
                   'window_s': 60, 'window_start_s': 22, 'samples': 4800, 'applicable': True,
                   'ref_source': 'gt_adapter',
                   'rmse': base + (delta if arm == 'noncoop' else 0)},
        })
    return rows


def test_schedule_alternates_arm_order_within_pairs():
    assert schedule(SPEC)[:4] == [(243, 'coop'), (243, 'noncoop'),
                                  (244, 'noncoop'), (244, 'coop')]


def test_two_lost_seeds_can_continue_but_the_third_stops_batch():
    rows = records()
    rows[0]['classification'] = 'infra'
    rows[2]['classification'] = 'infra'
    state = evaluate(SPEC, rows[:4], 400)
    assert state['status'] == 'continue'
    assert state['next'] == {'seed': 245, 'mode': 'headless', 'arm': 'coop'}
    assert 'sigma' not in state
    rows[4]['classification'] = 'infra'
    state = evaluate(SPEC, rows[:5], 500)
    assert state['status'] == 'not_evaluable_as_specified'
    assert state['reason'] == 'complete_pairs_unreachable'
    assert 'next' not in state


def test_primary_window_and_budget_stop_before_next_attempt():
    rows = records()
    rows[0]['sim_end_s'] = 81.99
    assert evaluate(SPEC, rows[:1], 120)['reason'] == 'incomplete_primary_window'
    assert evaluate(SPEC, [], 3000)['reason'] == 'wall_cap'
    with pytest.raises(ValueError, match='prefix'):
        evaluate(SPEC, rows[1:2], 120)


def test_completed_batch_reports_sigma_bounds_and_candidate_n():
    pytest.importorskip('scipy')
    rows = records()
    rows[3].update(terminal='MISSION_FAILED', reason_code='TIMEOUT')
    result = evaluate(SPEC, rows, 2000)
    assert result['status'] == 'completed'
    assert result['sigma']['n'] == 10
    assert result['sigma']['sd_m'] > 0
    assert result['sigma']['one_sided_95_upper_m'] >= result['sigma']['sd_m']
    assert result['sigma']['precision']['met'] is True
    assert result['rates']['coop']['timeout']['events'] == 1
    assert set(result['candidate_n']['point']) == {'0.005', '0.01', '0.02'}
    assert result['candidate_n']['point']['0.005']['formula_n'] >= 1
