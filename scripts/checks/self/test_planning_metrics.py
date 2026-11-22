"""固定路点基准的分母、预算与跨算法复核。"""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'lib'))
from planning_metrics import evaluate_benchmark  # noqa: E402


def _spec():
    return dict(planners=['a', 'b'], seeds=[0], repetitions=3, validator_id='test-grid',
                cases=[dict(id='fixed', start=[0, 0], goal=[1, 1], feasibility='feasible',
                            budget_ms=10, endpoint_tolerance_m=0.01)], attempts=[])


def _attempt(repetition, **updates):
    attempt = dict(planner='a', case_id='fixed', seed=0, repetition=repetition,
                   status='candidate', elapsed_ms=10, path=[[0, 0], [0, 0], [1, 0], [1, 1]],
                   validation=dict(validator_id='test-grid', valid=True))
    return {**attempt, **updates}


def test_solution_rate_counts_timeouts_and_missing_trials():
    spec = _spec()
    spec['attempts'] = [
        _attempt(0, expanded_nodes=0),
        _attempt(1, elapsed_ms=10.1, expanded_nodes=80,
                 failure_reason='none', search_outcome='reached_goal'),
    ]
    report = evaluate_benchmark(spec)
    assert not report['complete']
    results = report['by_planner']['a']['feasible']
    assert results['reliability']['validated_solution_rate'] == pytest.approx(1 / 3)
    assert results['reliability']['status_counts'] == {'valid_solution': 1, 'timeout': 1, 'missing': 1}
    assert results['runtime']['all_reported_elapsed_ms']['p95'] == 10.1
    assert results['runtime']['expanded_nodes']['n'] == 2
    by_status = results['runtime']['expanded_nodes_by_status']
    assert {status: (values['n'], values['p50']) for status, values in by_status.items()} == {
        'valid_solution': (1, 0), 'timeout': (1, 80),
    }
    timed_out = next(row for row in report['attempts'] if row['status'] == 'timeout')
    assert timed_out['reported_status'] == 'candidate'
    assert timed_out['reported_failure_reason'] == 'none'
    assert timed_out['failure_reason'] == 'wall_budget_exceeded'
    assert timed_out['search_outcome'] == 'reached_goal'
    assert results['path_quality']['path_length_m']['p50'] == 2.0
    assert results['path_quality']['turn_total_rad']['p50'] == pytest.approx(math.pi / 2)
    assert results['path_quality']['minimum_clearance_m']['n'] == 0
    assert report['by_planner']['b']['feasible']['reliability']['status_counts'] == {'missing': 3}


def test_unreached_invalid_and_unverified_candidates_are_distinct():
    spec = _spec()
    spec['attempts'] = [
        _attempt(0, path=[[0, 0], [1, 0]]),
        _attempt(1, validation={'validator_id': 'wrong', 'valid': True}),
        _attempt(2, validation={'validator_id': 'test-grid', 'valid': False, 'reason': 'collision'}),
    ]
    rows = evaluate_benchmark(spec)['attempts'][:3]
    assert [row['status'] for row in rows] == ['invalid_solution', 'unverified_solution', 'invalid_solution']
    assert rows[2]['failure_reason'] == 'collision'


def test_duplicate_trial_is_rejected():
    spec = _spec()
    spec['attempts'] = [_attempt(0), _attempt(0, elapsed_ms=5)]
    with pytest.raises(ValueError, match='duplicate attempt'):
        evaluate_benchmark(spec)


def test_bounded_scan_unobserved_clearance_does_not_enter_distribution():
    spec = _spec()
    spec['attempts'] = [
        _attempt(0, validation=dict(validator_id='test-grid', valid=True,
                                    clearance_status='not_detected_within_scan', clearance_scan_limit_m=2.4)),
        _attempt(1, validation=dict(validator_id='test-grid', valid=True,
                                    minimum_clearance_m=0.5)),
    ]
    report = evaluate_benchmark(spec)
    results = report['by_planner']['a']['feasible']
    assert results['clearance_status_counts'] == {'not_detected_within_scan': 1, 'measured': 1}
    assert results['path_quality']['minimum_clearance_m']['n'] == 1
    assert results['path_quality']['minimum_clearance_m']['p50'] == 0.5
    assert report['attempts'][0]['quality']['clearance_scan_limit_m'] == 2.4


def test_partial_paths_keep_internal_and_external_budget_results():
    spec = _spec()
    spec['attempts'] = [
        _attempt(0, status='partial', elapsed_ms=8.0, failure_reason='search_timeout'),
        _attempt(1, status='partial', elapsed_ms=8.0, failure_reason='search_exhausted'),
        _attempt(2, status='partial', elapsed_ms=11.0, failure_reason='search_exhausted'),
    ]
    rows = evaluate_benchmark(spec)['attempts'][:3]
    assert [row['reported_status'] for row in rows] == ['partial'] * 3
    assert [row['status'] for row in rows] == ['timeout', 'partial_solution', 'timeout']
    assert [row['wall_budget_exceeded'] for row in rows] == [False, False, True]
    assert rows[2]['failure_reason'] == 'search_exhausted'
    assert all(row['quality'] is None for row in rows)


def test_common_revalidation_latency_is_independent_of_planner_budget():
    spec = _spec()
    spec['attempts'] = [
        _attempt(0, validation={'validator_id': 'test-grid', 'valid': True, 'elapsed_ms': 24}),
        _attempt(1, status='partial', failure_reason='search_timeout',
                 validation={'validator_id': 'test-grid', 'valid': False, 'elapsed_ms': 8}),
        _attempt(2, validation={'validator_id': 'other', 'valid': True, 'elapsed_ms': 99}),
    ]
    report = evaluate_benchmark(spec)
    assert [r['status'] for r in report['attempts'][:3]] == [
        'valid_solution', 'timeout', 'unverified_solution',
    ]
    runtime = report['by_planner']['a']['feasible']['runtime']
    assert runtime['validated_elapsed_ms']['max'] == 10
    assert runtime['validation_elapsed_ms'] == {'n': 2, 'p50': 8, 'p95': 24, 'p99': 24, 'max': 24}
