"""Check the frozen P1 decisions and withholding rules."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from p1_confirmation import evaluate  # noqa: E402
from test_p1_sigma_pilot import SPEC as PILOT_SPEC, records  # noqa: E402


SPEC = {
    'design': {**PILOT_SPEC, 'seeds': PILOT_SPEC['seeds'][:9],
               'min_complete': 8, 'max_lost_seeds': 1},
    'decision': {'P1': {'minimum_meaningful_effect': .02, 'alpha': .05}},
    'statistics': {'P1': {'planning': {'sigma_m': .0041, 'power': .8}}},
}


@pytest.mark.parametrize(('delta', 'expected'), [
    (.03, 'supported'), (.003, 'falsified'), (.02, 'inconclusive'),
])
def test_confirmation_uses_mme_for_both_bounds(delta, expected):
    pytest.importorskip('scipy')
    rows = records()[:18]
    for row in rows:
        row['dv']['rmse'] += delta + .0003 if row['arm'] == 'noncoop' else 0
    pending = evaluate(SPEC, rows[:-1], 1800)
    assert pending['status'] == 'continue'
    assert 'primary' not in pending
    result = evaluate(SPEC, rows, 1850)
    assert result['status'] == expected
    assert result['primary']['mme_m'] == .02
    assert result['primary']['n'] == 9
    assert ('followup_planning' in result) == (expected == 'inconclusive')


def test_confirmation_stops_at_second_lost_pair_without_a_verdict():
    rows = records()[:4]
    rows[0]['classification'] = 'infra'
    rows[2]['classification'] = 'infra'
    result = evaluate(SPEC, rows, 450)
    assert result['status'] == 'not_evaluable_as_specified'
    assert result['reason'] == 'complete_pairs_unreachable'
    assert 'primary' not in result
