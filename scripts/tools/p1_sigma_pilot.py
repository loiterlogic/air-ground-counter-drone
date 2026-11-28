#!/usr/bin/env python3
"""Replay the frozen P1 headless sigma-pilot ledger before advancing or evaluating it."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import mean, stdev

ARMS = ('coop', 'noncoop')
SUCCESS = ('TRACKING_SUCCESS', 'CAPTURE_CONFIRMED')
TERMINALS = (*SUCCESS, 'MISSION_FAILED', 'ABORTED')
MODE = 'headless'


def schedule(design):
    seeds = design['seeds']
    patterns = [list(pattern) for pattern in design['order_patterns']]
    if (len(seeds) != len(set(seeds)) or not patterns
            or any(len(pattern) != 2 or set(pattern) != set(ARMS) for pattern in patterns)
            or not 2 <= design['min_complete'] <= len(seeds) <= 20
            or not 0 < design['wall_cap_s'] <= 21600
            or not 0 <= design.get('max_lost_seeds', 0) <= len(seeds) - design['min_complete']):
        raise ValueError('invalid frozen schedule or cap')
    return [(seed, arm) for i, seed in enumerate(seeds) for arm in patterns[i % len(patterns)]]


def _finite_number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def mission_problem(row):
    dv = row.get('dv') or {}
    if row['terminal'] not in TERMINALS:
        return 'invalid_mission_terminal'
    if (dv.get('definition_version') != 'air_tracking_dv_v1'
            or dv.get('metric') != 'air_ref_tracking_error_xy_m'
            or dv.get('ref_source') != 'gt_adapter'
            or dv.get('applicable') is not True
            or not isinstance(dv.get('samples'), int) or dv['samples'] <= 0
            or dv.get('window_s') != 60
            or not _finite_number(dv.get('rmse')) or dv['rmse'] < 0):
        return 'invalid_primary_metric'
    if (row.get('obs_horizon_reached') is not True
            or not _finite_number(row.get('sim_end_s'))
            or not _finite_number(dv.get('window_start_s')) or dv['window_start_s'] < 0
            or row['sim_end_s'] - dv['window_start_s'] < dv['window_s'] - 1e-6):
        return 'incomplete_primary_window'
    return None


def reported_rates(missions):
    rates = {}
    for arm in ARMS:
        rows = [row for (_, a), row in missions.items() if a == arm]
        rates[arm] = {}
        for label, event in (
            ('success', lambda row: row['terminal'] in SUCCESS),
            ('timeout', lambda row: row['terminal'] == 'MISSION_FAILED'
             and row['reason_code'] == 'TIMEOUT'),
        ):
            count = sum(event(row) for row in rows)
            rates[arm][label] = {'events': count, 'missions': len(rows),
                                 'rate': count / len(rows) if rows else None}
    return rates


def candidate_n(sigma, margins, alpha, power):
    from scipy.stats import nct, norm, t

    z = float(norm.ppf(1 - alpha / 2) + norm.ppf(power))
    out = {}
    for margin in margins:
        if sigma <= 0:
            out['%g' % margin] = {'formula_n': 0, 't_power_n': 0, 'power_at_formula': None,
                                  'power_at_t_n': None}
            continue
        formula_n = max(1, math.ceil((z * sigma / margin) ** 2))

        def power_at(n):
            if n < 2:
                return None
            critical = float(t.ppf(1 - alpha / 2, n - 1))
            return float(nct.sf(critical, n - 1, margin / (sigma / math.sqrt(n))))

        t_n = next((n for n in range(2, 4097)
                    if power_at(n) is not None and power_at(n) >= power), 4097)
        out['%g' % margin] = {'formula_n': formula_n, 't_power_n': t_n,
                              'power_at_formula': power_at(formula_n),
                              'power_at_t_n': power_at(t_n)}
    return out


def evaluate_batch(design, attempts, elapsed_s):
    planned = schedule(design)
    keys = [(row['seed'], row['arm']) for row in attempts]
    if keys != planned[:len(keys)] or not _finite_number(elapsed_s) or elapsed_s < 0:
        raise ValueError('ledger is not a prefix of the frozen schedule, or elapsed time is invalid')

    infra, lost, usable, missions = Counter(), set(), set(), {}
    stop = None
    for key, row in zip(keys, attempts):
        seed, arm = key
        if row.get('mode') != MODE:
            stop = 'mode_mismatch'
        if row.get('classification') == 'infra':
            infra[arm] += 1
            lost.add(seed)
        elif row.get('classification') == 'mission':
            problem = mission_problem(row)
            if problem:
                stop = problem
            else:
                missions[key] = row
                usable.add(key)
        else:
            stop = 'unknown_classification'
        if row.get('hard_failure'):
            stop = row['hard_failure']
        if row.get('cleanup_ok') is not True:
            stop = 'cleanup_failed'
        if not row.get('evidence'):
            stop = 'missing_evidence_reference'
        if len(design['seeds']) - len(lost) < design['min_complete']:
            stop = stop or 'complete_pairs_unreachable'
        if stop:
            break

    complete = [seed for seed in design['seeds']
                if all((seed, arm) in usable for arm in ARMS)]
    result = {'attempted_by_arm': {a: sum(row['arm'] == a for row in attempts) for a in ARMS},
              'infra_by_arm': dict(infra), 'complete_seeds': complete,
              'lost_seeds': sorted(lost), 'rates': reported_rates(missions)}
    if stop:
        return dict(result, status='not_evaluable_as_specified', reason=stop)
    if elapsed_s > design['wall_cap_s'] or (len(keys) < len(planned)
                                            and elapsed_s >= design['wall_cap_s']):
        return dict(result, status='not_evaluable_as_specified', reason='wall_cap')
    if len(keys) < len(planned):
        seed, arm = planned[len(keys)]
        return dict(result, status='continue', next={'seed': seed, 'mode': MODE, 'arm': arm},
                    remaining_wall_s=design['wall_cap_s'] - elapsed_s)
    if len(complete) < design['min_complete']:
        return dict(result, status='not_evaluable_as_specified', reason='insufficient_complete_pairs')

    pairs = []
    for seed in complete:
        coop = missions[seed, 'coop']['dv']['rmse']
        noncoop = missions[seed, 'noncoop']['dv']['rmse']
        pairs.append({'seed': seed, 'rmse_coop_m': coop, 'rmse_noncoop_m': noncoop,
                      'delta_m': noncoop - coop})
    return dict(result, status='completed', pairs=pairs)


def evaluate(design, attempts, elapsed_s):
    result = evaluate_batch(design, attempts, elapsed_s)
    if result['status'] != 'completed':
        return result
    pairs = result['pairs']
    deltas = [row['delta_m'] for row in pairs]
    n = len(deltas)
    avg, sd = mean(deltas), stdev(deltas)

    from scipy.stats import chi2
    lower95 = math.sqrt((n - 1) * sd * sd / float(chi2.ppf(.975, n - 1)))
    upper95 = math.sqrt((n - 1) * sd * sd / float(chi2.ppf(.025, n - 1)))
    upper_one_sided = math.sqrt((n - 1) * sd * sd / float(chi2.ppf(.05, n - 1)))
    margins = [float(x) for x in design.get('margins_m', [0.005, 0.010, 0.020])]
    alpha = float(design.get('alpha', .05))
    power = float(design.get('target_power', .8))
    precision = {'one_sided_95_upper_m': upper_one_sided,
                 'upper_over_sd': upper_one_sided / sd if sd else None,
                 'max_ratio': design['precision_target']['one_sided_95_upper_over_sd_max'],
                 'met': n >= design['min_complete']
                 and (sd == 0 or upper_one_sided / sd <= design['precision_target']['one_sided_95_upper_over_sd_max'])}
    return dict(result,
                sigma={'n': n, 'mean_delta_m': avg, 'sd_m': sd,
                       'chi2_95_ci_m': [max(0.0, lower95), upper95],
                       'one_sided_95_upper_m': upper_one_sided, 'precision': precision},
                candidate_n={'sigma_point_m': sd, 'sigma_upper_m': upper_one_sided,
                             'margins_m': margins,
                             'point': candidate_n(sd, margins, alpha, power),
                             'upper': candidate_n(upper_one_sided, margins, alpha, power)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('preregistration', type=Path)
    parser.add_argument('ledger', type=Path, help='append-only attempt JSONL (empty before first run)')
    parser.add_argument('--elapsed-s', type=float, required=True)
    args = parser.parse_args()
    try:
        spec = json.loads(args.preregistration.read_text())
        design = spec['design']
        design.update({k: spec['planning'][k] for k in
                       ('alpha', 'target_power', 'margins_m') if k in spec.get('planning', {})})
        design['precision_target'] = spec['primary']['precision_target']
        attempts = [json.loads(line) for line in args.ledger.read_text().splitlines() if line.strip()]
        result = evaluate(design, attempts, args.elapsed_s)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
