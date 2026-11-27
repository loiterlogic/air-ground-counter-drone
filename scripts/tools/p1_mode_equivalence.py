#!/usr/bin/env python3
"""Replay the frozen P1 attempt ledger before advancing or evaluating the batch."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import mean, stdev


MODES = ('gui', 'headless')
ARMS = ('coop', 'noncoop')
SUCCESS = ('TRACKING_SUCCESS', 'CAPTURE_CONFIRMED')
TERMINALS = (*SUCCESS, 'MISSION_FAILED', 'ABORTED')


def schedule(spec):
    combos = {(mode, arm) for mode in MODES for arm in ARMS}
    seeds = spec['seeds']
    patterns = [list(map(tuple, pattern)) for pattern in spec['order_patterns']]
    if (len(seeds) != len(set(seeds)) or not patterns
            or any(len(pattern) != 4 or set(pattern) != combos for pattern in patterns)
            or not 2 <= spec['min_complete'] <= len(seeds) <= 20
            or not 0 < spec['wall_cap_s'] <= 21600):
        raise ValueError('invalid frozen schedule or cap')
    return [(seed, mode, arm) for i, seed in enumerate(seeds)
            for mode, arm in patterns[i % len(patterns)]]


def mission_problem(row):
    dv = row['dv']
    if row['terminal'] not in TERMINALS:
        return 'invalid_mission_terminal'
    if (dv['definition_version'] != 'air_tracking_dv_v1' or dv['ref_source'] != 'gt_adapter'
            or dv['applicable'] is not True
            or dv['samples'] <= 0 or dv['window_s'] != 60
            or not isinstance(dv['rmse'], (int, float)) or isinstance(dv['rmse'], bool)
            or not math.isfinite(dv['rmse']) or dv['rmse'] < 0):
        return 'invalid_primary_metric'
    if (row['obs_horizon_reached'] is not True
            or not math.isfinite(row['sim_end_s']) or not math.isfinite(dv['window_start_s'])
            or dv['window_start_s'] < 0
            or row['sim_end_s'] - dv['window_start_s'] < dv['window_s'] - 1e-6):
        return 'incomplete_primary_window'
    return None


def reported_rates(missions):
    rates = {}
    for arm in ARMS:
        rates[arm] = {}
        for label, event in (
            ('success', lambda row: row['terminal'] in SUCCESS),
            ('timeout', lambda row: row['terminal'] == 'MISSION_FAILED'
             and row['reason_code'] == 'TIMEOUT'),
        ):
            mode_counts = {}
            for mode in MODES:
                rows = [row for (_, m, a), row in missions.items() if (m, a) == (mode, arm)]
                count = sum(event(row) for row in rows)
                mode_counts[mode] = {'events': count, 'missions': len(rows),
                                     'rate': count / len(rows) if rows else None}
            joint = [(event(missions[seed, 'gui', arm]), event(missions[seed, 'headless', arm]))
                     for seed, m, a in missions
                     if (m, a) == ('gui', arm) and (seed, 'headless', arm) in missions]
            g, h = (mode_counts[m]['rate'] for m in MODES)
            rates[arm][label] = {
                **mode_counts, 'headless_minus_gui_pp': 100 * (h - g) if None not in (g, h) else None,
                'paired_seeds': len(joint), 'gui_only': joint.count((True, False)),
                'headless_only': joint.count((False, True)),
            }
    return rates


def paired_interval(values):
    from scipy.stats import t

    n = len(values)
    avg, sd = mean(values), stdev(values)
    margin = .005
    se = sd / math.sqrt(n)
    half = float(t.ppf(.975, n - 1)) * se
    lower, upper = avg - half, avg + half

    def one_sided(gap):
        if se:
            return float(t.sf(gap / se, n - 1))
        return float(gap < 0) if gap else .5

    return {'n': n, 'mean_m': avg, 'sd_m': sd, 'ci95_m': [lower, upper],
            'p_lower': one_sided(avg + margin), 'p_upper': one_sided(margin - avg),
            'contained': -margin < lower and upper < margin}


def evaluate(spec, attempts, elapsed_s):
    planned = schedule(spec)
    keys = [(row['seed'], row['mode'], row['arm']) for row in attempts]
    if keys != planned[:len(keys)] or not math.isfinite(elapsed_s) or elapsed_s < 0:
        raise ValueError('ledger is not a prefix of the frozen schedule, or elapsed time is invalid')

    counts, infra = Counter(), Counter()
    lost, usable, missions = set(), set(), {}
    stop = None
    for key, row in zip(keys, attempts):
        seed, mode, _ = key
        counts[mode] += 1
        if row['classification'] == 'infra':
            infra[mode] += 1
            lost.add(seed)
        elif row['classification'] == 'mission':
            missions[key] = row
            stop = mission_problem(row)
        else:
            stop = 'unknown_classification'
        if row['hard_failure']:
            stop = row['hard_failure']
        if row['cleanup_ok'] is not True:
            stop = 'cleanup_failed'
        if not row['evidence']:
            stop = 'missing_evidence_reference'
        if not stop and key in missions:
            usable.add(key)
        if infra[mode] * 10 > 2 * len(spec['seeds']):
            stop = stop or 'infra_capacity_exceeded'
        if len(spec['seeds']) - len(lost) < spec['min_complete']:
            stop = stop or 'complete_quartets_unreachable'
        if stop:
            break

    complete = [seed for seed in spec['seeds']
                if all((seed, mode, arm) in usable for mode in MODES for arm in ARMS)]
    result = {'attempted_by_mode': {m: sum(row['mode'] == m for row in attempts) for m in MODES},
              'infra_by_mode': {m: sum(row['mode'] == m and row['classification'] == 'infra'
                                      for row in attempts) for m in MODES},
              'complete_seeds': complete, 'lost_seeds': sorted(lost),
              'rates': reported_rates(missions)}
    if stop:
        return dict(result, status='not_evaluable_as_specified', reason=stop,
                    extra_attempts_after_stop=len(attempts) - sum(counts.values()))
    if elapsed_s > spec['wall_cap_s'] or (len(keys) < len(planned)
                                            and elapsed_s >= spec['wall_cap_s']):
        return dict(result, status='not_evaluable_as_specified', reason='wall_cap')
    if len(keys) < len(planned):
        seed, mode, arm = planned[len(keys)]
        return dict(result, status='continue', next={'seed': seed, 'mode': mode, 'arm': arm},
                    remaining_wall_s=spec['wall_cap_s'] - elapsed_s)
    if len(complete) < spec['min_complete'] or any(infra[m] * 10 > counts[m] for m in MODES):
        return dict(result, status='not_evaluable_as_specified', reason='insufficient_integrity')

    pairs = []
    for seed in complete:
        delta = {mode: missions[seed, mode, 'noncoop']['dv']['rmse']
                 - missions[seed, mode, 'coop']['dv']['rmse'] for mode in MODES}
        pairs.append({'seed': seed, 'delta_gui': delta['gui'], 'delta_headless': delta['headless'],
                      'd_m': delta['headless'] - delta['gui']})
    primary = paired_interval([row['d_m'] for row in pairs])
    status = 'equivalent' if primary['contained'] else 'equivalence_not_established'
    return dict(result, status=status, primary=primary, pairs=pairs)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('preregistration', type=Path)
    parser.add_argument('ledger', type=Path, help='append-only attempt JSONL (empty before first run)')
    parser.add_argument('--elapsed-s', type=float, required=True)
    args = parser.parse_args()
    try:
        spec = json.loads(args.preregistration.read_text())['design']
        attempts = [json.loads(line) for line in args.ledger.read_text().splitlines() if line.strip()]
        result = evaluate(spec, attempts, args.elapsed_s)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
