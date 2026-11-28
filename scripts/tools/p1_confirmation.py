#!/usr/bin/env python3
"""Advance the frozen P1 paired batch and judge its final confidence interval."""

import argparse
import json
import math
from pathlib import Path
from statistics import mean, stdev

from p1_sigma_pilot import candidate_n, evaluate_batch


def evaluate(spec, attempts, elapsed_s):
    decision = spec['decision']['P1']
    planning = spec['statistics']['P1']['planning']
    threshold = decision['minimum_meaningful_effect']
    alpha = decision['alpha']
    if not math.isfinite(threshold) or threshold <= 0 or not 0 < alpha < 1:
        raise ValueError('invalid frozen decision rule')
    result = evaluate_batch(spec['design'], attempts, elapsed_s)
    if result['status'] != 'completed':
        return result

    from scipy.stats import t

    deltas = [row['delta_m'] for row in result['pairs']]
    n = len(deltas)
    avg, sd = mean(deltas), stdev(deltas)
    se = sd / math.sqrt(n)
    half = float(t.ppf(1 - alpha / 2, n - 1)) * se
    lo, hi = avg - half, avg + half
    gap = avg - threshold

    if lo > threshold:
        status = 'supported'
    elif hi < threshold:
        status = 'falsified'
    else:
        status = 'inconclusive'

    if se:
        p_support = float(t.sf(gap / se, n - 1))
        p_falsify = float(t.cdf(gap / se, n - 1))
    else:
        p_support = .5 if gap == 0 else float(gap < 0)
        p_falsify = 1 - p_support
    result.update(status=status, primary={
        'n': n, 'mean_delta_m': avg, 'sd_m': sd, 'ci_m': [lo, hi],
        'confidence': 1 - alpha, 'mme_m': threshold,
        'p_support_one_sided': p_support, 'p_falsify_one_sided': p_falsify,
    })
    if status == 'inconclusive':
        sigma = max(sd, planning['sigma_m'])
        margin = abs(gap)
        projected = (candidate_n(sigma, [margin], alpha, planning['power'])['%g' % margin]
                     if margin else None)
        result['followup_planning'] = {
            'absolute_gap_m': margin, 'sigma_m': sigma,
            'approximate_total_pairs': max(2, projected['formula_n']) if projected else None,
            'finite_t_min_pairs': (projected['t_power_n']
                                   if projected and projected['t_power_n'] <= 4096 else None),
            'finite_t_search_max_pairs': 4096,
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('preregistration', type=Path)
    parser.add_argument('ledger', type=Path, help='append-only attempt JSONL')
    parser.add_argument('--elapsed-s', type=float, required=True)
    args = parser.parse_args()
    try:
        spec = json.loads(args.preregistration.read_text())
        rows = [json.loads(line) for line in args.ledger.read_text().splitlines() if line.strip()]
        result = evaluate(spec, rows, args.elapsed_s)
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
