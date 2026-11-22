"""固定路点规划的算法无关指标，见 ADR-0060。"""

import math
from collections import Counter, defaultdict
from itertools import pairwise, product


FEASIBILITY = ('feasible', 'infeasible', 'unknown')
STATUSES = ('candidate', 'partial', 'no_path', 'timeout', 'invalid_input', 'infra_error')


def distribution(values):
    """报告样本数与 nearest-rank 分位数。"""
    ordered = sorted(values)
    n = len(ordered)
    return {'n': n, 'p50': ordered[math.ceil(.50 * n) - 1] if n else None,
            'p95': ordered[math.ceil(.95 * n) - 1] if n else None,
            'p99': ordered[math.ceil(.99 * n) - 1] if n else None,
            'max': ordered[-1] if n else None}


def _number(value, field, *, optional=False):
    if value is None and optional:
        return None
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError(f'{field} must be a finite nonnegative number')
    return value


def _point(value, dimension=None):
    if (not isinstance(value, list) or len(value) not in (2, 3)
            or (dimension is not None and len(value) != dimension)
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in value)):
        raise ValueError('path, start and goal must use the same finite 2D or 3D coordinates')
    return value


def _path_metrics(points, start, goal):
    length = 0.0
    previous = None
    turns = []
    for a, b in pairwise(points):
        step = math.dist(a, b)
        if not step:
            continue
        length += step
        direction = tuple((y - x) / step for x, y in zip(a, b))
        if previous is not None:
            cosine = sum(x * y for x, y in zip(previous, direction))
            turns.append(math.acos(max(-1.0, min(1.0, cosine))))
        previous = direction
    straight = math.dist(start, goal)
    return {'path_length_m': length, 'length_over_straight_line': length / straight if straight else None,
            'turn_total_rad': sum(turns), 'turn_max_rad': max(turns, default=0.0)}


def _measure(attempt, case, validator_id):
    status = attempt['status']
    if status not in STATUSES:
        raise ValueError(f'unknown planning status {status!r}')
    elapsed = _number(attempt.get('elapsed_ms'), 'elapsed_ms', optional=status == 'infra_error')
    resource = {key: _number(attempt.get(key), key, optional=True)
                for key in ('cpu_ms', 'peak_rss_bytes', 'expanded_nodes')}
    validation = attempt.get('validation') or {}
    has_common_validation = (isinstance(validation, dict)
                             and validation.get('validator_id') == validator_id
                             and type(validation.get('valid')) is bool)
    resource['validation_elapsed_ms'] = _number(
        validation.get('elapsed_ms') if has_common_validation else None,
        'validation.elapsed_ms', optional=True)
    reported_failure = attempt.get('failure_reason')
    row = {'status': status, 'reported_status': status, 'elapsed_ms': elapsed, 'resource': resource,
           'reported_failure_reason': reported_failure, 'failure_reason': reported_failure,
           'search_outcome': attempt.get('search_outcome'), 'quality': None,
           'wall_budget_exceeded': elapsed is not None and elapsed > case['budget_ms']}
    if status == 'partial':
        row['status'] = 'timeout' if row['failure_reason'] == 'search_timeout' else 'partial_solution'
    if status in ('candidate', 'partial', 'no_path') and row['wall_budget_exceeded']:
        row['status'] = 'timeout'
        if row['failure_reason'] in (None, 'none'):
            row['failure_reason'] = 'wall_budget_exceeded'
    if row['status'] != 'candidate':
        return row

    start, goal = case['start'], case['goal']
    try:
        points = [_point(p, len(start)) for p in attempt.get('path', [])]
    except (ValueError, TypeError):
        return {**row, 'status': 'invalid_solution', 'failure_reason': 'invalid_path_coordinates'}
    if (not points or math.dist(start, points[0]) > case['endpoint_tolerance_m']
            or math.dist(goal, points[-1]) > case['endpoint_tolerance_m']):
        return {**row, 'status': 'invalid_solution', 'failure_reason': 'endpoint_or_empty_path'}
    if not has_common_validation:
        return {**row, 'status': 'unverified_solution', 'failure_reason': 'missing_common_validation'}
    if not validation['valid']:
        return {**row, 'status': 'invalid_solution',
                'failure_reason': validation.get('reason') or 'validation_failed'}

    quality = _path_metrics(points, start, goal)
    for key in ('minimum_clearance_m', 'trajectory_duration_s'):
        quality[key] = _number(validation.get(key), key, optional=True)
    has_clearance = quality['minimum_clearance_m'] is not None
    clearance_status = validation.get('clearance_status', 'measured' if has_clearance else 'unreported')
    scan_limit = _number(validation.get('clearance_scan_limit_m'), 'clearance_scan_limit_m', optional=True)
    if (clearance_status not in ('measured', 'not_detected_within_scan', 'unreported')
            or (clearance_status == 'measured') != has_clearance
            or (clearance_status == 'not_detected_within_scan' and scan_limit is None)):
        raise ValueError('inconsistent clearance status, value or scan limit')
    quality['clearance_status'] = clearance_status
    quality['clearance_scan_limit_m'] = scan_limit
    return {**row, 'status': 'valid_solution', 'quality': quality}


def _summarize(rows):
    statuses = Counter(row['status'] for row in rows)
    n = len(rows)
    solved = statuses['valid_solution']
    missing = statuses['missing']
    quality = [row['quality'] for row in rows if row['quality'] is not None]
    expansions_by_status = defaultdict(list)
    for row in rows:
        count = row.get('resource', {}).get('expanded_nodes')
        if count is not None:
            expansions_by_status[row['status']].append(count)
    return {
        'reliability': {'scheduled': n, 'recorded': n - missing, 'status_counts': dict(statuses),
                        'validated_solution_rate': solved / n if n else None},
        'runtime': {
            'all_reported_elapsed_ms': distribution(row['elapsed_ms'] for row in rows
                                                    if row['elapsed_ms'] is not None),
            'validated_elapsed_ms': distribution(row['elapsed_ms'] for row in rows
                                                  if row['status'] == 'valid_solution'),
            **{key: distribution(row['resource'][key] for row in rows
                                 if row.get('resource', {}).get(key) is not None)
               for key in ('cpu_ms', 'peak_rss_bytes', 'expanded_nodes', 'validation_elapsed_ms')},
            'expanded_nodes_by_status': {status: distribution(counts)
                                         for status, counts in expansions_by_status.items()},
        },
        'path_quality': {key: distribution(record[key] for record in quality if record[key] is not None)
                         for key in ('path_length_m', 'length_over_straight_line', 'turn_total_rad',
                                     'turn_max_rad', 'minimum_clearance_m', 'trajectory_duration_s')},
        'clearance_status_counts': dict(Counter(record['clearance_status'] for record in quality)),
    }


def evaluate_benchmark(spec):
    """计算预登记实验矩阵，保留缺测项与全部失败。"""
    cases = {}
    for case in spec['cases']:
        case_id = case['id']
        if (not isinstance(case_id, str) or not case_id or case_id in cases
                or case['feasibility'] not in FEASIBILITY):
            raise ValueError(f'invalid or duplicate case {case_id!r}')
        _point(case['goal'], len(_point(case['start'])))
        if _number(case['budget_ms'], 'budget_ms') == 0:
            raise ValueError('budget_ms must be positive')
        _number(case['endpoint_tolerance_m'], 'endpoint_tolerance_m')
        cases[case_id] = case
    planners, seeds, repetitions = spec['planners'], spec['seeds'], spec['repetitions']
    validator_id = spec['validator_id']
    if (not cases or not planners or not seeds or type(repetitions) is not int or repetitions < 1
            or any(not isinstance(planner, str) or not planner for planner in planners)
            or any(type(seed) is not int for seed in seeds)
            or len(planners) != len(set(planners)) or len(seeds) != len(set(seeds))
            or not isinstance(validator_id, str) or not validator_id):
        raise ValueError('invalid benchmark matrix or validator_id')
    scheduled = dict.fromkeys(product(planners, cases, seeds, range(repetitions)))
    for attempt in spec['attempts']:
        key = tuple(attempt[k] for k in ('planner', 'case_id', 'seed', 'repetition'))
        if (type(key[2]) is not int or type(key[3]) is not int
                or key not in scheduled or scheduled[key] is not None):
            raise ValueError(f'unscheduled or duplicate attempt {key!r}')
        scheduled[key] = _measure(attempt, cases[key[1]], validator_id)
    rows = []
    by_feasibility = defaultdict(list)
    by_case = defaultdict(list)
    for (planner, case_id, seed, repetition), result in scheduled.items():
        feasibility = cases[case_id]['feasibility']
        row = {'planner': planner, 'case_id': case_id, 'seed': seed, 'repetition': repetition,
               'feasibility': feasibility,
               **(result or {'status': 'missing', 'elapsed_ms': None, 'quality': None})}
        rows.append(row)
        by_feasibility[planner, feasibility].append(row)
        by_case[case_id, planner].append(row)
    return {'schema': 'planning_metrics_v1', 'validator_id': validator_id,
            'cases': list(cases.values()), 'seeds': seeds, 'repetitions': repetitions,
            'environment': spec.get('environment'),
            'complete': all(result is not None for result in scheduled.values()),
            'by_planner': {planner: {group: _summarize(by_feasibility[planner, group])
                                     for group in FEASIBILITY} for planner in planners},
            'by_case': {case_id: {planner: _summarize(by_case[case_id, planner])
                                  for planner in planners} for case_id in cases},
            'attempts': rows}
