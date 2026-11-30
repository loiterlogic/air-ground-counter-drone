"""Offline blackbox analysis. Simulation, PX4, and RMW wall clocks stay distinct."""
from __future__ import annotations

from bisect import bisect_right
from collections import defaultdict, deque
import csv
from dataclasses import dataclass, field
import heapq
import json
import math
from pathlib import Path
import re
from statistics import fmean
from typing import Any, Iterable, Mapping

from blackbox_decode import DecodeUnavailable, DecodedMessage, iter_decoded_messages
from blackbox_gz_stats import CSV_NAME

CLOCK = '/clock'
RESET = '/agc/scenario/reset_epoch'
EPISODE = '/agc/task/episode'
SAFETY = '/agc/ground/safety_status'
NADIR = '/agc/perception/nadir_timing'
PLANNER = '/agc/ground/planner_status'
MAP = '/agc/map/source_status'
OBSTACLES = '/agc/obstacles'
RAW_CMD = '/agc/ground/cmd_vel_raw'
SAFE_CMD = '/agc/ground/cmd_vel'
RELAY = '/model/agc_car/cmd_vel'
AIR_ODOM = '/agc/air/odom'
AIR_SETPOINT = '/fmu/in/trajectory_setpoint'
PATH = '/agc/ground/path'
PX4_TOPICS = {'/fmu/out/vehicle_odometry': 'own', '/px4_1/fmu/out/vehicle_odometry': 'target'}
OWN_PX4 = next(iter(PX4_TOPICS))
HEADER_TOPICS = (OBSTACLES, '/agc/targets', AIR_ODOM, RAW_CMD, SAFE_CMD)
AGE_FIELDS = ('map_age_s', 'cmd_age_s', 'body_age_s')
DIRECT = {
    'nadir_frame_wall_ms': f'{NADIR}.frame_wall_ms',
    'planner_wall_ms': f'{PLANNER}.plan_wall_ms',
    'safety_elapsed_wall_ms': f'{SAFETY}.budget_ms (elapsed, not configured threshold)',
}
_NS = 1_000_000_000
_WALL_MIN_NS = 1_000_000_000_000_000_000
_QUANTIZATION_NS = 4_000_000
_CLOCK_MAX_GAP_NS = 100_000_000
_WARN_MS = 50.0
_REANCHOR_MS = 100.0
_DRIFT_FIT_INTERVAL_NS = 50_000_000
_DRIFT_FIT_MAX_SAMPLES = 20_000


@dataclass(frozen=True)
class Hop:
    name: str
    source: str
    target: str
    max_gap_ms: int
    association: str


HOPS = (
    Hop('px4_to_adapter', OWN_PX4, AIR_ODOM, 50, 'subscription directly publishes odometry; no shared message ID'),
)
# Relay has a direct zero-command path as well as timer/watchdog/reset publishes.
# Their recorded Twist outputs cannot identify the publisher branch, even if values match.
UNRESOLVED_HOP = ('safety_to_relay', SAFE_CMD, RELAY)
RELAY_UNRESOLVED = 'relay output has no trigger identity: direct zero-command, timer and reset outputs are indistinguishable'


def _number(value: Any) -> float | None:
    if type(value) not in (int, float):
        return None
    try:
        value = float(value)
    except OverflowError:
        return None
    return value if math.isfinite(value) else None


def _safety_budget(reason: Any) -> float | None:
    match = re.fullmatch(r'budget [0-9.]+ ms > ([0-9]+(?:\.[0-9]+)?) ms', reason) if isinstance(reason, str) else None
    if match:
        budget = _number(float(match[1]))
        if budget is not None and budget > 0:
            return budget
    return None


def _stamp_ns(value: Any) -> int | None:
    sec, nsec = getattr(value, 'sec', None), getattr(value, 'nanosec', None)
    if (type(sec) is int and type(nsec) is int and 0 <= nsec < _NS
            and 0 <= sec < _WALL_MIN_NS // _NS):
        return sec * _NS + nsec
    return None


def _header_ns(msg: Any) -> int | None:
    return _stamp_ns(getattr(getattr(msg, 'header', None), 'stamp', None))


def _payload(msg: Any) -> dict:
    try:
        result = json.loads(getattr(msg, 'data', None))
    except (TypeError, ValueError):
        return {}
    return result if isinstance(result, dict) else {}


@dataclass
class SimClock:
    stamp: int | None = None
    log_ns: int | None = None
    first_stamp: int | None = None
    first_log_ns: int | None = None
    last_stamp: int | None = None
    count: int = 0
    generation: int = 0
    identities: dict[str, int] = field(default_factory=dict)

    def observe(self, row: DecodedMessage) -> None:
        if row.topic == CLOCK:
            stamp = _stamp_ns(getattr(row.msg, 'clock', None))
            if stamp is None:
                if self.stamp is not None:
                    self.generation += 1
                self.stamp = self.log_ns = None
                return
            if self.last_stamp is not None and stamp < self.last_stamp:
                self.generation += 1
            self.stamp, self.log_ns, self.last_stamp = stamp, row.log_time_ns, stamp
            if not self.count:
                self.first_stamp, self.first_log_ns = stamp, row.log_time_ns
            self.count += 1
        elif row.topic in (RESET, EPISODE) and type(value := getattr(row.msg, 'data', None)) is int:
            previous = self.identities.setdefault(row.topic, value)
            if previous != value:
                self.identities[row.topic] = value
                self.generation += 1

    def at(self, log_ns: int) -> int | None:
        if self.stamp is None or self.log_ns is None:
            return None
        # Use the most recent clock observation only if nearby in recording order/time;
        # never substitute the recorder clock for a missing /clock source.
        if log_ns < _WALL_MIN_NS and self.log_ns < _WALL_MIN_NS:
            if -_QUANTIZATION_NS <= log_ns - self.stamp <= _CLOCK_MAX_GAP_NS:
                return self.stamp
        elif 0 <= log_ns - self.log_ns <= _CLOCK_MAX_GAP_NS:
            return self.stamp
        return None

    def bounds(self) -> dict | None:
        if self.first_stamp is None or self.last_stamp is None:
            return None
        return {'clock_msg_count': self.count, 'clock_first_s': round(self.first_stamp / _NS, 6),
                'clock_last_s': round(self.last_stamp / _NS, 6),
                'clock_span_s': round(max(0, self.last_stamp - self.first_stamp) / _NS, 6),
                'first_bag_timestamp_ns': self.first_log_ns}


@dataclass
class _Drift:
    role: str
    samples: int = 0
    reset_samples: int = 0
    generation: int = 0
    origin_ns: int | None = None
    offset_origin_ns: int | None = None
    last_reset: tuple[int, int, int | None] | None = None
    last: tuple[int, int, int] | None = None
    anchor_us: float | None = None
    fit: list[tuple[float, float]] = field(default_factory=list)
    last_fit_ns: int | None = None
    segments: list[dict] = field(default_factory=list)
    events: list[dict] = field(default_factory=list)

    def _flush(self) -> None:
        if self.fit:
            n = len(self.fit)
            mx, my = fmean(x for x, _ in self.fit), fmean(y for _, y in self.fit)
            xx = sum((x - mx) ** 2 for x, _ in self.fit)
            slope = sum((x - mx) * (y - my) for x, y in self.fit) / xx if xx else None
            residual = max(abs(y - my - slope * (x - mx)) for x, y in self.fit) if slope is not None else None
            self.segments.append({'samples': n, 'sim_start_s': self.origin_ns / _NS,
                                  'sim_end_s': self.origin_ns / _NS + self.fit[-1][0],
                                  'initial_offset_ms': self.offset_origin_ns / 1e6,
                                  'drift_slope_ms_per_sim_s': slope, 'max_residual_ms': residual})
        self.fit.clear()
        self.origin_ns = self.offset_origin_ns = self.last_fit_ns = None

    def observe(self, row: DecodedMessage, sim_ns: int | None, generation: int) -> None:
        px4_us = getattr(row.msg, 'timestamp', None)
        reset = getattr(row.msg, 'reset_counter', None)
        if generation != self.generation:
            self._flush()
            self.last, self.anchor_us, self.generation = None, None, generation
        reset_changed = False
        if type(reset) is int and 0 <= reset <= 255:
            self.reset_samples += 1
            if self.last_reset is not None and reset != self.last_reset[0]:
                reset_changed = True
                self.events.append({'kind': 'reset_counter_change', 'role': self.role,
                                    'before': self.last_reset[0], 'after': reset,
                                    'log_interval_ns': [self.last_reset[1], row.log_time_ns],
                                    'sim_interval_s': [_sim_s(self.last_reset[2]), _sim_s(sim_ns)],
                                    'suspected_causes': ['EKF reset; live adapter drops its anchor']})
            self.last_reset = reset, row.log_time_ns, sim_ns
        if sim_ns is None or type(px4_us) is not int or px4_us <= 0:
            if reset_changed:
                self._flush()
                self.last = self.anchor_us = None
            return
        self.samples += 1
        offset_us = sim_ns // 1_000 - px4_us
        offset_ns = sim_ns - px4_us * 1_000
        jump_ms = (offset_us - self.anchor_us) / 1_000 if self.anchor_us is not None else None
        # Match the live mapper's EMA and strict comparison. The observer does not
        # see callbacks or drops inside the adapter: a threshold match is not proof.
        reanchor = jump_ms is not None and abs(jump_ms) > _REANCHOR_MS
        if jump_ms is not None and abs(jump_ms) > _WARN_MS and self.last is not None:
            previous_sim, previous_log, previous_offset = self.last
            causes = ['EKF reset'] if reset_changed else ['PX4/DDS timesync (UXRCE_DDS_SYNCT)',
                                                           'simulator pacing or clock delivery skew']
            self.events.append({'kind': 'offset_jump', 'role': self.role,
                                'severity': 'reanchor_threshold_crossed' if reanchor else 'warning',
                                'offset_jump_vs_ema_ms': jump_ms,
                                'offset_delta_from_previous_sample_ms': (offset_ns - previous_offset) / 1e6,
                                'log_interval_ns': [previous_log, row.log_time_ns],
                                'sim_interval_s': [_sim_s(previous_sim), _sim_s(sim_ns)],
                                'suspected_causes': causes})
        if reanchor or reset_changed:
            self._flush()
        self.anchor_us = (offset_us if self.anchor_us is None or reanchor or reset_changed
                          else 0.95 * self.anchor_us + 0.05 * offset_us)
        if self.origin_ns is None:
            self.origin_ns, self.offset_origin_ns = sim_ns, offset_ns
        if self.last_fit_ns is None or sim_ns - self.last_fit_ns >= _DRIFT_FIT_INTERVAL_NS:
            self.fit.append(((sim_ns - self.origin_ns) / _NS, (offset_ns - self.offset_origin_ns) / 1e6))
            self.last_fit_ns = sim_ns
            if len(self.fit) >= _DRIFT_FIT_MAX_SAMPLES:
                self._flush()
        self.last = sim_ns, row.log_time_ns, offset_ns

    def report(self) -> dict:
        self._flush()
        fitted = [segment for segment in self.segments if segment['drift_slope_ms_per_sim_s'] is not None]
        longest = max(fitted, key=lambda x: x['samples']) if fitted else None
        return {'status': 'available' if fitted else 'unavailable', 'matched_samples': self.samples,
                'reason': None if fitted else 'no comparable PX4 and advancing /clock samples',
                'reset_counter_status': 'available' if self.reset_samples else 'unavailable',
                'reset_counter_samples': self.reset_samples,
                'drift_slope_ms_per_sim_s': longest['drift_slope_ms_per_sim_s'] if longest else None,
                'max_residual_ms': max((segment['max_residual_ms'] for segment in fitted), default=None),
                'linear_fit_segments': self.segments, 'events': self.events}


def _sim_s(ns: int | None) -> float | None:
    return ns / _NS if ns is not None else None


def audit_px4_drift(rows: Iterable[DecodedMessage]) -> dict:
    clock = SimClock()
    states = {role: _Drift(role) for role in PX4_TOPICS.values()}
    for row in rows:
        clock.observe(row)
        if row.topic in PX4_TOPICS:
            states[PX4_TOPICS[row.topic]].observe(row, clock.at(row.log_time_ns), clock.generation)
    reports = {role: state.report() for role, state in states.items()}
    return {'status': 'available' if any(x['status'] == 'available' for x in reports.values()) else 'unavailable',
            'basis': 'approximate record-order /clock as-of minus VehicleOdometry.timestamp (not timestamp_sample)',
            'warning_ms': _WARN_MS, 'reanchor_ms': _REANCHOR_MS,
            'fit_min_sim_sample_interval_ms': _DRIFT_FIT_INTERVAL_NS / 1e6,
            'threshold_comparison': 'strict >; crossing suggests, but does not prove, a runtime reanchor',
            'vehicles': reports, 'clock': clock.bounds()}


def px4_drift_for_bag(bag: str | Path | None) -> dict:
    if not bag:
        return dict(audit_px4_drift(()), reason='no MCAP bag')
    unavailable: dict[str, str] = {}
    try:
        result = audit_px4_drift(iter_decoded_messages(bag, (CLOCK, RESET, EPISODE, *PX4_TOPICS),
                                                       include_publish_time=False, unavailable_topics=unavailable))
        result['unavailable_topics'] = unavailable
        for topic, role in PX4_TOPICS.items():
            if topic in unavailable:
                result['vehicles'][role]['reason'] = unavailable[topic]
        return result
    except DecodeUnavailable as exc:
        return dict(audit_px4_drift(()), reason=str(exc))


class _AsOf:
    """Recent source candidates only; an epoch change invalidates all candidates."""

    def __init__(self):
        self.cache: dict[str, deque[int]] = defaultdict(lambda: deque(maxlen=4096))
        self.frontier: dict[str, int] = {}
        self.broken_order: set[str] = set()

    def add(self, row: DecodedMessage) -> None:
        if (wall_ns := row.publish_time_ns) is None:
            return
        # Retain record-order snapshots; clocks can regress only via explicit
        # evidence here, and cannot safely be stitched across a publisher regression.
        previous = self.frontier.get(row.topic)
        if previous is not None and wall_ns < previous:
            self.cache[row.topic].clear()
            self.broken_order.add(row.topic)
        self.frontier[row.topic] = wall_ns
        self.cache[row.topic].append(wall_ns)

    def match(self, hop: Hop, row: DecodedMessage) -> int | None:
        latest = row.publish_time_ns
        if latest is None:
            return None
        limit = latest - hop.max_gap_ms * 1_000_000
        for candidate in reversed(self.cache.get(hop.source, ())):
            if candidate > latest:
                continue
            return candidate if candidate >= limit else None
        return None


@dataclass
class _Samples:
    values: dict[str, list[float]] = field(default_factory=lambda: defaultdict(list))
    worst: list[tuple[float, int, dict]] = field(default_factory=list)
    budget_known: set[str] = field(default_factory=set)
    sequence: int = 0
    csv_writer: Any = None

    def add(self, key: str, value: float | None, row: DecodedMessage, sim_ns: int | None, *,
            budget_ms: float | None = None, exceeded: bool | None = None) -> None:
        if value is None or not math.isfinite(value) or value < 0:
            return
        self.values[key].append(value)
        if self.csv_writer is not None and sim_ns is not None:
            self.csv_writer.writerow({'sim_time_s': _sim_s(sim_ns), key: value})
        if budget_ms is not None or exceeded is not None:
            self.budget_known.add(key)
        if exceeded is not True and (budget_ms is None or value <= budget_ms):
            return
        self.sequence += 1
        over = value - budget_ms if budget_ms is not None else None
        entry = {'metric': key, 'value_ms': value, 'budget_ms': budget_ms, 'excess_ms': over,
                 'sim_time_s': _sim_s(sim_ns), 'publish_time_ns': row.publish_time_ns,
                 'log_time_ns': row.log_time_ns,
                 'evidence': 'threshold' if budget_ms is not None else 'node-reported BUDGET_EXCEEDED'}
        item = (over if over is not None else value, self.sequence, entry)
        if len(self.worst) < 10:
            heapq.heappush(self.worst, item)
        else:
            heapq.heappushpop(self.worst, item)

    def stats(self, key: str) -> dict:
        points = sorted(self.values.get(key, ()))
        result: dict[str, Any] = {'status': 'available' if points else 'unavailable', 'count': len(points)}
        for name, q in (('p50_ms', 0.50), ('p95_ms', 0.95), ('p99_ms', 0.99)):
            value = None
            if points:
                rank = q * (len(points) - 1)
                lower = math.floor(rank)
                value = round(points[lower] + (points[math.ceil(rank)] - points[lower]) * (rank - lower), 6)
            result[name] = value
        return result


WALL_BUDGET_METRICS = (*DIRECT, *(hop.name for hop in HOPS))
SIM_KEYS = {topic: 'age_' + topic.strip('/').replace('/', '_') + '_ms' for topic in HEADER_TOPICS}
DIAG_KEYS = {field: 'safety_' + field.removesuffix('_s') + '_ms' for field in AGE_FIELDS}
PLOT_FIELDS = ('sim_time_s', *SIM_KEYS.values(), *DIAG_KEYS.values(), *DIRECT, *(h.name for h in HOPS))
LATENCY_TOPICS = {CLOCK, RESET, EPISODE, NADIR, PLANNER, SAFETY, *HEADER_TOPICS,
                  *(topic for hop in HOPS for topic in (hop.source, hop.target))}


def analyze_latency(rows: Iterable[DecodedMessage], *, command_source: str | None = None,
                    wall_budgets_ms: Mapping[str, float] | None = None, csv_file: Any = None) -> dict:
    """Analyze one pass; wall hops use bounded, explicitly approximate causal as-of pairs."""
    budgets = wall_budgets_ms or {}
    clock = SimClock()
    samples = _Samples()
    if csv_file is not None:
        samples.csv_writer = csv.DictWriter(csv_file, fieldnames=PLOT_FIELDS)
        samples.csv_writer.writeheader()
    asof = _AsOf()
    received: dict[str, int] = defaultdict(int)
    published: dict[str, int] = defaultdict(int)
    for row in rows:
        generation = clock.generation
        clock.observe(row)
        if clock.generation != generation:
            asof.cache.clear()
            asof.frontier.clear()
        sim_ns = clock.at(row.log_time_ns)
        received[row.topic] += 1
        if row.publish_time_ns is not None:
            published[row.topic] += 1
        payload = _payload(row.msg) if row.topic in (PLANNER, NADIR) else {}
        if row.topic in SIM_KEYS:
            stamp = _header_ns(row.msg)
            if sim_ns is not None and stamp is not None:
                samples.add(SIM_KEYS[row.topic], (sim_ns - stamp) / 1e6, row, sim_ns)
        if row.topic == SAFETY and getattr(row.msg, 'schema_version', None) == 1:
            for attr, key in DIAG_KEYS.items():
                value = _number(getattr(row.msg, attr, None))
                samples.add(key, value * 1e3 if value is not None else None, row, sim_ns)
            key = 'safety_elapsed_wall_ms'
            exceeded = getattr(row.msg, 'code', None) == 9 or getattr(row.msg, 'state', None) == 'BUDGET_EXCEEDED'
            budget = _safety_budget(getattr(row.msg, 'reason', None)) if exceeded else None
            samples.add(key, _number(getattr(row.msg, 'budget_ms', None)), row, sim_ns,
                        budget_ms=budgets.get(key, budget), exceeded=exceeded if exceeded else None)
        if row.topic == NADIR and payload.get('frame_status') == 'published':
            key = 'nadir_frame_wall_ms'
            budget = _number(payload.get('budget_ms'))
            samples.add(key, _number(payload.get('frame_wall_ms')), row, sim_ns,
                        budget_ms=budgets.get(key, budget if budget and budget > 0 else None))
        if row.topic == PLANNER and _number(payload.get('planning_time_ms')) is not None:
            key = 'planner_wall_ms'
            samples.add(key, _number(payload.get('plan_wall_ms')), row, sim_ns, budget_ms=budgets.get(key))
        for hop in HOPS:
            if row.topic == hop.target and (source := asof.match(hop, row)) is not None:
                samples.add(hop.name, (row.publish_time_ns - source) / 1e6, row, sim_ns,
                            budget_ms=budgets.get(hop.name))
        if any(row.topic == hop.source for hop in HOPS):
            asof.add(row)
    sim = {topic: {**samples.stats(key), 'source': 'record-order /clock as-of minus header.stamp',
                   'reason_if_unavailable': 'no trustworthy /clock and simulation header pair'}
           for topic, key in SIM_KEYS.items()}
    sim.update({f'{SAFETY}.{attr}': {**samples.stats(key), 'source': 'reported simulation age',
                                    'reason_if_unavailable': 'no nonnegative supported diagnostic values'}
                for attr, key in DIAG_KEYS.items()})
    direct = {key: {**samples.stats(key), 'source': source,
                    'reason_if_unavailable': 'no supported wall-time diagnostic samples',
                    'budget_status': 'available' if key in samples.budget_known else 'unavailable'}
              for key, source in DIRECT.items()}
    hops = {}
    for hop in HOPS:
        stats = samples.stats(hop.name)
        if stats['count']:
            reason = None
        elif not received[hop.source] or not received[hop.target]:
            reason = 'missing hop topic samples'
        elif not published[hop.source] or not published[hop.target]:
            reason = 'no trustworthy MCAP publish_time for both topics'
        else:
            reason = 'no eligible predecessor within association and wall-gap constraints'
        hops[hop.name] = {**stats, 'source_topic': hop.source, 'target_topic': hop.target,
                          'source_publish_time_count': published[hop.source],
                          'target_publish_time_count': published[hop.target],
                          'association': hop.association, 'max_asof_gap_ms': hop.max_gap_ms,
                          'method': 'approximate_as_of_publish_time', 'approximate': True,
                          'reason': reason, 'budget_ms': budgets.get(hop.name),
                          'budget_status': 'available' if hop.name in samples.budget_known else 'unavailable'}
    name, source, target = UNRESOLVED_HOP
    hops[name] = {**samples.stats(name), 'source_topic': source, 'target_topic': target,
                  'method': None, 'reason': RELAY_UNRESOLVED, 'budget_status': 'unavailable'}
    return {'status': 'available' if samples.values else 'unavailable',
            'sim_time_age': sim, 'wall_clock': {'hops': hops, 'node_diagnostics': direct,
            'publish_time_source': 'MCAP publish_time (RMW wall time only); never MCAP log_time',
            'as_of_note': 'Publish-to-publish lag, including scheduling/transport; approximate, not callback runtime. '
                          'Only eligible prior records in the same reset/episode epoch are paired; candidates may be reused.',
            'publish_time_regression_topics': sorted(asof.broken_order),
            'top10_over_budget': [entry for _, _, entry in sorted(samples.worst, reverse=True)],
            'top10_order': 'excess_ms when numeric threshold known, otherwise elapsed_ms for node-reported overruns'},
            'clock': clock.bounds(), 'command_source': command_source}


def _rtf_context(run_dir: Path, step_mode: str | None) -> dict:
    """Summarize unpaused 2 Hz Transport samples in 10 wall-second windows."""
    samples: dict[int, list[float]] = defaultdict(list)
    sidecar = run_dir / 'metrics' / CSV_NAME
    try:
        with sidecar.open(encoding='utf-8', newline='') as stream:
            for row in csv.DictReader(stream):
                if (row.get('paused') or '').lower() != 'false':
                    continue
                try:
                    rtf, real = float(row['rtf']), float(row['real_time_s'])
                except (TypeError, ValueError, KeyError):
                    continue
                if math.isfinite(rtf) and rtf >= 0 and math.isfinite(real) and real >= 0:
                    samples[int(real // 10)].append(rtf)
    except (OSError, UnicodeError, csv.Error):
        pass
    windows = []
    for i, values in sorted(samples.items()):
        mean = fmean(values)
        if step_mode == 'lockstep_sync' or not 0.8 <= mean <= 1.2:
            windows.append({'gz_real_time_start_s': i * 10, 'gz_real_time_end_s': (i + 1) * 10,
                            'rtf_mean': mean, 'samples': len(values), 'clock_quantization_ms': 4.0})
    mean = fmean(rtf for window in samples.values() for rtf in window) if samples else None
    return {'step_mode': step_mode, 'rtf_mean': mean, 'rtf_status': 'available' if samples else 'unavailable',
            'rtf_source': 'unpaused Gazebo Transport WorldStatistics samples' if samples else None,
            'clock_quantization_ms': 4.0 if step_mode == 'lockstep_sync' or windows else None,
            'flagged_windows': windows}


def _json_dict(path: Path) -> dict:
    try:
        value = json.loads(path.read_text(encoding='utf-8'))
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def find_run_bag(run_dir: Path) -> Path | None:
    """Use the manifest or a single unambiguous local recording; never mix runs."""
    recorded = _json_dict(run_dir / 'blackbox_manifest.json').get('bag')
    if isinstance(recorded, dict) and isinstance(name := recorded.get('bag_dir'), str) and name:
        path = Path(name)
        path = path if path.is_absolute() else run_dir / path
        if path.exists():
            return path
    roots = {p.parent for p in run_dir.glob('bags/**/*.mcap')}
    if any(run_dir.glob('*.mcap')):
        roots.add(run_dir)
    return roots.pop() if len(roots) == 1 else None


def write_latency_breakdown(run_dir: str | Path, bag: str | Path | None = None, *,
                            step_mode: str | None = None, command_source: str | None = None,
                            wall_budgets_ms: Mapping[str, float] | None = None) -> dict:
    root = Path(run_dir).resolve()
    if not root.is_dir():
        raise ValueError(f'run directory does not exist: {root}')
    bag = bag if bag is not None else find_run_bag(root)
    bag_report = _json_dict(root / 'blackbox_manifest.json').get('bag')
    result = _json_dict(root / 'result.json')
    opts = result.get('options')
    opts = opts if isinstance(opts, dict) else {}
    if step_mode is None:
        step_mode = ((bag_report or {}).get('step_mode') if isinstance(bag_report, dict) else None) or opts.get('step_mode')
    if command_source is None:
        command_source = ((bag_report or {}).get('command_source') if isinstance(bag_report, dict) else None)
        command_source = command_source or result.get('command_source') or opts.get('command_source')
    metrics = root / 'metrics'
    metrics.mkdir(parents=True, exist_ok=True)
    csv_path = metrics / 'latency_series.csv'
    unavailable: dict[str, str] = {}
    with csv_path.open('w', encoding='utf-8', newline='') as csv_file:
        try:
            if bag is None:
                raise DecodeUnavailable('no unambiguous MCAP bag; pass --bag-dir')
            report = analyze_latency(iter_decoded_messages(bag, LATENCY_TOPICS, unavailable_topics=unavailable),
                                     command_source=command_source, wall_budgets_ms=wall_budgets_ms, csv_file=csv_file)
        except DecodeUnavailable as exc:
            csv_file.seek(0)
            csv_file.truncate()
            report = analyze_latency((), csv_file=csv_file, command_source=command_source)
            report['reason'] = str(exc)
    if report['status'] == 'unavailable':
        report.setdefault('reason', 'no supported clocks, timestamps, or wall diagnostics')
    report.update(schema='agc-latency-breakdown-v1', bag=str(bag) if bag is not None else None,
                  unavailable_topics=unavailable, timing_context=_rtf_context(root, step_mode), series_csv=str(csv_path))
    path = metrics / 'latency_breakdown.json'
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    return report
