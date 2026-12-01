"""Passive startup evidence; milestones are ordered by dependency, not receipt time."""
from collections import deque
import json
import os
from pathlib import Path
import re
import time

PATH_ENV = 'AGC_STARTUP_TIMELINE_PATH'
BRINGUP = ('launch_spawned', 'gz_world_clock_advancing', 'entities_ready',
           'px4_own_fmu_ready', 'px4_target_fmu_ready', 'map_valid_and_scenario_ready')
TRANSACTION = ('WAIT_SCENARIO_READY', 'RESETTING', 'WAITING_EPOCH', 'RESETTING_PHASE',
               'WAITING_GATES', 'WAITING_AIR_HOVER', 'RELEASING_CONTROL', 'ACTIVE')
SEGMENTS = ('bringup', 'start_transaction', 'observation')
SOURCES = dict(zip(BRINGUP, (
    r'\[launch\]|ros2 launch', r'\[gazebo-|\[parameter_bridge-|\[scene_spawn_gate ',
    r'\[scene_spawn_gate ', r'px4_own_gate|px4_target_gate|\[MicroXRCEAgent-',
    r'px4_target_gate|\[target_driver-|\[px4-|\[MicroXRCEAgent-',
    r'\[scenario_reset[- ]|\[map_adapter[- ]|\[ground_costmap[- ]',
)))
SOURCES.update(dict.fromkeys(TRANSACTION, r'\[task_manager[- ]'))
PHASE = re.compile(r'\[task_manager\].*?\bstartup_phase=(\w+) wall_unix_ns=(\d+) mono_ns=(\d+) sim_ns=(-?\d+)')
DIED = re.compile(r'^\[ERROR\] \[([^\]]+)-\d+\]: process has died \[pid \d+, exit code (-?\d+),')
AIR_LOAD_FAILED = re.compile(r'^\[ERROR\] \[agc_air\.component_loader\]: (air component load failed: .+)$')


class StartupTimeline:
    def __init__(self, run_dir, log_path, backend, entities='all', *, allow_path_override=True):
        self.root, self.log = Path(run_dir), Path(log_path)
        override = os.getenv(PATH_ENV) if allow_path_override else None
        self.path = Path(override) if override else self.root / 'metrics' / 'startup_timeline.json'
        self.sim = self.failure = self.request_mono_ns = self._teardown_offset = None
        self._levels, self._bounds, self._subscriptions, self.errors = {}, {}, [], []
        skipped = set()
        if backend != 'full':
            skipped.update((*BRINGUP[3:5], 'RESETTING_PHASE', 'WAITING_AIR_HOVER', 'RELEASING_CONTROL'))
        if entities != 'all':
            skipped.update((BRINGUP[5], *TRANSACTION))
        if entities == 'target':
            skipped.add(BRINGUP[3])
        self.doc = {'schema': 'startup-timeline-v1', 'backend': backend}
        for segment, names in zip(SEGMENTS, (BRINGUP, TRANSACTION, ())):
            self.doc[segment] = dict(outcome='not_run', started_wall_unix_s=None, elapsed_wall_s=None,
                                     timeout_wall_s=None, sim_start_s=None, sim_end_s=None,
                                     milestones=[dict(name=name, status='not_applicable' if name in skipped
                                                      else 'not_observed', wall_unix_s=None,
                                                      elapsed_wall_s=None, sim_s=None) for name in names])

    def safe(self, component, fn, *args, **kwargs):
        try:
            return fn(*args, **kwargs)
        except Exception as exc:  # Observability must not change process outcome or cleanup.
            self.errors.append({'component': component, 'error': f'{type(exc).__name__}: {exc}'})

    def begin(self, segment, timeout):
        self._bounds[segment] = [time.monotonic_ns(), None, None]
        self.doc[segment].update(started_wall_unix_s=time.time(), timeout_wall_s=timeout,
                                 sim_start_s=self.sim, outcome='running')

    def request(self, timeout):
        self.request_mono_ns = time.monotonic_ns()
        wait_s = (self.request_mono_ns - self._bounds['start_transaction'][0]) * 1e-9
        self.doc['start_transaction'].update(request_wall_unix_s=time.time(), service_wait_wall_s=wait_s,
                                             timeout_wall_s=wait_s + timeout)

    def _log_offset(self):
        return self.safe('launch_log_size', lambda: self.log.stat().st_size) if self.log.is_file() else 0

    def end(self, segment, outcome, reason=None, checks=None):
        row = self.doc[segment]
        if row['outcome'] != 'running':
            return
        now = time.monotonic_ns()
        self._bounds[segment][1:] = [now, self.safe('launch_log_size', self._log_offset)]
        row.update(outcome=outcome, elapsed_wall_s=(now - self._bounds[segment][0]) * 1e-9, sim_end_s=self.sim)
        row.update({key: val for key, val in (('ready_checks', checks), ('reason', reason)) if val is not None})
        if outcome == 'failed' and self.failure is None:
            self.failure = (segment, reason)

    def before_teardown(self):
        self._teardown_offset = self.safe('launch_log_size', self._log_offset)

    def finish_open(self, reason, outcome):
        for segment in self._bounds:
            self.safe(segment + '_end', self.end, segment, outcome, reason)

    def _mark(self, segment, name, wall, mono, sim):
        row = next((m for m in self.doc[segment]['milestones'] if m['name'] == name), None)
        if row and row['status'] == 'not_observed':
            row.update(status='observed', wall_unix_s=wall,
                       elapsed_wall_s=(mono - self._bounds[segment][0]) * 1e-9, sim_s=sim)

    def mark(self, name):
        if self.doc['bringup']['outcome'] == 'running':
            self._mark('bringup', name, time.time(), time.monotonic_ns(), self.sim)

    def clock(self, sim):
        previous, self.sim = self.sim, sim
        if previous is not None and sim > previous:
            self.mark(BRINGUP[1])

    def _level(self, key, value):
        self._levels[key] = bool(value)
        if self._levels.get('map') and self._levels.get('scenario'):
            self.mark(BRINGUP[5])

    def map_valid(self, value):
        self._level('map', value)

    def attach(self, node):
        from agc_control.qos_profiles import sensor_stream_qos, state_latched_qos
        from std_msgs.msg import Bool
        def subscribe(typ, topic, handler, qos):
            def callback(msg):  # rclpy treats a second argument as MessageInfo.
                self.safe('callback:' + topic, handler, msg)
            sub = self.safe('subscription:' + topic, node.create_subscription, typ, topic, callback, qos)
            if sub is not None:
                self._subscriptions.append(sub)
        latched = state_latched_qos()
        subscribe(Bool, '/agc/sim/entities_ready', lambda m: m.data and self.mark(BRINGUP[2]), latched)
        marks = self.doc['bringup']['milestones']
        if marks[5]['status'] != 'not_applicable':
            subscribe(Bool, '/agc/scenario/ready', lambda m: self._level('scenario', m.data), latched)
        for idx, prefix in ((3, '/fmu'), (4, '/px4_1/fmu')):
            if marks[idx]['status'] != 'not_applicable':
                from px4_msgs.msg import VehicleOdometry
                # Require live PX4 traffic: BEST_EFFORT + VOLATILE.
                subscribe(VehicleOdometry, prefix + '/out/vehicle_odometry',
                          lambda _, name=BRINGUP[idx]: self.mark(name), sensor_stream_qos(depth=1))

    def detach(self, node):
        for sub in self._subscriptions:
            self.safe('destroy_subscription', node.destroy_subscription, sub)
        self._subscriptions.clear()

    def _index_log(self):
        tails = {key: deque(maxlen=30) for key in (*SOURCES, 'launch')}
        tx_end = self._bounds.get('start_transaction', (None, None))[1]
        child = load_failure = None
        if not self.log.is_file():
            return tails, child, load_failure
        with self.log.open('rb') as stream:
            while raw := stream.readline():
                offset, line = stream.tell(), raw.decode('utf-8', 'replace').rstrip()
                if (self._teardown_offset is not None and offset > self._teardown_offset
                        or '[launch]: user interrupted' in line or line.startswith('[INFO]') and 'sending signal' in line):
                    break  # Intentional teardown is not a startup failure.
                tails['launch'].append(line)
                for key, pattern in SOURCES.items():
                    if re.search(pattern, line):
                        tails[key].append(line)
                if self.request_mono_ns is not None and tx_end is not None and (event := PHASE.search(line)):
                    name, wall, mono, sim = event.groups()
                    if self.request_mono_ns <= int(mono) <= tx_end:
                        self._mark('start_transaction', name, int(wall) * 1e-9, int(mono), int(sim) * 1e-9)
                if load_failure is None and (match := AIR_LOAD_FAILED.match(line)):
                    load_failure = match[1]
                if child is None and (match := DIED.match(line)) and int(match[2]) != 0:
                    segment = next((key for key, (_, _, end) in self._bounds.items()
                                    if end is not None and offset <= end), 'observation')
                    child = (segment, f'unexpected child exit: {match[1]} (code={match[2]})', line)
        return tails, child, load_failure

    def save(self):
        tails, child, load_failure = self.safe('launch_log_read', self._index_log) or ({'launch': ()}, None, None)
        self.doc['failure'] = None
        candidates = (load_failure and ('bringup', load_failure), self.failure, child and child[:2])
        if any(candidates):
            segment, reason = min(filter(None, candidates), key=lambda f: SEGMENTS.index(f[0]))
            row = self.doc[segment]
            marks = row['milestones']
            missing = next((m['name'] for m in marks if m['status'] == 'not_observed'), None)
            if segment == 'start_transaction':
                last = next((m['name'] for m in reversed(marks) if m['status'] == 'observed'), missing)
                missing = last if last != 'ACTIVE' else None
            failure = self.doc['failure'] = dict(segment=segment, reason=reason, first_unpassed_milestone=missing,
                                                 elapsed_wall_s=row['elapsed_wall_s'], timeout_wall_s=row['timeout_wall_s'])
            if child:
                failure['child_exit'] = child[2]
            self.safe('terminal_explanation', self._explain, failure, tails.get(missing) or tails['launch'])
        self.doc['diagnostic_errors'] = self.errors
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.doc, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
        return str(self.path)

    def _explain(self, failure, tail):
        with (self.root / 'terminal_explanation.txt').open('a', encoding='utf-8') as stream:
            text = json.dumps(failure, ensure_ascii=False)
            stream.write(f'\n[启动/运行诊断]\n{text}\n相关日志（最多 30 行）：{self.log}\n')
            stream.write(('\n'.join(tail) if tail else '无可用日志') + '\n')
