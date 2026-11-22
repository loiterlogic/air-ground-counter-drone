"""Read-only status for a workbench-owned demo process."""

import json
import math
import time

import common
import status_map


STATUS_ENV = 'AGC_DEMO_WORKBENCH_STATUS'
ALGORITHMS = {
    'map': '地图融合 · map_adapter',
    'planner': 'Hybrid A*（SE(2)）',
    'tracking': 'Samson 前馈与反馈',
    'safety': '地面安全层 · ground_safety_filter',
}
DIAGNOSTICS = {
    'planner': ('/agc/ground/planner_status', ('success', 'failure', 'outcome',
                 'path_revision', 'plan_wall_ms', 'path_length_m')),
    'tracking': ('/agc/ground/recovery_status', ('state', 'classification', 'inputs_trusted',
                  'action', 'path_end', 'at_goal')),
    'safety': ('/agc/ground/safety_status', ('state', 'reason')),
}


class WorkbenchStatus:
    def __init__(self, path, result):
        self.path = path
        self.result = result
        self.stage = 'world'
        self.pending = []
        self.samples = {}
        self.last_write = 0.0
        self.task = None
        self.task_rx = None

    def attach(self, monitor):
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Bool, String

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        entities = self.result.get('entities', 'all')
        if entities != 'target':
            monitor.node.create_subscription(
                Bool, '/agc/map/valid', lambda msg: self.record('map', {'valid': msg.data}), qos)
        if entities == 'all':
            for key, (topic, fields) in DIAGNOSTICS.items():
                monitor.node.create_subscription(
                    String, topic, lambda msg, name=key, keys=fields: self.record_json(
                        name, keys, msg.data), qos)

    def record(self, name, values):
        self.samples[name] = (time.monotonic(), values)

    def record_json(self, name, keys, raw):
        try:
            data = json.loads(raw)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        fields = {k: data[k] for k in keys if k in data and (
            data[k] is None or isinstance(data[k], (str, int, bool))
            or isinstance(data[k], float) and math.isfinite(data[k]))}
        if fields:
            self.record(name, fields)

    def modules(self):
        now = time.monotonic()
        return {name: dict(values, age_s=round(now - received, 1))
                for name, (received, values) in self.samples.items()}

    def tick(self, monitor):
        if monitor.state_name:
            self.task = {
                'code': monitor.state_name,
                'label': status_map.state_by_name(monitor.state_name)['text'],
                'reason': monitor.reason,
                'reason_text': status_map.reason_text(monitor.reason),
            }
            self.task_rx = monitor.state_rx
        self.publish()

    def publish(self, stage=None):
        now = time.monotonic()
        if stage is not None:
            self.stage = stage
        elif now - self.last_write < 0.5:
            return
        self.last_write = now
        doc = {
            'stage': self.stage,
            'run_dir': self.result['run_dir'],
            'run_id': self.result.get('run_id') or self.result.get('logger_run_id'),
            'entities': self.result.get('entities', 'all'),
            'pending': self.pending,
            'modules': self.modules(),
            'task': self.task,
            'task_age_s': None if self.task_rx is None else round(now - self.task_rx, 1),
        }
        common.write_json(self.path, doc)
