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
# 安全层执行方式的展示名（`enforced` 缺失 = 旧版安全层，按"正常链路中断"处理）。
SAFETY_MODE_LABELS = {
    True: '正常链路中断 · 限速与停车生效',
    False: '只判定不执行 · 评估臂',
}
# 实时速度的**新鲜度门**：`/agc/ground/cmd_vel` 是 20 Hz 唯一执行口，命令停发说明
# 链路断了；此时显示「—」而不是把最后一帧速度当成当前速度（与 `cmd_vel_fresh` 同口径）。
SPEED_MAX_AGE_S = 1.0
DIAGNOSTICS = {
    'planner': ('/agc/ground/planner_status', ('success', 'failure', 'outcome',
                 'path_revision', 'plan_wall_ms', 'path_length_m')),
    'tracking': ('/agc/ground/recovery_status', ('state', 'classification', 'inputs_trusted',
                  'action', 'path_end', 'at_goal')),
    # `enforce` / `enforced`：判定与执行分离（ADR-0045 (k)）。
    # 观察臂下 `state` 仍会报 STOP_*，但车不会停——面板必须能把这两件事分开说。
    'safety': ('/agc/ground/safety_status', ('state', 'reason', 'enforce', 'enforced')),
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
        self.speed = None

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
        # 实时速度：**实测**取自 `/agc/ground/odom`（真值差分），命令值另存一栏做对照。
        # 超龄即置 None —— 停发时显示「—」，不把最后一帧当成当前速度。
        now = time.monotonic()
        odom_ok = (monitor.odom_speed is not None and monitor.odom_speed_rx is not None
                   and (now - monitor.odom_speed_rx) < SPEED_MAX_AGE_S)
        cmd_ok = monitor.cmd is not None and (now - monitor.cmd) < SPEED_MAX_AGE_S
        if odom_ok or cmd_ok:
            self.speed = {
                # `speed_mps` 是面板主数值 = 实测模长；无实测时为 None（不拿命令冒充）。
                'speed_mps': round(monitor.odom_speed, 3) if odom_ok else None,
                'vx_mps': round(monitor.odom_vx, 3) if odom_ok else None,
                'peak_mps': None if monitor.odom_speed_max is None
                else round(monitor.odom_speed_max, 3),
                'cmd_v_mps': round(monitor.cmd_v, 3) if cmd_ok else None,
                'age_s': round(now - monitor.odom_speed_rx, 2) if odom_ok else None,
            }
        else:
            self.speed = None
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
            'speed': self.speed,
        }
        common.write_json(self.path, doc)
