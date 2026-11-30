"""Read-only status for a workbench-owned demo process."""

import json
import math
import os
import sys
import time

import common
import status_map


from main import ground_algorithm_catalog

_LIB_DIR = os.path.join(common.ROOT, 'scripts', 'lib')
_TOOLS_DIR = os.path.join(common.ROOT, 'scripts', 'tools')
for _extra_dir in (_LIB_DIR, _TOOLS_DIR):
    if _extra_dir not in sys.path:
        sys.path.insert(0, _extra_dir)

import perf_profile  # noqa: E402
try:
    import gui_renderer_evidence as _gre  # noqa: E402
except Exception:  # noqa: BLE001
    _gre = None

STATUS_ENV = 'AGC_DEMO_WORKBENCH_STATUS'
PERF_SAMPLE_PERIOD_S = 1.5


def _default_algorithm_labels():
    cat = ground_algorithm_catalog()
    def_p = cat['defaults']['planner']
    def_t = cat['defaults']['trajectory_tracker']
    return {
        'map': '地图融合 · map_adapter',
        'planner': cat['planners'].get(def_p, def_p),
        'tracking': cat['trajectory_trackers'].get(def_t, def_t),
        'safety': '地面安全层 · ground_safety_filter',
    }


ALGORITHMS = _default_algorithm_labels()
# 安全层执行方式的展示名（`enforced` 缺失 = 旧版安全层，按"正常链路中断"处理）。
SAFETY_MODE_LABELS = {
    True: '正常链路中断 · 限速与停车生效',
    False: '只判定不执行 · 评估臂',
}
# 实时速度的**新鲜度门**：`/agc/ground/cmd_vel` 是 20 Hz 唯一执行口，命令停发说明
# 链路断了；此时显示「—」而不是把最后一帧速度当成当前速度（与 `cmd_vel_fresh` 同口径）。
SPEED_MAX_AGE_S = 1.0
DIAGNOSTICS = {
    'planner': '/agc/ground/planner_status',
    'tracking': '/agc/ground/recovery_status',
    # `enforce` / `enforced`：判定与执行分离（ADR-0045 (k)）。
    # 观察臂下 `state` 仍会报 STOP_*，但车不会停——面板必须能把这两件事分开说。
    'safety': '/agc/ground/safety_status',
}
# 诊断消息里**全部**字段都进 status.json：前端按模块决定「主要」与「全部」。
# 后端不再挑字段——挑字段等于把展示口径埋进服务端，加一项诊断就要改两处。
MAX_FIELDS = 96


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
        self.rtf_tracker = perf_profile.ClockRtfTracker(window_s=2.0)
        self.proc_profiler = perf_profile.ProcessProfiler()
        self.dds_meter = perf_profile.DdsBandwidthMeter(window_s=3.0)
        self.last_proc_sample = 0.0
        self.proc_snapshot = None
        self.last_ogre_probe = 0.0
        self.renderer_info = None
        headless = bool(result.get('headless'))
        self.ogre_snap = _gre.snapshot() if (_gre is not None and not headless) else None

    def attach(self, monitor):
        from agc_control.qos_profiles import state_latched_qos
        from agc_msgs.msg import GroundSafetyStatus
        from rosidl_runtime_py.convert import message_to_ordereddict
        from std_msgs.msg import Bool, String, UInt64

        qos = state_latched_qos()
        entities = self.result.get('entities', 'all')
        if entities != 'target':
            monitor.node.create_subscription(
                Bool, '/agc/map/valid', lambda msg: self.record_seq('map', {'valid': msg.data}), qos)
            monitor.node.create_subscription(
                UInt64, '/agc/map/update_seq',
                lambda msg: self.record_seq('map', {'update_seq': int(msg.data)}), qos)
            monitor.node.create_subscription(
                String, '/agc/map/version_hash',
                lambda msg: self.record_seq('map', {'version_hash': msg.data}), qos)
        if entities == 'all':
            for key, topic in DIAGNOSTICS.items():
                if key == 'safety':
                    monitor.node.create_subscription(
                        GroundSafetyStatus, topic,
                        lambda msg: self.record_diagnostics('safety', message_to_ordereddict(msg))
                        if msg.schema_version == GroundSafetyStatus.VERSION else None,
                        qos)
                else:
                    monitor.node.create_subscription(
                        String, topic, lambda msg, name=key: self.record_json(name, msg.data), qos)
        # 零反序列化 raw=True 订阅重点 DDS 话题，实时统计 MB/s 与 Hz（不阻塞主链）。
        try:
            self.dds_meter.attach(monitor.node)
        except Exception:  # noqa: BLE001
            pass
        self.proc_snapshot = self.proc_profiler.sample()
        self.last_proc_sample = time.monotonic()

    def record(self, name, values):
        self.samples[name] = (time.monotonic(), values)

    def record_seq(self, name, values):
        """地图子话题是**各自独立**的话题：逐项并入，不互相覆盖最近一帧。"""
        current = self.samples.get(name, (None, {}))[1]
        self.samples[name] = (time.monotonic(), dict(current, **values))

    def record_json(self, name, raw):
        try:
            data = json.loads(raw)
        except ValueError:
            return
        if isinstance(data, dict):
            self.record_diagnostics(name, data)

    def record_diagnostics(self, name, data):
        # 全部字段照转（嵌套块 §params / §d_min_cell 之类转成可读文本），
        # 主/全的取舍交给前端 `MODULE_PRIMARY`。
        fields = {}
        for key, value in data.items():
            if key.startswith('_') or key in ('header', 'schema_version') or len(fields) >= MAX_FIELDS:
                continue
            if isinstance(value, (str, bool)) or value is None:
                fields[key] = value
            elif isinstance(value, (int, float)):
                if isinstance(value, float) and not math.isfinite(value):
                    continue
                fields[key] = value
            elif isinstance(value, list) and all(
                    isinstance(v, (int, float, str)) for v in value):
                fields[key] = '[' + ', '.join(str(v) for v in value) + ']'
            elif isinstance(value, dict):
                fields[key] = ' · '.join('%s=%s' % (k, v) for k, v in value.items())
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
        sim_now = getattr(monitor, 'sim', None)
        if sim_now is not None:
            self.rtf_tracker.update(sim_now, now)
        if now - self.last_proc_sample >= PERF_SAMPLE_PERIOD_S:
            self.proc_snapshot = self.proc_profiler.sample()
            self.last_proc_sample = now
        if self.ogre_snap is not None and _gre is not None and (now - self.last_ogre_probe >= 2.0):
            ev = _gre.probe(self.ogre_snap)
            renderer = ev.get('renderer')
            self.renderer_info = {
                'status': ev.get('status'),
                'renderer': renderer,
                'is_software': perf_profile.is_software_renderer(renderer),
            }
            self.last_ogre_probe = now
        self.publish()

    def perf_payload(self):
        return {
            'clock': self.rtf_tracker.snapshot(),
            'processes': self.proc_snapshot,
            'dds': self.dds_meter.snapshot(),
            'renderer': self.renderer_info,
        }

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
            'perf': self.perf_payload(),
        }
        common.write_json(self.path, doc)
