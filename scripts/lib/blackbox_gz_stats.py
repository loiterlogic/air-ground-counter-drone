"""Best-effort 2 Hz Gazebo Transport statistics, independent of ROS/DDS and MCAP."""
from __future__ import annotations

import csv
import math
from pathlib import Path
import shutil
import tempfile
import threading
import time
from typing import Any, Mapping

TOPIC = '/world/agc_world/stats'
FIELDS = ('sim_time_s', 'real_time_s', 'rtf', 'paused', 'iterations')
CSV_NAME = 'gz_stats.csv'


def _world_stats_row(msg) -> dict[str, Any]:
    def seconds(stamp):
        if stamp.sec < 0 or not 0 <= stamp.nsec < 1_000_000_000:
            raise ValueError('invalid WorldStatistics time')
        return stamp.sec + stamp.nsec * 1e-9

    if not all(msg.HasField(name) for name in ('sim_time', 'real_time')):
        raise ValueError('WorldStatistics timestamp missing')
    rtf = msg.real_time_factor
    if not math.isfinite(rtf) or rtf < 0:
        raise ValueError('invalid WorldStatistics RTF')
    return dict(zip(FIELDS, (seconds(msg.sim_time), seconds(msg.real_time), rtf, msg.paused, msg.iterations)))


class GazeboStatsRecorder:
    """One in-process Transport subscription; stage only the CSV needed for export."""

    def __init__(self, env: Mapping[str, str]):
        self.env = env
        self.node = None
        self.staging: tempfile.TemporaryDirectory | None = None
        self.samples = 0
        self.error: str | None = None
        self._lock = threading.Lock()
        self._stream = None
        self._table = None
        self._next_sample = 0.0

    def start(self) -> None:
        try:
            from gz.msgs10.world_stats_pb2 import WorldStatistics
            from gz.transport13 import Node, NodeOptions, SubscribeOptions

            options = NodeOptions()
            if self.env.get('GZ_PARTITION'):
                options.partition = self.env['GZ_PARTITION']
            subscription = SubscribeOptions()
            subscription.msgs_per_sec = 2
            self.staging = tempfile.TemporaryDirectory(prefix='agc-gz-stats-')
            self._stream = (Path(self.staging.name) / CSV_NAME).open('w', encoding='utf-8', newline='')
            self._table = csv.DictWriter(self._stream, fieldnames=FIELDS)
            self._table.writeheader()
            self.node = Node(options)
            if not self.node.subscribe(WorldStatistics, TOPIC, self._sample, subscription):
                raise RuntimeError(f'Gazebo Transport rejected subscription to {TOPIC}')
        except (ImportError, OSError, RuntimeError, ValueError) as exc:
            self.error = str(exc)
            self.stop()

    def _sample(self, msg) -> None:
        with self._lock:
            now = time.monotonic()
            if self._table is None or now < self._next_sample:
                return
            try:
                row = _world_stats_row(msg)
            except ValueError:
                return
            try:
                self._table.writerow(row)
                self.samples += 1
                self._next_sample = now + 0.5
            except OSError as exc:
                self.error = str(exc)
                self._table = None

    def stop(self) -> None:
        with self._lock:
            self._table = None
            if self._stream is not None:
                try:
                    self._stream.close()
                except OSError as exc:
                    self.error = str(exc)
                finally:
                    self._stream = None
        if self.node is not None:
            try:
                self.node.unsubscribe(TOPIC)
            except (RuntimeError, OSError) as exc:
                self.error = self.error or str(exc)
            finally:
                self.node = None

    def export(self, metrics_dir: Path | None) -> dict[str, Any]:
        self.stop()
        report: dict[str, Any] = {'status': 'unavailable', 'available': False, 'topic': TOPIC,
                                  'max_wall_hz': 2, 'sample_count': self.samples}
        try:
            if self.samples and self.staging and metrics_dir is not None:
                metrics_dir.mkdir(parents=True, exist_ok=True)
                target = metrics_dir / CSV_NAME
                shutil.copy2(Path(self.staging.name) / CSV_NAME, target)
                report.update(csv_path=str(target), available=True, status='partial' if self.error else 'available')
            else:
                report['reason'] = self.error or ('no metrics directory' if self.samples else 'no WorldStatistics samples')
        except OSError as exc:
            report['reason'] = str(exc)
        finally:
            if self.staging is not None:
                try:
                    self.staging.cleanup()
                except OSError as exc:
                    report['cleanup_error'] = str(exc)
                self.staging = None
        if self.error:
            report['reason'] = self.error
        return report


def relocate_gz_stats(report: Mapping[str, Any], metrics_dir: Path) -> dict[str, Any]:
    """Publish an isolated per-recorder archive in the actual run's metrics directory."""
    result = dict(report)
    if not report.get('available'):
        return result
    try:
        metrics_dir.mkdir(parents=True, exist_ok=True)
        src, dst = Path(report['csv_path']), metrics_dir / CSV_NAME
        if src.resolve() != dst.resolve():
            shutil.copy2(src, dst)
        result['csv_path'] = str(dst)
    except (OSError, KeyError, TypeError) as exc:
        result.update(available=False, status='unavailable', reason=str(exc))
    return result
