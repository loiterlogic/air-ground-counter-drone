"""全仓统一 Python QoS 策略契约与中间件错配/活性监控（与 C++ `agc_control/qos_profiles.hpp` 1:1 对称）。

四档核心 Profile + 两档 PX4 uXRCE-DDS 桥接适配：
- `sensor_stream_qos`: BEST_EFFORT + VOLATILE + KEEP_LAST(1)（高频传感器流、Odom、探针）
- `control_cmd_qos`: RELIABLE + VOLATILE + KEEP_LAST(1) + 可选 Deadline（控制指令、实时参考）
- `state_latched_qos`: RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)（地图、任务状态、就绪标志）
- `event_reliable_qos`: RELIABLE + VOLATILE + KEEP_LAST(10)（离散事件、告警）
- `px4_out_qos`: BEST_EFFORT + TRANSIENT_LOCAL + KEEP_LAST(1)（PX4 uXRCE `/fmu/out/*`）
- `px4_in_qos`: RELIABLE + VOLATILE + KEEP_LAST(1)（PX4 uXRCE `/fmu/in/*`）
"""

from __future__ import annotations

from dataclasses import dataclass
import threading
from typing import Callable, Optional


# ============================================================================
# 1. 纯核：QoS 语义规格与 OMG DDS RxO 兼容性判据（零 ROS 运行时依赖）
# ============================================================================

@dataclass(frozen=True)
class QosSpec:
    depth: int = 1
    reliability: str = 'RELIABLE'      # 'BEST_EFFORT' | 'RELIABLE'
    durability: str = 'VOLATILE'       # 'VOLATILE' | 'TRANSIENT_LOCAL'
    deadline_ms: int = 0               # 0 = infinite
    liveliness: str = 'AUTOMATIC'      # 'AUTOMATIC' | 'MANUAL_BY_TOPIC'
    liveliness_lease_ms: int = 0       # 0 = infinite


@dataclass(frozen=True)
class QosCompatibilityResult:
    compatible: bool
    incompatible_policies: tuple[str, ...]

    @property
    def summary(self) -> str:
        return 'COMPATIBLE' if self.compatible else ','.join(self.incompatible_policies)


def check_qos_compatibility(offered: QosSpec, requested: QosSpec) -> QosCompatibilityResult:
    """OMG DDS Request-vs-Offered（RxO）兼容性核查：Offered 必须不弱于 Requested。"""
    bad: list[str] = []
    if offered.reliability == 'BEST_EFFORT' and requested.reliability == 'RELIABLE':
        bad.append('RELIABILITY')
    if offered.durability == 'VOLATILE' and requested.durability == 'TRANSIENT_LOCAL':
        bad.append('DURABILITY')
    if requested.deadline_ms > 0 and (
        offered.deadline_ms <= 0 or offered.deadline_ms > requested.deadline_ms
    ):
        bad.append('DEADLINE')
    if offered.liveliness == 'AUTOMATIC' and requested.liveliness == 'MANUAL_BY_TOPIC':
        bad.append('LIVELINESS')
    elif requested.liveliness_lease_ms > 0 and (
        offered.liveliness_lease_ms <= 0
        or offered.liveliness_lease_ms > requested.liveliness_lease_ms
    ):
        bad.append('LIVELINESS')
    return QosCompatibilityResult(compatible=(not bad), incompatible_policies=tuple(bad))


def sensor_stream_spec(depth: int = 1) -> QosSpec:
    return QosSpec(depth=max(1, int(depth)), reliability='BEST_EFFORT', durability='VOLATILE')


def control_cmd_spec(deadline_ms: int = 0) -> QosSpec:
    return QosSpec(
        depth=1, reliability='RELIABLE', durability='VOLATILE',
        deadline_ms=max(0, int(deadline_ms)),
    )


def state_latched_spec(depth: int = 1) -> QosSpec:
    return QosSpec(depth=max(1, int(depth)), reliability='RELIABLE', durability='TRANSIENT_LOCAL')


def event_reliable_spec(depth: int = 10) -> QosSpec:
    return QosSpec(depth=max(1, int(depth)), reliability='RELIABLE', durability='VOLATILE')


def px4_out_spec(depth: int = 1) -> QosSpec:
    return QosSpec(
        depth=max(1, int(depth)), reliability='BEST_EFFORT', durability='TRANSIENT_LOCAL',
    )


def px4_in_spec() -> QosSpec:
    return control_cmd_spec(0)


# ============================================================================
# 2. rclpy QoSProfile 构造器（与 C++ agc_control/qos_profiles.hpp 语义一致）
# ============================================================================

def _import_rclpy_qos():
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        LivelinessPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    return QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, LivelinessPolicy


def with_deadline(profile, deadline_ms: int):
    if deadline_ms > 0:
        from rclpy.duration import Duration
        profile.deadline = Duration(nanoseconds=int(deadline_ms) * 1_000_000)
    return profile


def with_liveliness(profile, policy, lease_ms: int):
    profile.liveliness = policy
    if lease_ms > 0:
        from rclpy.duration import Duration
        profile.liveliness_lease_duration = Duration(nanoseconds=int(lease_ms) * 1_000_000)
    return profile


def sensor_stream_qos(depth: int = 1):
    """BEST_EFFORT + VOLATILE + KEEP_LAST(1)：高频传感器流、Odom、时钟、就绪探针。"""
    QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, _ = _import_rclpy_qos()
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(depth)),
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def control_cmd_qos(deadline_ms: int = 0):
    """RELIABLE + VOLATILE + KEEP_LAST(1) + 可选 Deadline：控制指令与最新值参考。"""
    QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, _ = _import_rclpy_qos()
    profile = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    return with_deadline(profile, deadline_ms)


def state_latched_qos(depth: int = 1):
    """RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)：地图、任务状态、就绪标志、静态配置。"""
    QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, _ = _import_rclpy_qos()
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(depth)),
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


def event_reliable_qos(depth: int = 10):
    """RELIABLE + VOLATILE + KEEP_LAST(10)：离散事件、捕获/复位通知、诊断告警。"""
    QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, _ = _import_rclpy_qos()
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(depth)),
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def px4_out_qos(depth: int = 1):
    """PX4 uXRCE-DDS `/fmu/out/*` 显式适配：BEST_EFFORT + TRANSIENT_LOCAL + KEEP_LAST(1)。"""
    QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, _ = _import_rclpy_qos()
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(depth)),
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


def px4_in_qos():
    """PX4 uXRCE-DDS `/fmu/in/*` 显式适配：RELIABLE + VOLATILE + KEEP_LAST(1)。"""
    return control_cmd_qos()


# ============================================================================
# 3. 中间件级 QoS 错配与活性监控器（QosEventMonitor）
# ============================================================================

_POLICY_KIND_NAMES = {
    1 << 0: 'INVALID',
    1 << 1: 'DURABILITY',
    1 << 2: 'DEADLINE',
    1 << 3: 'LIVELINESS',
    1 << 4: 'RELIABILITY',
    1 << 5: 'HISTORY',
    1 << 6: 'LIFESPAN',
    1 << 7: 'DEPTH',
    1 << 8: 'LIVELINESS_LEASE_DURATION',
    1 << 9: 'AVOID_ROS_NAMESPACE_CONVENTIONS',
}


def qos_policy_name(policy_kind: int) -> str:
    return _POLICY_KIND_NAMES.get(int(policy_kind), f'UNKNOWN({policy_kind})')


@dataclass(frozen=True)
class QosAnomalyEvent:
    kind: str               # 'INCOMPATIBLE_QOS' | 'INCOMPATIBLE_TYPE' | 'DEADLINE_MISSED' | 'LIVELINESS_LOST'
    is_publisher: bool
    topic: str
    policy_name: str
    total_count: int
    count_change: int


class QosEventMonitor:
    """Python 节点级中间件事件监控器：挂载 incompatible_qos / incompatible_type / deadline / liveliness。"""

    def __init__(self, node_or_logger=None, on_anomaly: Optional[Callable[[QosAnomalyEvent], None]] = None):
        self._logger = (
            node_or_logger.get_logger()
            if hasattr(node_or_logger, 'get_logger')
            else node_or_logger
        )
        self._on_anomaly = on_anomaly
        self._lock = threading.Lock()
        self._incompatible_qos = 0
        self._incompatible_type = 0
        self._deadline_missed = 0
        self._liveliness_lost = 0
        self._recent: list[QosAnomalyEvent] = []

    @property
    def incompatible_qos_count(self) -> int:
        with self._lock:
            return self._incompatible_qos

    @property
    def incompatible_type_count(self) -> int:
        with self._lock:
            return self._incompatible_type

    @property
    def deadline_missed_count(self) -> int:
        with self._lock:
            return self._deadline_missed

    @property
    def liveliness_lost_count(self) -> int:
        with self._lock:
            return self._liveliness_lost

    @property
    def has_blocking_anomaly(self) -> bool:
        with self._lock:
            return (self._incompatible_qos + self._incompatible_type) > 0

    def recent_anomalies(self) -> list[QosAnomalyEvent]:
        with self._lock:
            return list(self._recent)

    def _log_error(self, msg: str) -> None:
        if self._logger is not None and hasattr(self._logger, 'error'):
            self._logger.error(msg)

    def _log_warn(self, msg: str) -> None:
        if self._logger is not None and hasattr(self._logger, 'warning'):
            self._logger.warning(msg)
        elif self._logger is not None and hasattr(self._logger, 'warn'):
            self._logger.warn(msg)

    def _record(self, event: QosAnomalyEvent) -> None:
        cb = None
        with self._lock:
            if event.kind == 'INCOMPATIBLE_QOS':
                self._incompatible_qos += 1
            elif event.kind == 'INCOMPATIBLE_TYPE':
                self._incompatible_type += 1
            elif event.kind == 'DEADLINE_MISSED':
                self._deadline_missed += 1
            elif event.kind == 'LIVELINESS_LOST':
                self._liveliness_lost += 1
            if len(self._recent) < 64:
                self._recent.append(event)
            cb = self._on_anomaly
        if cb is not None:
            cb(event)

    def pub_callbacks(
        self,
        topic: str,
        *,
        on_deadline: Optional[Callable] = None,
        on_liveliness_lost: Optional[Callable] = None,
    ):
        from rclpy.event_handler import PublisherEventCallbacks

        def _incompat_qos(info):
            policy = qos_policy_name(getattr(info, 'last_policy_kind', 0))
            ev = QosAnomalyEvent(
                kind='INCOMPATIBLE_QOS', is_publisher=True, topic=topic,
                policy_name=policy,
                total_count=int(getattr(info, 'total_count', 0)),
                count_change=int(getattr(info, 'total_count_change', 0)),
            )
            self._record(ev)
            self._log_error(
                f"[QOS_INCOMPATIBLE] pub topic='{topic}' policy={policy} "
                f"total={ev.total_count} delta={ev.count_change}"
            )

        def _incompat_type(info):
            ev = QosAnomalyEvent(
                kind='INCOMPATIBLE_TYPE', is_publisher=True, topic=topic,
                policy_name='TYPE',
                total_count=int(getattr(info, 'total_count', 0)),
                count_change=int(getattr(info, 'total_count_change', 0)),
            )
            self._record(ev)
            self._log_error(
                f"[TYPE_INCOMPATIBLE] pub topic='{topic}' "
                f"total={ev.total_count} delta={ev.count_change}"
            )

        kwargs = {
            'incompatible_qos': _incompat_qos,
            'incompatible_type': _incompat_type,
        }
        if on_deadline is not None:
            def _deadline(info):
                ev = QosAnomalyEvent(
                    kind='DEADLINE_MISSED', is_publisher=True, topic=topic,
                    policy_name='DEADLINE',
                    total_count=int(getattr(info, 'total_count', 0)),
                    count_change=int(getattr(info, 'total_count_change', 0)),
                )
                self._record(ev)
                self._log_warn(
                    f"[QOS_DEADLINE_MISSED] pub topic='{topic}' "
                    f"total={ev.total_count} delta={ev.count_change}"
                )
                on_deadline(info)
            kwargs['deadline'] = _deadline

        if on_liveliness_lost is not None:
            def _liveliness(info):
                ev = QosAnomalyEvent(
                    kind='LIVELINESS_LOST', is_publisher=True, topic=topic,
                    policy_name='LIVELINESS',
                    total_count=int(getattr(info, 'total_count', 0)),
                    count_change=int(getattr(info, 'total_count_change', 0)),
                )
                self._record(ev)
                self._log_warn(
                    f"[QOS_LIVELINESS_LOST] pub topic='{topic}' "
                    f"total={ev.total_count} delta={ev.count_change}"
                )
                on_liveliness_lost(info)
            kwargs['liveliness'] = _liveliness

        return PublisherEventCallbacks(**kwargs)

    def sub_callbacks(
        self,
        topic: str,
        *,
        on_deadline: Optional[Callable] = None,
        on_upstream_lost: Optional[Callable[[], None]] = None,
        on_upstream_restored: Optional[Callable[[], None]] = None,
    ):
        from rclpy.event_handler import SubscriptionEventCallbacks

        def _incompat_qos(info):
            policy = qos_policy_name(getattr(info, 'last_policy_kind', 0))
            ev = QosAnomalyEvent(
                kind='INCOMPATIBLE_QOS', is_publisher=False, topic=topic,
                policy_name=policy,
                total_count=int(getattr(info, 'total_count', 0)),
                count_change=int(getattr(info, 'total_count_change', 0)),
            )
            self._record(ev)
            self._log_error(
                f"[QOS_INCOMPATIBLE] sub topic='{topic}' policy={policy} "
                f"total={ev.total_count} delta={ev.count_change}"
            )

        def _incompat_type(info):
            ev = QosAnomalyEvent(
                kind='INCOMPATIBLE_TYPE', is_publisher=False, topic=topic,
                policy_name='TYPE',
                total_count=int(getattr(info, 'total_count', 0)),
                count_change=int(getattr(info, 'total_count_change', 0)),
            )
            self._record(ev)
            self._log_error(
                f"[TYPE_INCOMPATIBLE] sub topic='{topic}' "
                f"total={ev.total_count} delta={ev.count_change}"
            )

        kwargs = {
            'incompatible_qos': _incompat_qos,
            'incompatible_type': _incompat_type,
        }
        if on_deadline is not None:
            def _deadline(info):
                ev = QosAnomalyEvent(
                    kind='DEADLINE_MISSED', is_publisher=False, topic=topic,
                    policy_name='DEADLINE',
                    total_count=int(getattr(info, 'total_count', 0)),
                    count_change=int(getattr(info, 'total_count_change', 0)),
                )
                self._record(ev)
                self._log_warn(
                    f"[QOS_DEADLINE_MISSED] sub topic='{topic}' "
                    f"total={ev.total_count} delta={ev.count_change}"
                )
                on_deadline(info)
            kwargs['deadline'] = _deadline

        if on_upstream_lost is not None or on_upstream_restored is not None:
            had_upstream = {'val': False}

            def _liveliness(info):
                alive = int(getattr(info, 'alive_count', 0))
                delta = int(getattr(info, 'alive_count_change', 0))
                if alive > 0:
                    prev = had_upstream['val']
                    had_upstream['val'] = True
                    if not prev and on_upstream_restored is not None:
                        on_upstream_restored()
                elif alive == 0 and delta < 0:
                    ev = QosAnomalyEvent(
                        kind='LIVELINESS_LOST', is_publisher=False, topic=topic,
                        policy_name='LIVELINESS',
                        total_count=int(getattr(info, 'not_alive_count', 0)),
                        count_change=int(getattr(info, 'not_alive_count_change', 0)),
                    )
                    self._record(ev)
                    self._log_warn(
                        f"[QOS_LIVELINESS_LOST] sub topic='{topic}' alive={alive}"
                    )
                    if had_upstream['val']:
                        had_upstream['val'] = False
                        if on_upstream_lost is not None:
                            on_upstream_lost()

            def _matched(info):
                cur = int(getattr(info, 'current_count', 0))
                delta = int(getattr(info, 'current_count_change', 0))
                if cur > 0:
                    prev = had_upstream['val']
                    had_upstream['val'] = True
                    if not prev and on_upstream_restored is not None:
                        on_upstream_restored()
                elif cur == 0 and delta < 0:
                    ev = QosAnomalyEvent(
                        kind='LIVELINESS_LOST', is_publisher=False, topic=topic,
                        policy_name='MATCHED',
                        total_count=int(getattr(info, 'total_count', 0)),
                        count_change=delta,
                    )
                    self._record(ev)
                    self._log_warn(
                        f"[QOS_UPSTREAM_DISCONNECTED] sub topic='{topic}' matched={cur}"
                    )
                    if had_upstream['val']:
                        had_upstream['val'] = False
                        if on_upstream_lost is not None:
                            on_upstream_lost()

            kwargs['liveliness'] = _liveliness
            kwargs['matched'] = _matched

        return SubscriptionEventCallbacks(**kwargs)
