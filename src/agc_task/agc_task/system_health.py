"""Interpret health signals from the components that already own the response."""

from agc_msgs.msg import AgcTaskState, AirControlPermit, GroundSafetyStatus, MapSourceStatus
from diagnostic_msgs.msg import DiagnosticStatus


def map_health(msg):
    mode = {
        MapSourceStatus.FULL: (DiagnosticStatus.OK, 'full'),
        MapSourceStatus.LIDAR_ONLY: (DiagnosticStatus.WARN, 'lidar_only'),
        MapSourceStatus.CAM_ONLY: (DiagnosticStatus.WARN, 'camera_only'),
    }
    return mode.get(msg.mode, (DiagnosticStatus.ERROR, 'no_usable_source'))


def ground_health(msg):
    if msg.schema_version != GroundSafetyStatus.VERSION:
        return DiagnosticStatus.ERROR, 'unsupported_schema_version'
    if msg.code in (GroundSafetyStatus.BODY_INVALID, GroundSafetyStatus.MAP_MISSING,
                    GroundSafetyStatus.MAP_STALE, GroundSafetyStatus.MAP_INVALID,
                    GroundSafetyStatus.CLOCK_ANOMALY, GroundSafetyStatus.PARAM_INVALID,
                    GroundSafetyStatus.BUDGET_EXCEEDED, GroundSafetyStatus.STOP_EMERGENCY,
                    GroundSafetyStatus.STOP_COLLISION):
        return DiagnosticStatus.ERROR, f'{msg.state}: {msg.reason}'
    if (msg.cam_degraded or msg.lidar_stale or msg.code == GroundSafetyStatus.SLOW
            or (msg.code == GroundSafetyStatus.NO_COMMAND and msg.cmd_age_s > 0)):
        return DiagnosticStatus.WARN, f'{msg.state}: {msg.reason}'
    return DiagnosticStatus.OK, msg.state


def air_health(msg):
    if msg.schema_version != AirControlPermit.VERSION:
        return DiagnosticStatus.ERROR, 'unsupported_schema_version'
    if msg.conflict or msg.writers > 1:
        return DiagnosticStatus.ERROR, 'setpoint_writer_conflict'
    return DiagnosticStatus.OK, 'tracking' if msg.allowed else 'hold'


def task_health(msg):
    if msg.state in (AgcTaskState.INFRA_FAILURE, AgcTaskState.MISSION_FAILED, AgcTaskState.ABORTED):
        return DiagnosticStatus.ERROR, f'{msg.state_name}: {msg.reason_code}'
    return DiagnosticStatus.OK, msg.state_name


def stream_health(stamp, now, max_age, publishers, assessment):
    if stamp is None:
        return DiagnosticStatus.STALE, 'waiting_for_sample'
    if not publishers:
        return DiagnosticStatus.STALE, 'publisher_disconnected'
    if not 0 <= now - stamp <= max_age:
        return DiagnosticStatus.STALE, 'sample_outside_freshness_window'
    return assessment
