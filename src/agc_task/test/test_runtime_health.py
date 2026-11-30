from agc_msgs.msg import AirControlPermit, GroundSafetyStatus, MapSourceStatus
from diagnostic_msgs.msg import DiagnosticStatus as Level

from agc_task.system_health import air_health, ground_health, map_health, stream_health


def test_degradation_reports_existing_ground_decision():
    assert map_health(MapSourceStatus(mode=MapSourceStatus.LIDAR_ONLY)) == (Level.WARN, 'lidar_only')
    assert map_health(MapSourceStatus(mode=MapSourceStatus.INVALID))[0] == Level.ERROR
    budget = GroundSafetyStatus(schema_version=GroundSafetyStatus.VERSION,
                                code=GroundSafetyStatus.BUDGET_EXCEEDED,
                                state='BUDGET_EXCEEDED', reason='overrun')
    assert ground_health(budget) == (Level.ERROR, 'BUDGET_EXCEEDED: overrun')
    assert ground_health(GroundSafetyStatus(schema_version=GroundSafetyStatus.VERSION,
                                            code=GroundSafetyStatus.PASS))[0] == Level.OK
    assert air_health(AirControlPermit(schema_version=AirControlPermit.VERSION,
                                      allowed=False)) == (Level.OK, 'hold')
    assert air_health(AirControlPermit(schema_version=AirControlPermit.VERSION,
                                      writers=2, allowed=True))[0] == Level.ERROR


def test_unknown_message_versions_are_not_interpreted_as_health():
    assert ground_health(GroundSafetyStatus()) == (Level.ERROR, 'unsupported_schema_version')
    assert air_health(AirControlPermit()) == (Level.ERROR, 'unsupported_schema_version')


def test_sim_time_freeze_rewind_and_stream_disconnect():
    healthy = (Level.OK, 'receiving')
    assert stream_health(None, 100, 20, 1, None) == (Level.STALE, 'waiting_for_sample')
    assert stream_health(90, 100, 20, 1, healthy) == healthy
    assert stream_health(90, 100, 20, 0, healthy) == (Level.STALE, 'publisher_disconnected')
    for now in (89, 111):
        assert stream_health(90, now, 20, 1, healthy)[0] == Level.STALE
