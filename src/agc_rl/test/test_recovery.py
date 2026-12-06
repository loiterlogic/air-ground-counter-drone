"""卡死检测 + 恢复 FSM 单测（纯逻辑，不启 ROS；见 ADR-0054）。

覆盖进展窗口/噪声/暂停、状态转换、动作预算、失败锁存与安全层归因。
"""

import pytest

from agc_rl import recovery as rc


def _params(**kw):
    return rc.RecoveryParams(**kw)


def _inp(now, x=0.0, y=0.0, yaw=0.0, **kw):
    base = dict(
        now_s=now, authorized=True, inputs_trusted=True, at_goal=False,
        path_end=False, cmd_v=0.5, cmd_w=0.0, odom_xy=(x, y), odom_yaw=yaw,
        body_speed_mps=0.5, safety_state='PASS', heading_err=0.0, path_id='a',
        episode_changed=False)
    base.update(kw)
    return rc.RecoveryInput(**base)


def _feed(fsm, ticks, dt=0.2):
    """按 dt 推 n 拍（位置不变）；返回最后一拍。"""
    d = None
    for i in range(ticks):
        d = fsm.step(_inp(i * dt))
    return d


# --------------------------------------------------------------- 基础：进展与噪声
def test_no_stuck_while_progressing():
    fsm = rc.RecoveryFsm(_params())
    d = None
    for i in range(40):                        # 8 s，持续 0.2 m/拍 → 8 m
        d = fsm.step(_inp(i * 0.2, x=0.2 * i))
    assert d.state == rc.NORMAL and not d.latched
    assert d.events_total == 0


def test_low_speed_progress_is_not_stuck():
    """0.03 m/s 低于门槛但确实在动；窗口 4 s 内累计 0.12 m > 0.10 m → 不判卡死。"""
    fsm = rc.RecoveryFsm(_params())
    d = None
    for i in range(60):                        # 12 s
        d = fsm.step(_inp(i * 0.2, x=0.03 * (i * 0.2)))
    assert d.state == rc.NORMAL and d.events_total == 0


def test_stationary_odom_noise_is_not_progress():
    """静止噪声 ±1 cm 不得攒成"进展"，否则卡死永远检测不到。"""
    fsm = rc.RecoveryFsm(_params(window_s=1.0))
    d = None
    for i in range(30):
        x = 0.01 if i % 2 == 0 else -0.01
        d = fsm.step(_inp(i * 0.2, x=x))
    assert d.state in (rc.SUSPECTED, rc.RECOVER_REPLAN, rc.FAILED_STOP)
    assert d.events_total == 1


def test_path_version_change_does_not_reset_progress_window():
    """不断换路径不得清掉跨版本的真实位移窗口（ADR-0054 (b)）。"""
    fsm = rc.RecoveryFsm(_params())
    d = None
    for i in range(30):
        d = fsm.step(_inp(i * 0.2, x=0.05 * i, path_id='p%d' % i))
    assert d.state == rc.NORMAL
    assert d.events_total == 0


# --------------------------------------------------------------- 状态转换
def test_stall_enters_suspected_then_requests_one_replan():
    fsm = rc.RecoveryFsm(_params(window_s=2.0))
    d = _feed(fsm, 11)                         # 2.0 s 到点
    assert d.state == rc.SUSPECTED and d.action == rc.ACTION_STOP
    assert d.classification == rc.CLS_NO_PROGRESS
    d = fsm.step(_inp(2.2))
    assert d.state == rc.RECOVER_REPLAN
    assert d.action == rc.ACTION_REPLAN and d.replan_request
    assert d.attempts == 1 and d.replan_requests == 1
    d = fsm.step(_inp(2.4))
    assert d.state == rc.RECOVER_REPLAN and d.action == rc.ACTION_STOP
    assert not d.replan_request and d.replan_requests == 1


def test_new_path_then_progress_recovers():
    fsm = rc.RecoveryFsm(_params(window_s=2.0, replan_wait_s=2.0, verify_s=2.0))
    _feed(fsm, 11)
    d = fsm.step(_inp(2.2))                    # 重算请求
    assert d.replan_request
    d = fsm.step(_inp(2.4, path_id='b'))       # 新版本路径到达
    assert d.state == rc.VERIFY and d.action == rc.ACTION_TRACK
    d = fsm.step(_inp(2.6, x=0.2, path_id='b'))   # 实际推进 0.2 m
    assert d.state == rc.COOLDOWN and d.classification == rc.CLS_RECOVERED
    assert d.events_recovered == 1 and not d.latched


def test_replan_timeout_without_new_path_fails_stop():
    fsm = rc.RecoveryFsm(_params(window_s=2.0, replan_wait_s=1.0, align_enabled=False))
    _feed(fsm, 11)
    fsm.step(_inp(2.2))
    d = fsm.step(_inp(3.2))                    # 等待期满、无新路径、对准关闭
    assert d.state == rc.FAILED_STOP and d.latched
    assert d.action == rc.ACTION_STOP
    assert d.classification == rc.CLS_BUDGET_EXHAUSTED


def test_failed_stop_is_latched_until_authorization_or_episode_change():
    fsm = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=0.5))
    _feed(fsm, 6)
    d = fsm.step(_inp(1.4))                    # 请求重算
    assert d.replan_request
    d = None
    for i in range(20):                        # 继续给非零命令 + 授权，仍是锁存
        d = fsm.step(_inp(2.0 + i * 0.2))
        assert d.state == rc.FAILED_STOP and d.action == rc.ACTION_STOP
    assert d.latched and d.events_failed == 1
    d = fsm.step(_inp(5.6, episode_changed=True))
    assert d.state == rc.NORMAL and not d.latched and d.action == rc.ACTION_STOP
    d = fsm.step(_inp(5.8))
    assert d.state == rc.NORMAL


def test_authorization_loss_clears_failed_latch():
    fsm = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=0.5))
    _feed(fsm, 6)
    fsm.step(_inp(1.4))
    d = fsm.step(_inp(1.9))
    assert d.state == rc.FAILED_STOP
    d = fsm.step(_inp(1.8, authorized=False))
    assert d.state == rc.NORMAL and not d.latched
    assert d.classification == rc.CLS_INPUT_INVALID


def test_input_invalid_does_not_advance_or_fake_progress():
    fsm = rc.RecoveryFsm(_params(window_s=1.0))
    d = None
    for i in range(20):
        d = fsm.step(_inp(i * 0.2, inputs_trusted=False))
    assert d.state == rc.NORMAL and d.classification == rc.CLS_INPUT_INVALID
    assert d.action == rc.ACTION_STOP and d.events_total == 0


def test_missing_clock_stops_without_advancing():
    fsm = rc.RecoveryFsm(_params(window_s=1.0))
    d = fsm.step(_inp(None))
    assert d.action == rc.ACTION_STOP and d.state == rc.NORMAL
    assert d.reason == 'no_clock'


def test_at_goal_is_normal_stop_not_stuck():
    fsm = rc.RecoveryFsm(_params(window_s=1.0))
    d = None
    for i in range(20):
        d = fsm.step(_inp(i * 0.2, cmd_v=1.0, at_goal=True))
    assert d.state == rc.NORMAL and d.classification == rc.CLS_AT_GOAL
    assert d.action == rc.ACTION_STOP and d.events_total == 0


def test_idle_policy_command_is_not_stuck():
    fsm = rc.RecoveryFsm(_params(window_s=1.0))
    d = None
    for i in range(20):
        d = fsm.step(_inp(i * 0.2, cmd_v=0.0, cmd_w=0.0))
    assert d.state == rc.NORMAL and d.classification == rc.CLS_IDLE
    assert d.action == rc.ACTION_TRACK and d.events_total == 0


# --------------------------------------------------------------- 部分路径末端
def test_path_end_requests_bounded_replan_but_never_latches():
    fsm = rc.RecoveryFsm(_params(path_end_replan_s=1.0, max_attempts=2))
    d = fsm.step(_inp(0.0, path_end=True, cmd_v=0.0))
    assert d.state == rc.NORMAL and d.action == rc.ACTION_STOP
    assert d.classification == rc.CLS_PATH_END
    d = fsm.step(_inp(1.1, path_end=True, cmd_v=0.0))
    assert d.action == rc.ACTION_REPLAN and d.replan_request and d.replan_requests == 1
    d = fsm.step(_inp(3.0, path_end=True, cmd_v=0.0))
    assert d.action == rc.ACTION_REPLAN and d.replan_requests == 2
    d = None
    for i in range(30):
        d = fsm.step(_inp(5.0 + i * 0.2, path_end=True, cmd_v=0.0))
        assert d.action == rc.ACTION_STOP
    assert d.replan_requests == 2 and d.state == rc.NORMAL and not d.latched


# --------------------------------------------------------------- 安全层拦停
def test_safety_stop_is_classified_and_never_starts_alignment():
    fsm = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=0.5, align_enabled=True))
    d = None
    for i in range(7):
        d = fsm.step(_inp(i * 0.2, cmd_v=0.8, safety_state='STOP_COLLISION',
                          body_speed_mps=0.0))
    assert d.classification == rc.CLS_SAFETY_STOP
    fsm.step(_inp(1.2, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))
    d = fsm.step(_inp(2.0, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))
    assert d.state == rc.FAILED_STOP and d.classification == rc.CLS_BUDGET_EXHAUSTED


@pytest.mark.parametrize('safety_state', ['STOP_COLLISION', 'PASS', None])
def test_observe_recovery_ignores_safety_state_through_bounded_alignment(safety_state):
    p = _params(window_s=1.0, replan_wait_s=0.5, align_enabled=True)
    fsm = rc.RecoveryFsm(p, safety_enforce=False)

    def step(now, yaw=0.0):
        return fsm.step(_inp(now, yaw=yaw, heading_err=1.0, body_speed_mps=0.0,
                             safety_state=safety_state))

    for i in range(6):
        d = step(i * 0.2)
        assert not d.safety_stop
    assert d.state == rc.SUSPECTED and d.classification == rc.CLS_NO_PROGRESS
    assert step(1.4).action == rc.ACTION_REPLAN
    assert step(1.95).state == rc.RECOVER_ALIGN
    assert step(2.0).action == rc.ACTION_ALIGN
    assert step(2.1, yaw=0.65).state == rc.VERIFY


# --------------------------------------------------------------- 跟踪失配
def test_yaw_oscillation_with_large_heading_error_is_tracking_mismatch():
    fsm = rc.RecoveryFsm(_params(window_s=1.0))
    seen = []
    d = None
    for i in range(40):
        yaw = 0.6 if i % 2 == 0 else -0.6
        d = fsm.step(_inp(i * 0.2, yaw=yaw, heading_err=1.0, cmd_w=0.3))
        seen.append(d.classification)
    # 来回摆动被判为跟踪失配（不是"有转角 = 有进展"），且最终有界锁存。
    assert rc.CLS_TRACKING_MISMATCH in seen
    assert d.state == rc.FAILED_STOP and d.latched


# --------------------------------------------------------------- 受限原地对准
def test_align_waits_for_speed_decay_then_rotates_and_is_bounded():
    p = _params(window_s=1.0, replan_wait_s=0.5, align_enabled=True,
                align_max_rad=0.6, align_yaw_rate_max=0.4, align_timeout_s=5.0,
                verify_s=0.5)
    fsm = rc.RecoveryFsm(p)
    _feed(fsm, 6)
    d = fsm.step(_inp(1.4, heading_err=1.0))   # 请求重算
    assert d.replan_request
    d = fsm.step(_inp(1.9, heading_err=1.0))   # 等待期满 → 进对准，先等衰减
    assert d.state == rc.RECOVER_ALIGN
    assert d.action == rc.ACTION_STOP and d.reason == 'align_wait_decay'
    d = fsm.step(_inp(2.0, heading_err=1.0, body_speed_mps=0.5))
    assert d.action == rc.ACTION_STOP and d.reason == 'decay'
    d = fsm.step(_inp(2.1, heading_err=1.0, body_speed_mps=0.0))
    assert d.action == rc.ACTION_ALIGN and d.align_w > 0.0
    d = fsm.step(_inp(2.2, yaw=0.3, heading_err=1.0, body_speed_mps=0.0))
    assert d.action == rc.ACTION_ALIGN and d.align_w > 0.0
    d = fsm.step(_inp(2.3, yaw=0.65, heading_err=1.0, body_speed_mps=0.0))
    assert d.state == rc.VERIFY and d.action == rc.ACTION_TRACK


@pytest.mark.parametrize('safety_state', ['STOP_COLLISION', None])
def test_align_rejected_by_safety_ends_attempt_immediately(safety_state):
    p = _params(window_s=1.0, replan_wait_s=0.5, align_enabled=True)
    fsm = rc.RecoveryFsm(p)
    _feed(fsm, 6)
    fsm.step(_inp(1.4, heading_err=1.0))
    d = fsm.step(_inp(1.95, heading_err=1.0))
    assert d.state == rc.RECOVER_ALIGN
    d = fsm.step(_inp(2.0, heading_err=1.0, body_speed_mps=0.0,
                      safety_state=safety_state))
    assert d.state == rc.FAILED_STOP and d.classification == rc.CLS_SAFETY_STOP
    assert d.action == rc.ACTION_STOP


# --------------------------------------------------------------- 预算与确定性
def test_event_budget_exhaustion_latches_failed_stop():
    fsm = rc.RecoveryFsm(
        _params(window_s=0.5, replan_wait_s=2.0, total_budget_s=1.0))
    d = None
    for i in range(30):
        d = fsm.step(_inp(i * 0.2))
    assert d.state == rc.FAILED_STOP and d.latched
    assert d.classification == rc.CLS_BUDGET_EXHAUSTED


def test_same_input_sequence_gives_identical_decisions():
    ticks = []
    for i in range(40):
        ticks.append(_inp(i * 0.2, x=(0.1 * i if i >= 20 else 0.0),
                          path_id='a' if i < 20 else 'b'))
    a = [rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=1.0)).step(
        _inp(0.0)).as_dict()]
    f1, f2 = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=1.0)), \
        rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=1.0))
    r1 = [f1.step(t).as_dict() for t in ticks]
    r2 = [f2.step(t).as_dict() for t in ticks]
    assert r1 == r2
    assert isinstance(a, list)


def test_params_validation():
    with pytest.raises(ValueError):
        rc.RecoveryParams(window_s=0.0)
    with pytest.raises(TypeError):
        rc.RecoveryParams(nope=1.0)


def test_degraded_perception_failed_stop_clears_on_recovery():
    """降级感知期间触发的 FAILED_STOP 在恢复 FULL 后可单次释放（ADR-0064）。"""
    fsm = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=0.5))
    for i in range(6):
        fsm.step(_inp(i * 0.2, safety_state='STOP_COLLISION', degraded_perception=True))
    fsm.step(_inp(1.4, safety_state='STOP_COLLISION', degraded_perception=True))
    d = fsm.step(_inp(2.0, safety_state='STOP_COLLISION', degraded_perception=True))
    assert d.state == rc.FAILED_STOP and d.latched
    assert fsm.clear_degraded_latch() is True
    assert fsm.clear_degraded_latch() is False
    d = fsm.step(_inp(2.2, safety_state='PASS', degraded_perception=False))
    assert d.state == rc.NORMAL and not d.latched and d.action == rc.ACTION_TRACK


def test_full_perception_failed_stop_does_not_clear_on_recovery():
    """FULL 态下触发的 FAILED_STOP 保持原有锁存语义（ADR-0054）。"""
    fsm = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=0.5))
    _feed(fsm, 6)
    fsm.step(_inp(1.4))
    d = fsm.step(_inp(2.0))
    assert d.state == rc.FAILED_STOP and d.latched
    assert fsm.clear_degraded_latch() is False
    assert fsm.clear_safety_stop_latch() is False
    d = fsm.step(_inp(2.2))
    assert d.state == rc.FAILED_STOP and d.latched and d.action == rc.ACTION_STOP


@pytest.mark.parametrize('outage_state', ['MAP_STALE', 'MAP_MISSING', 'MAP_INVALID'])
def test_safety_input_outage_does_not_latch_and_resumes_cleanly(outage_state):
    """上游地图断流/超龄期间（如 8s map_dropout/map_delay）不得消耗恢复预算或锁存 FAILED_STOP。"""
    fsm = rc.RecoveryFsm(_params(window_s=2.0, replan_wait_s=1.0))
    d = None
    for i in range(50):                         # 10 s 持续 MAP_STALE / MAP_MISSING
        d = fsm.step(_inp(i * 0.2, cmd_v=1.0, safety_state=outage_state, body_speed_mps=0.0))
        assert d.state == rc.NORMAL and not d.latched
        assert d.action == rc.ACTION_STOP and d.reason == 'safety_input_outage'
    assert d.events_total == 0 and d.replan_requests == 0
    # 上游地图恢复 PASS 后立即恢复正常跟踪。
    d = fsm.step(_inp(10.2, cmd_v=1.0, safety_state='PASS', body_speed_mps=0.0))
    assert d.state == rc.NORMAL and not d.latched and d.action == rc.ACTION_TRACK


def test_safety_obstacle_stop_latch_clears_when_corridor_clears():
    """几何障碍拦停（如动态障碍让行）触发的 FAILED_STOP 在安全层恢复 PASS/SLOW 后可单次释放。"""
    fsm = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=0.5))
    for i in range(6):
        fsm.step(_inp(i * 0.2, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))
    fsm.step(_inp(1.4, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))
    d = fsm.step(_inp(2.0, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))
    assert d.state == rc.FAILED_STOP and d.latched
    assert fsm.clear_safety_stop_latch() is True
    assert fsm.clear_safety_stop_latch() is False
    d = fsm.step(_inp(2.2, cmd_v=0.8, safety_state='PASS', body_speed_mps=0.0))
    assert d.state == rc.NORMAL and not d.latched and d.action == rc.ACTION_TRACK


def test_untrusted_input_gap_does_not_accumulate_stall_window():
    """路径短时过期（inputs_trusted=False）等待规划重算期间不得累计卡死时间窗。"""
    fsm = rc.RecoveryFsm(_params(window_s=4.0, replan_wait_s=4.0))
    # 0.0..0.8s 处于正常跟踪但尚未位移
    for i in range(5):
        d = fsm.step(_inp(i * 0.2, cmd_v=0.5, safety_state='PASS', body_speed_mps=0.0))
        assert d.state == rc.NORMAL
    # 1.0..6.6s 路径过期等待规划重算（5.6s > window_s=4.0s）
    for i in range(5, 34):
        d = fsm.step(_inp(i * 0.2, inputs_trusted=False, cmd_v=0.0, safety_state='PASS'))
        assert d.state == rc.NORMAL and d.action == rc.ACTION_STOP
    # 6.8s 新路径到达：不得在首拍立刻误判 no_progress
    d = fsm.step(_inp(6.8, inputs_trusted=True, cmd_v=1.0, safety_state='PASS', path_id='b'))
    assert d.state == rc.NORMAL and d.action == rc.ACTION_TRACK and d.events_total == 0


def test_safety_stop_origin_survives_verify_and_untrusted_gap():
    """复现 743007-iso / 743015-cbf：safety_stop 经 VERIFY 或短时路径过期后进入 FAILED_STOP，
    一旦安全层恢复 PASS/SLOW 必须能自动释放锁存而非永久死锁。"""
    # 场景 A：第 1 次重算收到新路进 VERIFY（覆盖 _cls=CLS_RECOVERING），第 2 次超预算锁存
    fsm_a = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=0.5, verify_s=0.5, max_attempts=2))
    for i in range(6):
        fsm_a.step(_inp(i * 0.2, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))
    fsm_a.step(_inp(1.2, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))  # RECOVER_REPLAN #1
    fsm_a.step(_inp(1.4, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0, path_id='p2'))  # VERIFY
    fsm_a.step(_inp(2.0, cmd_v=0.8, safety_state='PASS', body_speed_mps=0.0, path_id='p2'))  # RECOVER_REPLAN #2
    fsm_a.step(_inp(2.2, cmd_v=0.8, safety_state='PASS', body_speed_mps=0.0, path_id='p3'))  # VERIFY #2
    d_latched = fsm_a.step(_inp(2.8, cmd_v=0.8, safety_state='PASS', body_speed_mps=0.0, path_id='p3'))
    assert d_latched.state == rc.FAILED_STOP and d_latched.latched
    # 下一拍安全层为 PASS 时必须自动释放安全拦停锁存，恢复正常跟踪
    d_resumed = fsm_a.step(_inp(3.0, cmd_v=0.8, safety_state='PASS', body_speed_mps=0.0, path_id='p3'))
    assert d_resumed.state == rc.NORMAL and not d_resumed.latched and d_resumed.action == rc.ACTION_TRACK

    # 场景 B：743015-cbf：safety_stop 发起重算后路径短时过期（inputs_trusted=False）超总预算，
    # 期间安全层已切回 PASS，新路到达后不得永久锁死。
    fsm_b = rc.RecoveryFsm(_params(window_s=1.0, replan_wait_s=2.0, total_budget_s=5.0))
    for i in range(6):
        fsm_b.step(_inp(i * 0.2, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))
    fsm_b.step(_inp(1.2, cmd_v=0.8, safety_state='STOP_COLLISION', body_speed_mps=0.0))  # RECOVER_REPLAN
    # 期间路径过期且安全层恢复 PASS
    fsm_b.step(_inp(2.0, inputs_trusted=False, cmd_v=0.0, safety_state='STOP_COLLISION', body_speed_mps=0.0))
    fsm_b.step(_inp(7.0, inputs_trusted=False, cmd_v=0.0, safety_state='PASS', body_speed_mps=0.0))
    # 7.2s 新路到达，因总预算已过进入 FAILED_STOP，但来源为 safety_stop，下一拍自动释放
    d1 = fsm_b.step(_inp(7.2, inputs_trusted=True, cmd_v=0.8, safety_state='PASS', body_speed_mps=0.0, path_id='p2'))
    assert d1.state == rc.FAILED_STOP and d1.latched
    d2 = fsm_b.step(_inp(7.4, inputs_trusted=True, cmd_v=0.8, safety_state='PASS', body_speed_mps=0.0, path_id='p2'))
    assert d2.state == rc.NORMAL and not d2.latched and d2.action == rc.ACTION_TRACK
