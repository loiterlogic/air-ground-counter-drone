"""Offline unit tests for synchronous lockstep stepping protocol & determinism."""

from __future__ import annotations

import math
import pytest

from agc_rl import lockstep
from agc_rl import seeding


def test_validate_step_mode_and_compute_multi_step():
    assert lockstep.validate_step_mode(None) == 'realtime'
    assert lockstep.validate_step_mode('realtime') == 'realtime'
    assert lockstep.validate_step_mode('LOCKSTEP_SYNC') == 'lockstep_sync'
    with pytest.raises(ValueError):
        lockstep.validate_step_mode('invalid_mode')

    steps, dt = lockstep.compute_multi_step(0.1, 0.004)
    assert steps == 25
    assert math.isclose(dt, 0.1, rel_tol=0.0, abs_tol=1e-9)

    steps_40, dt_40 = lockstep.compute_multi_step(0.04, 0.004)
    assert steps_40 == 10
    assert math.isclose(dt_40, 0.04, rel_tol=0.0, abs_tol=1e-9)

    with pytest.raises(ValueError):
        lockstep.compute_multi_step(0.0, 0.004)
    with pytest.raises(ValueError):
        lockstep.compute_multi_step(0.1, -0.004)


def test_lockstep_coordinator_lifecycle_and_timeout_semantics():
    calls = []

    def fake_rpc(mode, multi_step, timeout_s, wait_for_pipeline):
        calls.append((mode, multi_step, timeout_s, wait_for_pipeline))
        if mode == lockstep.MODE_UNPAUSE:
            return lockstep.StepResult(True, 'unpaused', sim_s=1.0, clock_reached=True)
        if mode == lockstep.MODE_PAUSE:
            return lockstep.StepResult(True, 'paused', sim_s=5.0, clock_reached=True)
        if multi_step == 99:
            return lockstep.StepResult(False, 'step_barrier_timeout(map=0)', sim_s=5.0)
        return lockstep.StepResult(
            True, 'ok', sim_s=5.1, steps_executed=multi_step,
            clock_reached=True, odom_ready=True, scan_ready=True, safety_ready=True,
            wall_elapsed_ms=2.5, map_ready=True,
        )

    coord = lockstep.LockstepCoordinator(fake_rpc, control_dt_s=0.1, physics_dt_s=0.004)
    assert coord.multi_step == 25

    r_unpause = coord.prepare_reset()
    assert r_unpause.success and not coord.paused

    r_pause = coord.freeze_after_reset()
    assert r_pause.success and coord.paused
    assert calls[-1] == (lockstep.MODE_PAUSE, 0, coord.wait_timeout_s, True)

    r_step = coord.advance_step()
    assert r_step.success and r_step.steps_executed == 25 and coord.paused

    r_fail = coord.advance_step(multi_step=99)
    assert r_step.map_ready
    assert not r_fail.success and not r_fail.map_ready
    outcome = lockstep.build_step_failure_outcome(r_fail.message)
    assert outcome['classification'] == 'infra'
    assert outcome['outcome_class'] == 'step_timeout'
    assert outcome['counted_as_success'] is False
    assert outcome['is_truncation'] is True


def test_lockstep_determinism_under_variable_wall_jitter():
    """Same seed + action schedule over 3 runs produces bit-identical trajectories
    regardless of synthetic host wall-clock latency jitter."""

    def rollout(seed: int, wall_jitter_ms: list[float]):
        plan = seeding.make_seed_plan(seed, 's08_static_none_nominal_capture')
        rng = plan.rng('sensor')
        sim_ticks = 0
        x = 0.0
        v_cmd = 0.0

        def sim_rpc(mode, multi_step, timeout_s, wait_for_pipeline):
            nonlocal sim_ticks, x
            if mode == lockstep.MODE_STEP:
                for _ in range(multi_step):
                    sim_ticks += 1
                    x += v_cmd * 0.004
                return lockstep.StepResult(
                    True, 'ok', sim_s=sim_ticks * 0.004, steps_executed=multi_step,
                    clock_reached=True, odom_ready=True, scan_ready=True, safety_ready=True,
                    wall_elapsed_ms=wall_jitter_ms[min(len(wall_jitter_ms) - 1, sim_ticks // 25)],
                )
            return lockstep.StepResult(True, 'ok', sim_s=sim_ticks * 0.004, clock_reached=True)

        coord = lockstep.LockstepCoordinator(sim_rpc, control_dt_s=0.1, physics_dt_s=0.004)
        coord.prepare_reset()
        coord.freeze_after_reset()
        trace = []
        for step_idx in range(10):
            v_cmd = 0.5 + 0.1 * (step_idx % 3)
            res = coord.advance_step()
            assert res.success
            obs_x = x + rng.gauss(0.0, 0.01)
            trace.append((res.sim_s, res.steps_executed, obs_x))
        return trace

    t1 = rollout(42, [1.0, 2.0, 50.0, 0.5, 30.0])
    t2 = rollout(42, [80.0, 1.0, 1.0, 95.0, 2.0])
    t3 = rollout(42, [5.0, 5.0, 5.0, 5.0, 5.0])
    assert t1 == t2 == t3
