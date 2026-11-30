"""Pure-Python synchronous lockstep stepping protocol for `GroundAgcEnv`.

Zero ROS / Gazebo dependencies so the reset/pause/step/unpause/timeout state machine
can be verified deterministically offline.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable


STEP_MODES = ('realtime', 'lockstep_sync')
MODE_STEP = 0
MODE_PAUSE = 1
MODE_UNPAUSE = 2


@dataclass(frozen=True)
class StepResult:
    success: bool
    message: str
    sim_s: float | None = None
    steps_executed: int = 0
    clock_reached: bool = False
    odom_ready: bool = False
    scan_ready: bool = False
    safety_ready: bool = False
    wall_elapsed_ms: float = 0.0
    map_ready: bool = False


def validate_step_mode(mode: str | None) -> str:
    resolved = ('realtime' if mode is None else str(mode)).strip().lower()
    if resolved not in STEP_MODES:
        raise ValueError(
            'invalid step_mode=%r (expected one of: %s)' % (mode, ', '.join(STEP_MODES)))
    return resolved


def compute_multi_step(control_dt_s: float, physics_dt_s: float = 0.004) -> tuple[int, float]:
    """Convert control period (s) to exact integer physics ticks and quantized duration (s)."""
    dt = float(control_dt_s)
    phys = float(physics_dt_s)
    if not math.isfinite(dt) or dt <= 0.0:
        raise ValueError('control_dt_s must be finite and > 0, got %r' % (control_dt_s,))
    if not math.isfinite(phys) or phys <= 0.0:
        raise ValueError('physics_dt_s must be finite and > 0, got %r' % (physics_dt_s,))
    steps = max(1, int(round(dt / phys)))
    return steps, steps * phys


def build_step_failure_outcome(reason: str) -> dict:
    """Honest infra truncation record when lockstep stepping fails or times out."""
    return {
        'outcome_class': 'step_timeout' if 'timeout' in reason.lower() else 'step_failed',
        'classification': 'infra',
        'budget_kind': 'episode_wall_watchdog',
        'counted_as_success': False,
        'is_task_terminal': False,
        'is_truncation': True,
        'reason': str(reason),
    }


class LockstepCoordinator:
    """Orchestrates pause/unpause/step RPCs for deterministic synchronous RL episodes."""

    def __init__(
        self,
        rpc_fn: Callable[[int, int, float, bool], StepResult],
        *,
        control_dt_s: float = 0.1,
        physics_dt_s: float = 0.004,
        wait_timeout_s: float = 15.0,
        wait_for_pipeline: bool = True,
    ):
        self._rpc = rpc_fn
        self.multi_step, self.quantized_dt_s = compute_multi_step(control_dt_s, physics_dt_s)
        self.wait_timeout_s = float(wait_timeout_s)
        self.wait_for_pipeline = bool(wait_for_pipeline)
        self.paused = False

    def prepare_reset(self, timeout_s: float | None = None) -> StepResult:
        """Unpause simulation so startup / scenario reset / PX4 takeoff can run."""
        res = self._rpc(
            MODE_UNPAUSE, 0,
            self.wait_timeout_s if timeout_s is None else float(timeout_s),
            False,
        )
        if res.success:
            self.paused = False
        return res

    def freeze_after_reset(self, timeout_s: float | None = None) -> StepResult:
        """Allow required map warmup before freezing the simulation for active control."""
        res = self._rpc(
            MODE_PAUSE, 0,
            self.wait_timeout_s if timeout_s is None else float(timeout_s),
            self.wait_for_pipeline,
        )
        if res.success:
            self.paused = True
        return res

    def advance_step(
        self,
        *,
        multi_step: int | None = None,
        timeout_s: float | None = None,
        wait_for_pipeline: bool | None = None,
    ) -> StepResult:
        """Step exactly `multi_step` physics ticks and await the perception/safety barrier."""
        steps = self.multi_step if multi_step is None else int(multi_step)
        if steps <= 0:
            raise ValueError('multi_step must be > 0, got %r' % (steps,))
        wait_s = self.wait_timeout_s if timeout_s is None else float(timeout_s)
        wait_pipe = self.wait_for_pipeline if wait_for_pipeline is None else bool(wait_for_pipeline)
        res = self._rpc(MODE_STEP, steps, wait_s, wait_pipe)
        if res.success:
            self.paused = True
        return res
