#!/usr/bin/env python3
"""Dual simulation execution mode helpers (`realtime` vs `lockstep_sync`).

Pure, side-effect-free helpers used by `world_bringup.launch.py` and `main.launch.py`:
- Validates `step_mode`, `sim_rtf`, and `start_paused`.
- Patches `<real_time_factor>` and `<real_time_update_rate>` in the per-run temporary
  world SDF when `sim_rtf != 1.0` (never mutating the checked-in `agc_world.sdf`).
- Strips `-r` from `gz sim` tokens when `start_paused` is active.
"""

from __future__ import annotations

import math
import re


STEP_MODES = ('realtime', 'lockstep_sync')
DEFAULT_STEP_MODE = 'realtime'
DEFAULT_PHYSICS_HZ = 250.0
# Numerical guard, not a claimed stable RTF on any host.
MAX_EXPLICIT_SIM_RTF = 15.0

_RTF_RE = re.compile(r'(<real_time_factor>)([^<]+)(</real_time_factor>)')
_RATE_RE = re.compile(r'(<real_time_update_rate>)([^<]+)(</real_time_update_rate>)')
_START_PAUSED_RE = re.compile(r'(<start_paused>)([^<]+)(</start_paused>)')


def resolve_step_mode(raw: str | None) -> str:
    mode = (raw or DEFAULT_STEP_MODE).strip().lower()
    if mode not in STEP_MODES:
        raise RuntimeError(
            '无效 step_mode=%r（可用：%s）' % (raw, ' | '.join(STEP_MODES)))
    return mode


def resolve_sim_rtf(raw: str | float | None, step_mode: str) -> float:
    """Resolve effective Gazebo real_time_factor (`0.0` = unthrottled in lockstep)."""
    mode = resolve_step_mode(step_mode)
    text = '' if raw is None else str(raw).strip().lower()
    if text in ('', 'auto'):
        return 1.0 if mode == 'realtime' else 0.0
    try:
        val = float(text)
    except ValueError as exc:
        raise RuntimeError('无效 sim_rtf=%r（需有限非负数值或 auto）' % (raw,)) from exc
    if not math.isfinite(val) or not 0.0 <= val <= MAX_EXPLICIT_SIM_RTF:
        raise RuntimeError('无效 sim_rtf=%r（需 0..%g 或 auto）' % (raw, MAX_EXPLICIT_SIM_RTF))
    if val == 0.0 and mode != 'lockstep_sync':
        raise RuntimeError('sim_rtf=0 仅允许在 lockstep_sync 模式显式使用')
    return val


def resolve_start_paused(raw: str | bool | None, step_mode: str) -> bool:
    """Resolve whether `gz sim` launches paused (without `-r`).

    In `auto`, defaults to False so `scene_spawn_gate` and dual PX4 `GZBridge::init()`
    receive initial clock ticks during bringup; `GroundAgcEnv.reset()` then pauses
    deterministically via `/agc/sim/step` once the episode enters active stepping.
    Explicit `start_paused:=true` starts Gazebo paused immediately.
    """
    resolve_step_mode(step_mode)
    if isinstance(raw, bool):
        return raw
    text = '' if raw is None else str(raw).strip().lower()
    if text in ('', 'auto', 'false', '0', 'no'):
        return False
    if text in ('true', '1', 'yes'):
        return True
    raise RuntimeError('无效 start_paused=%r（可用：auto | true | false）' % (raw,))


def apply_gz_pause_flag(tokens: list[str], start_paused: bool) -> list[str]:
    """Remove `-r` / `--run` from `gz sim` argv tokens when starting paused."""
    if not start_paused:
        return list(tokens)
    out = []
    for tok in tokens:
        if tok in ('-r', '--run'):
            continue
        out.append(tok)
    return out


def patch_world_physics_rtf(
    sdf_text: str,
    sim_rtf: float,
    *,
    start_paused: bool = False,
    physics_hz: float = DEFAULT_PHYSICS_HZ,
) -> str:
    """Return SDF text with `<real_time_factor>` and `<real_time_update_rate>` patched.

    When `sim_rtf == 1.0` and `not start_paused`, returns `sdf_text` verbatim.
    When `sim_rtf == 0.0` (unthrottled lockstep), sets both tags to `0` so Gazebo
    advances multi-step physics ticks as fast as CPU/lockstep permits.
    """
    if not math.isfinite(sim_rtf) or not 0.0 <= sim_rtf <= MAX_EXPLICIT_SIM_RTF:
        raise RuntimeError('sim_rtf 超出数值护栏：%r' % (sim_rtf,))
    if abs(sim_rtf - 1.0) <= 1e-9 and not start_paused:
        return sdf_text

    out = sdf_text
    if abs(sim_rtf - 1.0) > 1e-9:
        if sim_rtf == 0.0:
            rtf_str = '0'
            rate_str = '0'
        else:
            rtf_str = ('%.6g' % sim_rtf)
            rate_str = str(max(1, int(round(physics_hz * sim_rtf))))
        out, n_rtf = _RTF_RE.subn(r'\g<1>' + rtf_str + r'\g<3>', out, count=1)
        out, n_rate = _RATE_RE.subn(r'\g<1>' + rate_str + r'\g<3>', out, count=1)
        if n_rtf != 1 or n_rate != 1:
            raise RuntimeError(
                'world SDF 缺少 <real_time_factor> 或 <real_time_update_rate> 节点')

    if start_paused:
        out, _ = _START_PAUSED_RE.subn(r'\g<1>1\g<3>', out, count=1)
    return out
