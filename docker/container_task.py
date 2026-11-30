#!/usr/bin/env python3
"""Translate the default Compose worker's environment to exactly one episode."""

import os
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'agc_sim'))
from agc_sim.step_mode import resolve_sim_rtf, resolve_step_mode  # noqa: E402


def episode_command(env):
    scene = env.get('AGC_SCENE', '')
    seed = env.get('AGC_SEED', '')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', scene):
        raise ValueError('AGC_SCENE must identify exactly one scene')
    if not re.fullmatch(r'-?[0-9]+', seed):
        raise ValueError('AGC_SEED must be one integer')
    campaign = env.get('AGC_CAMPAIGN', 'mission-eval')
    run_id = env.get('AGC_RUN_ID', '')
    for key, value in [('AGC_CAMPAIGN', campaign), ('AGC_RUN_ID', run_id)]:
        if (key == 'AGC_RUN_ID' and not value) or re.fullmatch(r'[A-Za-z0-9_-]{1,96}', value):
            continue
        raise ValueError(f'{key} must be a single path component (A-Z, a-z, 0-9, _, -)')
    step_mode = resolve_step_mode(env.get('AGC_STEP_MODE', 'lockstep_sync'))
    rtf = resolve_sim_rtf(env.get('AGC_SIM_RTF', '2.0'), step_mode)
    if rtf <= 0:
        raise ValueError('AGC_SIM_RTF must be explicitly positive for lockstep workers')
    run_id_args = [f'--run-id={run_id}'] if run_id else []
    return [sys.executable, 'scripts/tools/episode_runner.py', '--mode=headless',
            f'--scenes={scene}', f'--seeds={seed}', f'--campaign={campaign}',
            *run_id_args, f'--backend={env.get("AGC_BACKEND", "full")}',
            f'--step-mode={step_mode}', f'--sim-rtf={rtf}']


if __name__ == '__main__':
    try:
        command = episode_command(os.environ)
    except (RuntimeError, ValueError) as exc:
        sys.exit(f'[agc-worker] {exc}')
    os.execv(command[0], command)
