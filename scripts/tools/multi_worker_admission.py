#!/usr/bin/env python3
"""Run isolated worker smoke tests or the frozen A/B + conditional P/B admission."""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import re
import secrets
import shutil
import statistics
import subprocess
import sys
import time
import uuid

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'demo'))
sys.path.insert(0, str(ROOT / 'scripts' / 'tools'))
sys.path.insert(0, str(ROOT / 'src' / 'agc_sim'))

import dds_transport  # noqa: E402
import worker_isolation as isolation  # noqa: E402
from agc_sim.render_fidelity import (  # noqa: E402
    COMPAT_FIDELITY_PRESET, FIDELITY_PRESETS, resolve_fidelity_preset,
)

ISOLATION_TIERS = ('auto', 'unshare', 'docker', 'discovery-server')
ADMISSION_TIERS = ('unshare', 'docker')
DEFAULT_PLAN_YAML = ROOT / 'src' / 'agc_rl' / 'config' / 'multi_worker_admission.yaml'
PX4_RELATIVE = Path('toolchain/PX4-Autopilot/build/px4_sitl_default')
DEFAULT_PX4_BUILD = ROOT / PX4_RELATIVE
CONTAINER_ROOT = Path('/workspace/AGC')
CONTAINER_PX4_ROOT = Path('/agc-worker-px4')
SEED_FILES = ('parameters.bson', 'parameters_backup.bson')
DEFAULT_SCENE = 'custom'
DEFAULT_ADMISSION_OBS_HORIZON_S = 60.0
# Freeze the former executable camera default independently of the deployment default.
_FROZEN_CAMERA_ARGS = ('--nadir-camera-type', 'depth', '--nadir-resolution', '1152',
                       '--nadir-update-rate-hz', '6', '--enable-nadir-seg', 'false')


def select_isolation_tier(requested: str = 'auto', *, admission: bool = False) -> tuple[str, str]:
    if requested not in ISOLATION_TIERS:
        raise ValueError(f'invalid isolation tier {requested!r}')
    if requested == 'discovery-server':
        if admission:
            raise RuntimeError('host discovery-server fallback cannot qualify for admission')
        return requested, 'explicit host fallback; smoke only'
    failed = []
    for tier in ADMISSION_TIERS if requested == 'auto' else (requested,):
        probe = {'unshare': isolation.probe_unshare_capability,
                 'docker': isolation.probe_docker_capability}[tier]
        ok, detail = probe()
        if ok:
            return tier, detail
        failed.append(f'{tier}: {detail}')
    reason = '; '.join(failed)
    if requested == 'auto' and not admission:
        return 'discovery-server', f'{reason}; host fallback, smoke only'
    raise RuntimeError(f'no requested admission-capable isolation: {reason}')


def _docker_prefix(override: Path, project: str, env: dict[str, str]) -> list[str]:
    # This helper owns GPU selection and rejects unapproved software rendering.
    sys.path.insert(0, str(ROOT / 'docker'))
    from container_runtime import resolve_gpu

    gpu_args, gpu_env = resolve_gpu(env)
    env.update(gpu_env)
    return ['docker', 'compose', '-f', str(ROOT / 'docker' / 'compose.workers.yaml'),
            *gpu_args, '-f', str(override), '-p', project]


def build_worker_episode_cmd(
    *, worker_id: int | None, scene: str, seed: int, backend: str, campaign: str,
    run_id: str, px4_run_root: Path | None, isolation_tier: str,
    px4_build: Path = DEFAULT_PX4_BUILD, step_mode: str = 'realtime', sim_rtf: str | float = 'auto',
    timeout_s: float = 150.0, obs_horizon_s: float = 0.0, command_source: str = 'rl',
    startup_delays: tuple[float, float] | None = None, boundary_path: Path | None = None,
    docker_prefix: list[str] | None = None, container_name: str | None = None,
    fidelity_preset: str | None = None, formal: bool = False,
) -> tuple[list[str], dict[str, str]]:
    """Build the ordinary A command or an isolated episode command, without starting it."""
    if formal and fidelity_preset is not None:
        raise ValueError('frozen full-admission does not accept --fidelity-preset')
    if isolation_tier not in ('baseline', *ADMISSION_TIERS, 'discovery-server'):
        raise ValueError(f'invalid episode isolation tier: {isolation_tier!r}')
    docker = isolation_tier == 'docker'
    env = dict(os.environ)
    for name in (*dds_transport.MANAGED_ENV_KEYS, 'AGC_WORKER_ID', isolation.ENV_SHM_ISOLATED,
                 'AGC_DDS_DISCOVERY_PORT', 'AGC_DDS_DISCOVERY_ID', 'AGC_DDS_TRANSPORT_POLICY',
                 'AGC_STARTUP_TIMELINE_PATH', 'AGC_RUN_MEMORY_MAX', 'AGC_RUN_CPU_QUOTA', 'GZ_PARTITION'):
        env.pop(name, None)
    args = ['--scenes', scene, '--seeds', str(seed), '--backend', backend, '--mode', 'headless',
            '--command-source', command_source, '--campaign', campaign, '--run-id', run_id,
            '--timeout', str(timeout_s), '--step-mode', step_mode, '--sim-rtf', str(sim_rtf),
            '--blackbox', 'off']
    if formal:
        args.extend(_FROZEN_CAMERA_ARGS)
    if fidelity_preset is not None:
        args += ['--fidelity-preset', fidelity_preset]
    if obs_horizon_s > 0:
        args += ['--obs-horizon-s', str(obs_horizon_s)]
    if startup_delays is not None:
        args += ['--own-px4-delay-s', str(startup_delays[0]), '--target-px4-delay-s', str(startup_delays[1])]
    if isolation_tier == 'baseline':
        # Prevent the runner's default automatic namespace envelope from turning A into B.
        env['AGC_SINGLE_ISOLATION'] = 'off'
    else:
        if worker_id is None or px4_run_root is None:
            raise ValueError('isolated episode requires a worker ID and private PX4 root')
        ports = isolation.worker_ports(worker_id)
        env.update(AGC_WORKER_ID=str(worker_id), AGC_DDS_TRANSPORT_POLICY='discovery-server',
                   AGC_DDS_DISCOVERY_PORT=str(ports['discovery_port']),
                   AGC_DDS_DISCOVERY_ID=str(ports['discovery_server_id']))
        args += ['--worker-id', str(worker_id),
                 '--px4-run-root', str(CONTAINER_PX4_ROOT if docker else px4_run_root),
                 '--agent0-port', str(ports['agent0_port']), '--agent1-port', str(ports['agent1_port'])]
    python = 'python3' if docker else sys.executable
    script_dir = (CONTAINER_ROOT if docker else ROOT) / 'scripts' / 'tools'
    inner = [python, str(script_dir / 'episode_runner.py'), *args]
    if boundary_path is not None:
        audit_path = CONTAINER_ROOT / 'experiments' / boundary_path.name if docker else boundary_path
        build_path = CONTAINER_ROOT / PX4_RELATIVE if docker else px4_build
        inner = [python, str(script_dir / 'worker_isolation.py'), '--boundary-evidence',
                 str(audit_path), str(build_path), *inner]
    if docker:
        if worker_id not in (0, 1) or not docker_prefix or not container_name:
            raise ValueError('Docker requires worker 0/1 and a uniquely scoped Compose run')
        dds_args = [item for k in ('AGC_DDS_DISCOVERY_PORT', 'AGC_DDS_DISCOVERY_ID')
                    for item in ('-e', f'{k}={env[k]}')]
        return [*docker_prefix, 'run', '--rm', '--no-deps', '-T', '--name', container_name,
                *dds_args, f'worker-{worker_id}', *inner], env
    if isolation_tier == 'unshare':
        return isolation.build_unshare_command(inner, worker_id, ro_bind_dirs=[px4_build]), env
    if isolation_tier == 'discovery-server':
        tmp = px4_run_root / 'tmp'
        tmp.mkdir()
        env.update(TMPDIR=str(tmp), AGC_WORKER_SHM_ISOLATED='0')
    return inner, env


def _number(value, minimum=0.0, maximum=math.inf):
    if type(value) in (int, float):
        try:
            if math.isfinite(value) and minimum <= value <= maximum:
                return value
        except OverflowError:
            pass
    return None


def evaluate_admission_gates(*, a_runs: list[dict], b_runs: list[dict], p_runs: list[dict] | None = None,
                             enter_margin_s: float = 5.0, visibility_floor: float = 0.90,
                             cco_margin: float = 0.01, rtf_ticks_ratio_floor: float = 0.90) -> dict:
    """A/B eligibility and full P/B verdict are separate; a missing P cannot admit."""
    def check(target, reference, *, parallel=False):
        reasons = []
        if not reference or not target:
            reasons.append('missing_run_group')
        for group, runs in (('reference', reference), ('target', target)):
            for i, run in enumerate(runs):
                label = f'{group}[{i}]'
                if run.get('classification') != 'mission' or run.get('hard_invariants_ok') is not True:
                    reasons.append(f'{label} hard_invariants_failed')
                if run.get('terminal_state') != 'CAPTURE_CONFIRMED':
                    reasons.append(f'{label} unexpected_terminal')
                if run.get('unexplained') is not False:
                    reasons.append(f'{label} unexplained_or_missing_attribution')
                for field, limit in (('active_enter_s', math.inf), ('active_visibility', 1),
                                     ('active_cco', 1), ('vis_ticks_total', math.inf)):
                    if (_number(run.get(field), 0, limit) is None
                            or (field == 'vis_ticks_total' and (type(run.get(field)) is not int
                                                                or run[field] <= 0))):
                        reasons.append(f'{label} invalid_{field}')
        for i, run in enumerate(target):
            if run.get('px4_writable_ok') is not True:
                reasons.append(f'target[{i}] shared_px4_polluted_or_missing')
            if parallel and run.get('cross_worker_ok') is not True:
                reasons.append(f'target[{i}] cross_worker_isolation_failed')
        target_infra = sum(run.get('classification') == 'infra' for run in target)
        ref_infra = sum(run.get('classification') == 'infra' for run in reference)
        if (any(run.get('classification') == 'infra' for run in target) if parallel
                else target_infra > ref_infra):
            reasons.append('infra_count_exceeded')
        ref_enter = [_number(run.get('active_enter_s')) for run in reference]
        ref_cco = [_number(run.get('active_cco'), 0, 1) for run in reference]
        target_cco = [_number(run.get('active_cco'), 0, 1) for run in target]
        for i, run in enumerate(target):
            enter = _number(run.get('active_enter_s'))
            visibility = _number(run.get('active_visibility'), 0, 1)
            if ref_enter and None not in ref_enter and enter is not None:
                if not min(ref_enter) - enter_margin_s <= enter <= max(ref_enter) + enter_margin_s:
                    reasons.append(f'target[{i}] active_enter_s_outside_reference')
            if visibility is not None and visibility < visibility_floor:
                reasons.append(f'target[{i}] active_visibility_below_floor')
        if ref_cco and target_cco and None not in (*ref_cco, *target_cco) and (
                max(target_cco) < min(ref_cco) - cco_margin or min(target_cco) > max(ref_cco) + cco_margin):
            reasons.append('active_cco_coarse_shift_unexplained')
        if parallel:
            ref_ticks = [_number(run.get('vis_ticks_total'), 1) for run in reference]
            if ref_ticks and None not in ref_ticks:
                floor = statistics.median(ref_ticks) * rtf_ticks_ratio_floor
                for i, run in enumerate(target):
                    ticks = _number(run.get('vis_ticks_total'), 1)
                    if ticks is not None and ticks < floor:
                        reasons.append(f'target[{i}] vis_ticks_total_below_parallel_floor')
        return {'pass': not reasons, 'reasons': reasons, 'target_infra': target_infra, 'ref_infra': ref_infra}

    a_vs_b = check(b_runs, a_runs)
    p_vs_b = check(p_runs, b_runs, parallel=True) if p_runs is not None else None
    return {'a_vs_b': a_vs_b, 'p_vs_b': p_vs_b,
            'admitted': bool(a_vs_b['pass'] and p_vs_b is not None and p_vs_b['pass'])}


def _read_json(path: Path) -> dict:
    def reject_constant(token):
        raise ValueError(f'non-finite JSON number {token}')

    def unique_object(pairs):
        doc = {}
        for key, value in pairs:
            if key in doc:
                raise ValueError(f'duplicate JSON member {key!r}')
            doc[key] = value
        return doc

    doc = json.loads(path.read_text(encoding='utf-8'), parse_constant=reject_constant,
                     object_pairs_hook=unique_object)
    if not isinstance(doc, dict):
        raise ValueError(f'not a JSON object: {path}')
    return doc


def _write_json(path: Path, doc: dict) -> None:
    with path.open('x', encoding='utf-8') as fh:
        json.dump(doc, fh, ensure_ascii=False, indent=2, allow_nan=False)
        fh.write('\n')


def snapshot_canonical_seed(px4_build: Path, dst_dir: Path) -> dict:
    """Freeze startup parameters once and retain explicit absent-backup evidence."""
    if not (px4_build / SEED_FILES[0]).is_file():
        raise RuntimeError(f'missing canonical PX4 parameters: {px4_build / SEED_FILES[0]}')
    dst_dir.mkdir()
    hashes = {}
    for name in SEED_FILES:
        src = px4_build / name
        if src.is_file():
            shutil.copyfile(src, dst_dir / name)
        hashes[name] = isolation._sha256_file(dst_dir / name)
    evidence = {'canonical_dir': str(dst_dir), 'files': hashes}
    _write_json(dst_dir / 'canonical_seed.json', evidence)
    return evidence


def load_frozen_plan(path: Path) -> dict:
    """Support the declared v1 protocol only; changed dimensions are not silently ignored."""
    raw = path.read_bytes()
    doc = yaml.safe_load(raw)['w7c_admission_plan']
    fixed, conditions = doc['fixed_conditions'], doc['conditions']
    startup = fixed['startup_protocol']
    seed = doc['parameter_initial_state']
    p = conditions['P']
    contract = (doc['version'], doc['status'], fixed['backend'], fixed['mode'], fixed['arm'],
                fixed['infra_retries'], fixed['alternation'], conditions['A']['n'], conditions['B']['n'],
                p['n_pairs'], p['workers'], p['conditional'], p['compare_against'],
                startup['px4_warmup'], startup['air_odom_gate'], seed['mode'], seed['reset_before_each_run'])
    if contract != (1, 'frozen_before_runs', 'full', 'headless', 'p2_rl_high', 0, 'A/B/A/B/A/B', 3, 3,
                    3, [0, 1], True, 'B', False, True, 'canonical_seed_copy', True):
        raise ValueError('unsupported frozen admission v1 protocol')
    scene = fixed['scene']
    if not isinstance(scene, str) or re.fullmatch('[A-Za-z0-9_-]{1,40}', scene) is None:
        raise ValueError('invalid frozen scene ID')
    if type(fixed['seed']) is not int or fixed['seed'] < 0:
        raise ValueError('invalid frozen seed')
    delays = [_number(startup[k]) for k in ('own_px4_delay_s', 'target_px4_delay_s')]
    gates = doc['gates']
    floors = [_number(gates[k]['active_visibility_floor'], 0, 1) for k in ('a_vs_b', 'p_vs_b')]
    if None in (*delays, *floors) or floors[0] != floors[1]:
        raise ValueError('invalid startup delays or inconsistent v1 visibility floors')
    return {'sha256': hashlib.sha256(raw).hexdigest(), 'scene': scene, 'seed': fixed['seed'],
            'startup_delays': tuple(delays), 'visibility_floor': floors[0],
            'alternation': fixed['alternation'].split('/'), 'workers': p['workers'], 'n_pairs': p['n_pairs']}


def read_episode_evidence(experiments: Path, campaign: str, run_id: str, *, scene: str, seed: int,
                          obs_horizon_s: float) -> dict:
    """Read exact run-bound evidence, never select the newest summary or substitute a metric."""
    run = experiments / 'mission-eval' / run_id / 'metrics'
    paths = {'summary': run / 'summary.json', 'capture_lifecycle': run / 'capture_lifecycle.json',
             'episode_report': experiments / campaign / run_id / 'metrics' / 'report.json'}
    evidence = {'evidence_paths': {k: str(p) for k, p in paths.items()}, 'evidence_errors': [],
                'classification': 'infra', 'hard_invariants_ok': False, 'unexplained': True}
    docs = {}
    for name, path in paths.items():
        try:
            doc = _read_json(path)
            if doc.get('run_id') != run_id:
                raise ValueError('run_id does not match the requested episode')
            docs[name] = doc
        except (OSError, ValueError) as exc:
            evidence['evidence_errors'].append(f'{name}: {exc}')
    report = docs.get('episode_report', {})
    rows = report.get('episodes')
    episode = rows[0] if isinstance(rows, list) and len(rows) == 1 and isinstance(rows[0], dict) else {}
    if (report.get('campaign'), report.get('mode'), report.get('backend'), report.get('command_source'),
            episode.get('scene'), episode.get('seed')) != (campaign, 'headless', 'full', 'rl', scene, seed):
        evidence['evidence_errors'].append('episode report does not match frozen run conditions')
        episode = {}
    summary = docs.get('summary', {})
    cap = docs.get('capture_lifecycle', {})
    if episode.get('classification') in ('mission', 'infra'):
        evidence['classification'] = episode['classification']
    terminal = summary.get('terminal_state')
    evidence['terminal_state'] = terminal if isinstance(terminal, str) else None
    evidence['observed_px4_run_root'] = episode.get('px4_run_root')
    evidence['rtf'] = _number(summary.get('rtf'))
    windows, metrics = summary.get('episode_windows'), summary.get('episode_window_metrics')
    if (isinstance(windows, list) and len(windows) == 1 and isinstance(windows[0], dict)
            and isinstance(metrics, dict)):
        first = windows[0]
        enter, leave = _number(first.get('enter_s')), _number(first.get('leave_s'))
        total, visible, cco = (metrics.get(k) for k in ('vis_ticks_total', 'vis_ticks_visible',
                                                       'ticks_capture_opportunity'))
        if (enter is not None and leave is not None and enter < leave and first.get('closed') is True
                and all(type(n) is int for n in (total, visible, cco)) and 0 <= cco <= visible <= total and total > 0):
            evidence.update(active_enter_s=enter, active_leave_s=leave, vis_ticks_total=total,
                            active_visibility=visible / total, active_cco=cco / total)
    if 'active_cco' not in evidence:
        evidence['evidence_errors'].append('missing or invalid frozen active window counters')
    episode_id = summary.get('episode_id')
    evidence['unexplained'] = cap.get('unexplained') is not False
    launch_id = summary.get('launch_instance_id')
    if (isinstance(launch_id, str) and re.fullmatch('[0-9a-f]{32}', launch_id)
            and summary.get('scenario') == scene and type(summary.get('seed')) is int and summary['seed'] == seed
            and cap.get('launch_instance_id') == launch_id
            and type(episode_id) is int and episode_id >= 0 and type(cap.get('episode_id')) is int
            and cap['episode_id'] == episode_id and cap.get('hard_invariants_ok') is True
            and cap.get('unresolved') == [] and cap.get('duplicated') == []
            and type(cap.get('identity_mismatch_count')) is int and cap['identity_mismatch_count'] == 0
            and episode.get('run_id') == run_id and episode.get('episode_id') == episode_id
            and episode.get('launch_instance_id') == launch_id
            and episode.get('same_run_verified') is True and episode.get('state_run_verified') is True
            and episode.get('proc_exit_confirmed') is True and episode.get('terminal_state') == terminal
            and summary.get('terminal_state_latched') is True
            and (obs_horizon_s == 0 or (episode.get('obs_horizon_s') == obs_horizon_s
                                        and episode.get('obs_horizon_reached') is True))):
        evidence['hard_invariants_ok'] = not evidence['evidence_errors']
    else:
        evidence['evidence_errors'].append('capture identity, terminal, horizon, or cleanup evidence failed')
    return evidence


def _files_match_seed(initial: dict, canonical: dict) -> bool:
    return bool(initial) and all({name: files.get(name) for name in SEED_FILES} == canonical['files']
                                for files in initial.values())


def _read_worker_boundary(path: Path, host: dict, cpuset: str, memory: str, tier: str) -> tuple[dict, bool]:
    doc = _read_json(path)
    b = doc['boundary']
    private_mounts = all(b['mounts'][p]['type'] == 'tmpfs'
                         and b['mounts'][p]['device'] != host['mounts'].get(p, {}).get('device')
                         for p in ('/dev/shm', '/tmp'))
    namespace_keys = ('net_ns', 'mnt_ns', 'ipc_ns') if tier == 'docker' else ('net_ns', 'mnt_ns')
    own_namespaces = all(isinstance(b[k], str) and b[k] != host[k] for k in namespace_keys)
    audit = doc['px4_writable_isolation']
    ok = bool(private_mounts and own_namespaces and b['px4_read_only'] is True
              and host['boot_id'] and b['boot_id'] == host['boot_id']
              and host['px4_binary_sha256'] and b['px4_binary_sha256'] == host['px4_binary_sha256']
              and b['cpus'] == list(isolation._parse_cpu_list(cpuset))
              and b['memory_max'] == str(isolation.memory_limit_bytes(memory))
              and audit['ok'] is True and audit.get('changed_files') == [] and audit.get('log_changed') == [])
    return doc, ok


def _docker_cleanup(prefix, project, env, log) -> bool:
    """Tear down only this UUID-named Compose project and independently check no containers remain."""
    try:
        down = subprocess.run([*prefix, 'down', '--remove-orphans', '--timeout', '10'], env=env, stdout=log,
                              stderr=subprocess.STDOUT, timeout=45, check=False)
        left = subprocess.run(['docker', 'ps', '-aq', '--filter', f'label=com.docker.compose.project={project}'],
                              env=env, capture_output=True, text=True, timeout=10, check=False)
        networks = subprocess.run(['docker', 'network', 'ls', '-q', '--filter',
                                   f'label=com.docker.compose.project={project}'], env=env,
                                  capture_output=True, text=True, timeout=10, check=False)
        return (down.returncode == left.returncode == networks.returncode == 0
                and not left.stdout.strip() and not networks.stdout.strip())
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(f'Docker cleanup unconfirmed: {exc}', file=log, flush=True)
        return False


def _snapshot_host_shm() -> set[str]:
    return {p.name for p in Path('/dev/shm').iterdir()}


def _pair_isolation_ok(workers: list[dict]) -> bool:
    if len(workers) != 2 or not all(r.get('boundary_ok') is True for r in workers):
        return False
    a, b = workers
    if (a['worker_id'] == b['worker_id'] or a['run_id'] == b['run_id']
            or Path(a['px4_run_root']).resolve() == Path(b['px4_run_root']).resolve()):
        return False
    wrappers = [r['runtime_boundary'] for r in (a, b)]
    starts = [r.get('episode_started_monotonic') for r in wrappers]
    finishes = [r.get('episode_finished_monotonic') for r in wrappers]
    if any(type(t) is not int for t in (*starts, *finishes)) or max(starts) >= min(finishes):
        return False
    aa, bb = (r['boundary'] for r in wrappers)
    # Separate network namespaces with loopback DDS profiles rule out shared ROS/Gz sockets;
    # private tmpfs devices and non-overlapping effective CPU sets are independently measured.
    return bool(all(aa[k] != bb[k] for k in ('net_ns', 'mnt_ns'))
                and all(aa['mounts'][p]['device'] != bb['mounts'][p]['device'] for p in ('/dev/shm', '/tmp'))
                and not set(aa['cpus']) & set(bb['cpus']))


def run_parallel_workers(
    *, workers: list[int | None], scene: str, seed: int, backend: str, campaign: str,
    out_dir: Path, isolation_tier: str, canonical_seed_dir: Path | None,
    px4_build: Path = DEFAULT_PX4_BUILD, step_mode: str = 'realtime', sim_rtf: str | float = 'auto',
    timeout_s: float = 150.0, obs_horizon_s: float = 0.0, startup_delays=None,
    resource_plan: isolation.WorkerResourcePlan | None = None, memory_max: str = isolation.DEFAULT_MEMORY_MAX,
    group: str = 'smoke', formal: bool = False, fidelity_preset: str | None = None,
) -> dict:
    """One serial A or B, or one concurrent pair, with independently captured audit boundaries."""
    if formal and fidelity_preset is not None:
        raise ValueError('frozen full-admission does not accept --fidelity-preset')
    if (not workers or len(set(workers)) != len(workers) or
            ((None in workers) != (workers == [None] and isolation_tier == 'baseline'))):
        raise ValueError('invalid worker group')
    if isolation_tier == 'docker' and not set(workers) <= {0, 1}:
        raise ValueError('Docker image exposes only worker-0 and worker-1')
    out_dir.mkdir()
    out_dir = out_dir.resolve()
    full = backend == 'full'
    if full and (not (px4_build / 'etc').is_dir() or not (px4_build / 'bin' / 'px4').is_file()):
        raise RuntimeError(f'PX4 build unavailable: {px4_build}')
    before = isolation.snapshot_px4_build(px4_build) if full else None
    canonical = (_read_json(canonical_seed_dir / 'canonical_seed.json') if canonical_seed_dir else None)
    baseline_seed = ({k: before['files'][k]['sha256'] for k in SEED_FILES}
                     if before is not None and workers == [None] else None)
    host = None
    if full and isolation_tier in ADMISSION_TIERS:
        host = isolation.namespace_mount_evidence()
        host['px4_binary_sha256'] = isolation._sha256_file(px4_build / 'bin' / 'px4')
    shm_before = _snapshot_host_shm()
    tag = uuid.uuid4().hex[:20]
    project = f'agc-admission-{tag}'
    is_docker = isolation_tier == 'docker'
    docker_prefix = None
    docker_env = dict(os.environ)
    cases = []
    services = {}
    for i, wid in enumerate(workers):
        folder = out_dir / f'worker-{wid}'
        folder.mkdir()
        experiments = folder / 'experiments' if is_docker else ROOT / 'experiments'
        if is_docker:
            experiments.mkdir()
        run_id = f'adm-{tag}-{scene}-{seed}-{group}-w{wid if wid is not None else "host"}'
        root = folder / 'px4' if wid is not None else None
        boundary = (experiments if is_docker else folder) / 'worker_boundary.json'
        cpuset = resource_plan.cpusets[i] if resource_plan else None
        seeded = None
        if root is not None:
            if full:
                seeded = isolation.prepare_worker_px4_run_root(root, px4_build,
                                                               canonical_seed_dir=canonical_seed_dir, reset=False)
            else:
                root.mkdir()
        if is_docker:
            services[f'worker-{wid}'] = {'read_only': True, 'cpuset': cpuset or '',
                                         'mem_limit': isolation.memory_limit_bytes(memory_max),
                                         'volumes': [{'type': 'bind', 'source': str(src), 'target': str(dst)}
                                                     for src, dst in ((experiments, CONTAINER_ROOT / 'experiments'),
                                                                      (root, CONTAINER_PX4_ROOT))]}
        cases.append((wid, folder, experiments, run_id, root, boundary, cpuset, seeded))
    if is_docker:
        override = out_dir / 'compose.resources.json'
        _write_json(override, {'services': services})
        docker_prefix = _docker_prefix(override, project, docker_env)
        if formal:
            docker_env['AGC_ALLOW_SOFTWARE_RENDER'] = '0'
            if docker_env.get('AGC_CONTAINER_FORCE_SOFTWARE') == '1':
                raise RuntimeError('formal admission cannot use Docker software-rendering fallback')

    def execute(case):
        wid, folder, experiments, run_id, root, boundary, cpuset, seeded = case
        log_path = folder / 'worker.log'
        row = {'worker_id': wid, 'run_id': run_id, 'px4_run_root': str(root) if root else None,
               'log_path': str(log_path), 'parameter_initial_state': seeded if wid is not None else baseline_seed,
               'returncode': None, 'cleanup': {}, 'boundary_ok': False}
        try:
            with log_path.open('x', encoding='utf-8') as log:
                command, env = build_worker_episode_cmd(
                    worker_id=wid, scene=scene, seed=seed, backend=backend, campaign=campaign,
                    run_id=run_id, px4_run_root=root, isolation_tier=isolation_tier, px4_build=px4_build,
                    step_mode=step_mode, sim_rtf=sim_rtf, timeout_s=timeout_s, obs_horizon_s=obs_horizon_s,
                    startup_delays=startup_delays,
                    boundary_path=boundary if host is not None else None,
                    docker_prefix=docker_prefix, container_name=f'{project}-worker-{wid}' if is_docker else None,
                    fidelity_preset=fidelity_preset, formal=formal)
                scope = None
                if is_docker:
                    env = docker_env
                    row['cleanup_backend'] = 'docker'
                else:
                    if cpuset and wid is not None:
                        command, env, scope, cleanup_backend, reason = isolation.prepare_worker_scope(
                            command, env, worker_id=wid, run_id=run_id, cpuset=cpuset, memory_max=memory_max)
                    else:
                        command, env, scope, cleanup_backend, reason = isolation.lifecycle_module().prepare_scope(
                            command, env, worker_id=wid, run_id=run_id)
                    row.update(cleanup_backend=cleanup_backend, cleanup_reason=reason)
                    if formal and cleanup_backend != 'scope':
                        raise RuntimeError(f'strict admission needs an owned cgroup v2 scope: {reason}')
                row['started_monotonic'] = time.monotonic()
                try:
                    watchdog = timeout_s + 180.0
                    if scope:
                        row['returncode'] = isolation.run_scope_command(command, env, scope, stdout=log,
                                                                        timeout=watchdog, evidence=row['cleanup'])
                    elif is_docker:
                        row['returncode'] = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                                           timeout=watchdog, check=False).returncode
                    else:
                        owner = {'AGC_ADMISSION_EXECUTION': secrets.token_hex(16)}
                        proc = subprocess.Popen(command, env={**env, **owner}, stdout=log,
                                                stderr=subprocess.STDOUT, start_new_session=True)
                        try:
                            row['returncode'] = proc.wait(timeout=watchdog)
                        finally:
                            row['cleanup'] = isolation.lifecycle_module().reap_process_group(
                                proc.pid, proc=proc, expected=owner)
                finally:
                    row['finished_monotonic'] = time.monotonic()
        except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
            row['run_error'] = str(exc)
        if formal:
            row.update(read_episode_evidence(experiments, campaign, run_id, scene=scene,
                                             seed=seed, obs_horizon_s=obs_horizon_s))
            if row['returncode'] != 0:
                row['hard_invariants_ok'] = False
            if wid is None and row.get('observed_px4_run_root') != str(px4_build):
                row['hard_invariants_ok'] = False
                row['evidence_errors'].append('frozen A requires the shared PX4 run root; runner did not verify it')
            if wid is None and (not canonical or baseline_seed != canonical['files']):
                row['hard_invariants_ok'] = False
                row['evidence_errors'].append('baseline parameters do not match the canonical snapshot; not overwritten')
            if wid is not None and row.get('observed_px4_run_root') != str(CONTAINER_PX4_ROOT if is_docker else root):
                row['hard_invariants_ok'] = False
                row['evidence_errors'].append('runner did not verify the expected private PX4 root')
            if wid is not None and (not canonical or not _files_match_seed(seeded['instances'], canonical)):
                row['hard_invariants_ok'] = False
                row['evidence_errors'].append('worker parameter initial state does not match canonical snapshot')
        if host is not None and cpuset is not None:
            try:
                row['runtime_boundary'], row['boundary_ok'] = _read_worker_boundary(
                    boundary, host, cpuset, memory_max, isolation_tier)
            except (OSError, KeyError, TypeError, ValueError) as exc:
                row['boundary_error'] = str(exc)
        return row

    docker_clean = False
    try:
        with ThreadPoolExecutor(max_workers=len(cases)) as pool:
            results = list(pool.map(execute, cases))
    finally:
        if docker_prefix:
            with (out_dir / 'compose.cleanup.log').open('x', encoding='utf-8') as log:
                docker_clean = _docker_cleanup(docker_prefix, project, docker_env, log)
    audit = (isolation.verify_px4_build_untouched(before, px4_build) if before is not None
             else {'ok': False, 'reason': 'no full PX4 build to audit'})
    shm_new = sorted(_snapshot_host_shm() - shm_before)
    cross_worker_ok = _pair_isolation_ok(results)
    for row in results:
        cleanup_ok = docker_clean if is_docker else row['cleanup'].get('confirmed') is True
        row['outer_cleanup_confirmed'] = cleanup_ok
        if row['worker_id'] is not None:
            row['px4_writable_ok'] = audit['ok'] is True and row['boundary_ok'] is True
            row['cross_worker_ok'] = cross_worker_ok and cleanup_ok and not shm_new
        if formal and (not cleanup_ok or shm_new):
            row['hard_invariants_ok'] = False
            row['evidence_errors'].append('worker cleanup or host /dev/shm residue check failed')
    return {'isolation_tier': isolation_tier, 'workers': results, 'px4_writable_isolation': audit,
            'host_shm_new': shm_new, 'all_rc_zero': all(r['returncode'] == 0 for r in results)}


def run_full_admission(*, plan: dict, tier: str, out_dir: Path, campaign: str, resource_plan,
                       memory_max: str, step_mode: str, timeout_s: float, obs_horizon_s: float,
                       px4_build: Path = DEFAULT_PX4_BUILD) -> dict:
    if (tier not in ADMISSION_TIERS or resource_plan.n_workers != 2 or resource_plan.sim_rtf <= 0
            or _number(obs_horizon_s, 0.001) is None):
        raise RuntimeError('full admission requires two SHM-isolated, CPU-bounded workers and a positive horizon')
    canonical_dir = out_dir / 'canonical_px4_seed'
    canonical = snapshot_canonical_seed(px4_build, canonical_dir)
    common = dict(scene=plan['scene'], seed=plan['seed'], backend='full', campaign=campaign,
                  canonical_seed_dir=canonical_dir, px4_build=px4_build, resource_plan=resource_plan,
                  memory_max=memory_max, step_mode=step_mode, sim_rtf=resource_plan.sim_rtf,
                  timeout_s=timeout_s, obs_horizon_s=obs_horizon_s, startup_delays=plan['startup_delays'], formal=True)
    rows = {'A': [], 'B': [], 'P': []}
    attempts = []
    for i, group in enumerate(plan['alternation'], 1):
        tag = f'{group}{i}'
        try:
            attempt = run_parallel_workers(workers=[None] if group == 'A' else [0],
                                           isolation_tier='baseline' if group == 'A' else tier,
                                           out_dir=out_dir / tag, group=tag, **common)
        except (OSError, ValueError, RuntimeError, ImportError) as exc:
            attempt = {'workers': [{'classification': 'infra', 'run_error': str(exc)}],
                       'px4_writable_isolation': {'ok': False, 'reason': str(exc)}}
        attempts.append({'group': group, **attempt})
        rows[group].extend(attempt['workers'])
    verdict = evaluate_admission_gates(a_runs=rows['A'], b_runs=rows['B'], visibility_floor=plan['visibility_floor'])
    if verdict['a_vs_b']['pass']:
        for i in range(plan['n_pairs']):
            tag = f'P{i + 1}'
            try:
                attempt = run_parallel_workers(workers=plan['workers'], isolation_tier=tier,
                                               out_dir=out_dir / tag, group=tag, **common)
            except (OSError, ValueError, RuntimeError, ImportError) as exc:
                attempt = {'workers': [{'classification': 'infra', 'run_error': str(exc)}],
                           'px4_writable_isolation': {'ok': False, 'reason': str(exc)}}
            attempts.append({'group': 'P', **attempt})
            rows['P'].extend(attempt['workers'])
        verdict = evaluate_admission_gates(a_runs=rows['A'], b_runs=rows['B'], p_runs=rows['P'],
                                           visibility_floor=plan['visibility_floor'])
        if len(rows['P']) != plan['n_pairs'] * len(plan['workers']):
            verdict['p_vs_b']['reasons'].append('parallel_run_count_mismatch')
            verdict['p_vs_b']['pass'] = verdict['admitted'] = False
    return {'mode': 'full-admission', 'isolation_tier': tier, 'plan_sha256': plan['sha256'],
            'fixed_conditions': {'scene': plan['scene'], 'seed': plan['seed'], 'step_mode': step_mode,
                                 'startup_delays': plan['startup_delays'], 'obs_horizon_s': obs_horizon_s,
                                 'timeout_s': timeout_s},
            'resources': {**asdict(resource_plan), 'memory_max': memory_max},
            'canonical_seed': canonical, 'attempts': attempts, **verdict}


def _publish_admission(out_dir: Path, report: dict) -> None:
    attempts = report.get('attempts', [])
    isolated = [a for a in attempts if a['group'] != 'A']
    audits = [a['px4_writable_isolation'] for a in isolated]
    _write_json(out_dir / 'px4_writable_isolation.json', {
        'ok': bool(audits and all(a['ok'] is True for a in audits)
                   and all(w.get('px4_writable_ok') is True for a in isolated for w in a['workers'])),
        'isolated_runs': [{'group': a['group'], 'host_audit': a['px4_writable_isolation'],
                           'worker_audits': [w.get('runtime_boundary', {}).get('px4_writable_isolation')
                                             for w in a['workers']]} for a in isolated],
        'baseline_runs': [a['px4_writable_isolation'] for a in attempts if a['group'] == 'A'],
    })
    _write_json(out_dir / 'admission_report.json', report)
    lines = ['# Multi-worker admission', '', f"Admitted: **{report['admitted']}**",
             f"Isolation: {report.get('isolation_tier', 'unavailable')}",
             f"Frozen plan SHA-256: `{report.get('plan_sha256', 'unavailable')}`", '']
    if report.get('preflight_error'):
        lines += [f"Preflight: {report['preflight_error']}", '']
    for key, name in (('a_vs_b', 'A/B'), ('p_vs_b', 'P/B')):
        result = report.get(key)
        lines += [f"## {name}: {'not run' if result is None else 'pass' if result['pass'] else 'fail'}"]
        if result:
            lines += [f'- {reason}' for reason in result['reasons']]
    for attempt in attempts:
        lines += ['', f"### {attempt['group']}"]
        for row in attempt['workers']:
            lines.append(f"- `{row.get('run_id', 'not started')}`: {row.get('classification', 'unknown')}, "
                         f"terminal={row.get('terminal_state')}, rc={row.get('returncode')}")
            for error in (row.get('run_error'), row.get('boundary_error'), *row.get('evidence_errors', [])):
                if error:
                    lines.append(f'  - {error}')
    with (out_dir / 'admission_report.md').open('x', encoding='utf-8') as fh:
        fh.write('\n'.join(lines) + '\n')


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--mode', choices=('smoke', 'full-admission'), default='smoke')
    ap.add_argument('--isolation', choices=ISOLATION_TIERS, default='auto')
    ap.add_argument('--probe', action='store_true')
    ap.add_argument('--plan', type=Path, default=DEFAULT_PLAN_YAML)
    ap.add_argument('--out-dir', type=Path, help='New evidence directory; never overwrite')
    ap.add_argument('--workers', help='Smoke worker IDs (default 0,1)')
    ap.add_argument('--scene', help='Smoke scene (formal mode reads the frozen plan)')
    ap.add_argument('--seed', type=int, help='Smoke seed (formal mode reads the frozen plan)')
    ap.add_argument('--backend', choices=('lightweight', 'full'))
    ap.add_argument('--campaign', default='multi-worker-admission')
    ap.add_argument('--step-mode', choices=('realtime', 'lockstep_sync'))
    ap.add_argument('--fidelity-preset', choices=(*FIDELITY_PRESETS, COMPAT_FIDELITY_PRESET),
                    help='Headless smoke only; full-admission retains the frozen configuration')
    ap.add_argument('--sim-rtf', default='auto')
    ap.add_argument('--timeout', type=float, default=150.0)
    ap.add_argument('--obs-horizon-s', type=float,
                    help='Simulated observation horizon (default 60 s for formal mode, off for smoke)')
    ap.add_argument('--cores-per-worker', type=int, default=4)
    ap.add_argument('--memory-max', default=isolation.DEFAULT_MEMORY_MAX)
    args = ap.parse_args(argv)
    formal = args.mode == 'full-admission'
    if formal and args.fidelity_preset is not None:
        ap.error('frozen full-admission does not accept --fidelity-preset')
    try:
        profile = resolve_fidelity_preset(args.fidelity_preset, backend=args.backend, step_mode=args.step_mode,
                                          headless=True if args.fidelity_preset is None else None,
                                          default_backend='full')
        if not profile['headless']:
            raise ValueError('worker smoke requires a headless fidelity preset')
    except ValueError as exc:
        ap.error(str(exc))
    args.backend, args.step_mode = profile['backend'], profile['step_mode']
    if args.obs_horizon_s is None:
        args.obs_horizon_s = DEFAULT_ADMISSION_OBS_HORIZON_S if formal else 0.0
    if args.probe:
        try:
            tier, detail = select_isolation_tier(args.isolation, admission=formal)
        except RuntimeError as exc:
            print(json.dumps({'selected_tier': None, 'detail': str(exc)}))
            return 1
        print(json.dumps({'selected_tier': tier, 'detail': detail, 'admitted': False}))
        return 0
    if (re.fullmatch(r'[A-Za-z0-9_-]{1,64}', args.campaign) is None or args.campaign == 'mission-eval'
            or _number(args.timeout, 0.001) is None or _number(args.obs_horizon_s) is None):
        ap.error('invalid campaign, timeout, or observation horizon')
    if formal and (args.backend != 'full' or any(x is not None for x in (args.scene, args.seed, args.workers))):
        ap.error('full-admission requires full backend and reads scene, seed, and workers only from the frozen plan')
    if args.scene is not None and re.fullmatch('[A-Za-z0-9_-]{1,40}', args.scene) is None:
        ap.error('smoke scene must be a single scene ID')
    out = (args.out_dir or ROOT / 'experiments' / args.campaign / f'admission-{uuid.uuid4().hex}').resolve()
    try:
        out.mkdir(parents=True)
    except OSError as exc:
        ap.error(str(exc))
    plan = None
    tier = None
    try:
        if formal:
            plan = load_frozen_plan(args.plan)
        tier, _ = select_isolation_tier(args.isolation, admission=formal)
        if formal:
            with (ROOT / 'src/agc_task/config/scenarios.yaml').open(encoding='utf-8') as fh:
                scenes = yaml.safe_load(fh)['scenes']
            scenario = scenes.get(plan['scene'], {})
            if scenario.get('expected_terminal') != 'CAPTURE_CONFIRMED':
                raise RuntimeError(f"frozen scene {plan['scene']!r} is not registered for CAPTURE_CONFIRMED")
        if tier == 'unshare' and any(p.is_relative_to('/tmp') for p in (ROOT, out, DEFAULT_PX4_BUILD.resolve())):
            raise ValueError('workspace, PX4 build, and --out-dir must be outside the private /tmp mountpoint')
        isolation.memory_limit_bytes(args.memory_max)
        workers = plan['workers'] if formal else [int(w) for w in (args.workers or '0,1').split(',')]
        for wid in workers:
            isolation.worker_ports(wid)
        resources = isolation.plan_worker_resources(isolation.available_physical_cpus(), len(workers),
                                                    args.cores_per_worker, sim_rtf=args.sim_rtf)
        if args.step_mode == 'realtime' and resources.sim_rtf == 0:
            raise ValueError('realtime does not support sim_rtf=0')
        if formal:
            report = run_full_admission(plan=plan, tier=tier, out_dir=out, campaign=args.campaign,
                                        resource_plan=resources, memory_max=args.memory_max,
                                        step_mode=args.step_mode, timeout_s=args.timeout,
                                        obs_horizon_s=args.obs_horizon_s)
        else:
            canonical = out / 'canonical_px4_seed'
            if args.backend == 'full':
                snapshot_canonical_seed(DEFAULT_PX4_BUILD, canonical)
            report = run_parallel_workers(
                workers=workers, scene=args.scene or DEFAULT_SCENE, seed=args.seed or 0,
                backend=args.backend, campaign=args.campaign, out_dir=out / 'pair', isolation_tier=tier,
                canonical_seed_dir=canonical if args.backend == 'full' else None, step_mode=args.step_mode,
                sim_rtf=resources.sim_rtf, timeout_s=args.timeout, obs_horizon_s=args.obs_horizon_s,
                resource_plan=resources, memory_max=args.memory_max, fidelity_preset=args.fidelity_preset)
    except (OSError, ValueError, RuntimeError, TypeError, KeyError, ImportError, yaml.YAMLError) as exc:
        report = {'preflight_error': str(exc), 'isolation_tier': tier,
                  'plan_sha256': plan['sha256'] if plan else None}
    if formal:
        report.setdefault('admitted', False)
        _publish_admission(out, report)
        path = out / 'admission_report.json'
        ok = report['admitted']
    else:
        path = out / 'admission_pair_summary.json'
        report['admitted'] = False
        _write_json(path, report)
        ok = report.get('all_rc_zero', False) and (
            args.backend == 'lightweight' or report['px4_writable_isolation']['ok'])
    print(json.dumps({'report_path': str(path), 'admitted': report['admitted'],
                      'error': report.get('preflight_error')}, ensure_ascii=False))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
