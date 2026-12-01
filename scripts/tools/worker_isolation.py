#!/usr/bin/env python3
"""Multi-worker namespace/container isolation, PX4 ro-guard, and writable-isolation audit.

Provides:
1. Rootless `unshare -Urnm` wrapper mounting private tmpfs `/dev/shm` and `/tmp`, plus
   optional read-only bind mounts for shared `toolchain/PX4-Autopilot/build/px4_sitl_default`.
2. Deterministic per-worker port allocation (`agent0_port`, `agent1_port`, `discovery_port`,
   `discovery_server_id`) and DDS environment configuration preserving 16 MB FastDDS SHM
   when `/dev/shm` is isolated (mount ns or container) and cleanly degrading to loopback
   UDPv4 Discovery Server when running on an unisolated host.
3. Shared PX4 build sha256 + `log/` snapshot/verification (`px4_writable_isolation.json`)
   and per-worker `instance_0/1/3` canonical parameter seeding.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import time


DEFAULT_MEMORY_MAX = '8G'


@dataclass(frozen=True)
class WorkerResourcePlan:
    cpusets: tuple[str, ...]
    reserved_cpus: tuple[int, ...]
    sim_rtf: float

    @property
    def n_workers(self) -> int:
        return len(self.cpusets)


def _parse_cpu_list(value: str) -> tuple[int, ...]:
    cpus = []
    for item in value.strip().split(','):
        if re.fullmatch(r'[0-9]+(?:-[0-9]+)?', item) is None:
            raise ValueError(f'invalid Linux CPU list: {value!r}')
        start, _, end = item.partition('-')
        lo, hi = int(start), int(end or start)
        if hi < lo:
            raise ValueError(f'invalid Linux CPU range: {item!r}')
        cpus.extend(range(lo, hi + 1))
    return tuple(cpus)


def _format_cpu_list(cpus: Sequence[int]) -> str:
    spans: list[list[int]] = []
    for cpu in cpus:
        if spans and spans[-1][1] + 1 == cpu:
            spans[-1][1] = cpu
        else:
            spans.append([cpu, cpu])
    return ','.join(str(lo) if lo == hi else f'{lo}-{hi}' for lo, hi in spans)


def available_physical_cpus() -> tuple[int, ...]:
    """Choose one allowed logical CPU per actual SMT sibling set, respecting host affinity."""
    allowed = os.sched_getaffinity(0)
    used = set()
    selected = []
    for cpu in sorted(allowed):
        if cpu in used:
            continue
        path = Path(f'/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list')
        siblings = set(_parse_cpu_list(path.read_text()))
        if cpu not in siblings or siblings & used:
            raise RuntimeError(f'inconsistent CPU sibling topology for CPU {cpu}')
        used.update(siblings)
        selected.append(cpu)
    return tuple(selected)


def plan_worker_resources(physical_cores: int | Sequence[int], n_workers: int | None = None,
                          cores_per_worker: int = 4, *, sim_rtf: str | float = 'auto') -> WorkerResourcePlan:
    """Partition distinct physical CPUs, leaving any surplus to the host and GPU driver."""
    if type(physical_cores) is int:
        cpus = tuple(range(physical_cores))
    elif isinstance(physical_cores, Sequence) and not isinstance(physical_cores, (str, bytes)):
        cpus = tuple(physical_cores)
    else:
        raise ValueError('physical_cores must be a core count or distinct Linux CPU IDs')
    if (not cpus or any(type(cpu) is not int or cpu < 0 for cpu in cpus)
            or len(set(cpus)) != len(cpus) or type(cores_per_worker) is not int or cores_per_worker < 1):
        raise ValueError('invalid CPU topology or cores_per_worker')
    cpus = tuple(sorted(cpus))
    if n_workers is None:
        n_workers = min(4, max(1, len(cpus) // cores_per_worker))
    if type(n_workers) is not int or not 1 <= n_workers <= 4:
        raise ValueError('n_workers must be in [1, 4]')
    width = min(cores_per_worker, len(cpus))
    if width * n_workers > len(cpus):
        raise ValueError('insufficient distinct physical cores for requested workers')
    try:
        cap = min(6.0, max(2.0, 1.5 * width / 2)) if sim_rtf == 'auto' else float(sim_rtf)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'invalid sim_rtf: {sim_rtf!r}') from exc
    if isinstance(sim_rtf, bool) or not math.isfinite(cap) or not (0 <= cap <= 15):
        raise ValueError('sim_rtf must be finite and in [0, 15]')
    if n_workers > 1 and cap == 0:
        raise ValueError('unbounded sim_rtf=0 is not permitted for multiple workers')
    return WorkerResourcePlan(tuple(_format_cpu_list(cpus[i*width:(i+1)*width])
                                    for i in range(n_workers)), cpus[n_workers*width:], cap)


def memory_limit_bytes(memory_max: str) -> int:
    if not isinstance(memory_max, str) or re.fullmatch(r'[1-9][0-9]*[KMGT]?', memory_max) is None:
        raise ValueError('MemoryMax must be positive bytes or an integer with K/M/G/T suffix')
    return (int(memory_max[:-1]) * 1024 ** ('KMGT'.index(memory_max[-1]) + 1)
            if memory_max[-1] in 'KMGT' else int(memory_max))


def prepare_worker_scope(argv, env, *, worker_id, run_id, cpuset, memory_max=DEFAULT_MEMORY_MAX):
    """Reuse demo ownership/cleanup. If no user bus, taskset is CPU-only and non-admission."""
    cpus = _parse_cpu_list(cpuset)
    if tuple(sorted(set(cpus))) != cpus:
        raise ValueError('worker CPU list must be ascending and non-overlapping')
    memory_limit_bytes(memory_max)
    common = lifecycle_module()
    child_env = dict(env)
    child_env.pop('AGC_RUN_MEMORY_MAX', None)
    command, child_env, scope, backend, reason = common.prepare_scope(
        argv, child_env, worker_id=worker_id, run_id=run_id)
    if scope:
        if not Path('/sys/fs/cgroup/cgroup.controllers').is_file():
            raise RuntimeError('worker resource limits require cgroup v2')
        # common owns the command layout and identity (do not create a second scope).
        sep = command.index('--')
        command[sep:sep] = ['-p', f'AllowedCPUs={cpuset}', '-p', f'MemoryMax={memory_max}']
        return command, child_env, scope, backend, reason
    if not shutil.which('taskset'):
        raise RuntimeError(f'no user scope or taskset: {reason}')
    return ['taskset', '-c', cpuset, *command], child_env, None, 'taskset', f'{reason}; CPU-only, no MemoryMax'


def lifecycle_module():
    """Share the demo lifecycle without requiring caller-specific PYTHONPATH."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'demo'))
    import common
    return common


def run_scope_command(command, env, identity, *, stdout=None, timeout=None, evidence=None):
    """Wait for the outer worker, then reap its scope from the host namespace.

 `timeout` is an independent hard deadline owned by the caller (not the wrapped run's
 own budget). On expiry the registered scope is still reaped and `124` is returned;
 `evidence` records the hard-timeout fact plus the cleanup result.
    """
    common = lifecycle_module()
    proc = subprocess.Popen(command, env=env, stdout=stdout, stderr=subprocess.STDOUT if stdout else None,
                            start_new_session=True)
    hard_timeout = False
    try:
        try:
            returncode = proc.wait() if timeout is None else proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            hard_timeout = True
            returncode = 124
    finally:
        result = common.reap_scope(identity, proc=proc)
        if evidence is not None:
            evidence.update(result)
            if hard_timeout:
                evidence.update(hard_timeout=True, hard_timeout_s=timeout)
        if not result['confirmed']:
            print('[runtime] scope cleanup unconfirmed: %s: %s' % (
                identity['scope_unit'], result.get('error')), file=sys.stderr)
    if not result['confirmed']:
        return 3
    return returncode


def namespace_mount_evidence() -> dict:
    mounts = {}
    for line in Path('/proc/self/mountinfo').read_text().splitlines():
        left, _, right = line.partition(' - ')
        fields = left.split()
        if fields[4] in ('/dev/shm', '/tmp'):
            mounts[fields[4]] = {'device': fields[2], 'type': right.split()[0]}
    return {**{f'{ns}_ns': os.readlink(f'/proc/self/ns/{ns}') for ns in ('net', 'mnt', 'ipc')},
            'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(), 'mounts': mounts}


def capture_worker_boundary(px4_build: Path) -> dict:
    """Read the current Linux namespace, mounts and effective cgroup limits."""
    controllers = Path('/sys/fs/cgroup')
    relative = next((line[3:] for line in Path('/proc/self/cgroup').read_text().splitlines()
                     if line.startswith('0::')), None)
    if relative is None:
        raise RuntimeError('worker requires cgroup v2')
    cgroup = controllers / relative.lstrip('/')
    return {
        **namespace_mount_evidence(),
        'px4_read_only': bool(os.statvfs(px4_build).f_flag & os.ST_RDONLY),
        'px4_binary_sha256': _sha256_file(px4_build / 'bin' / 'px4'),
        'cpus': sorted(os.sched_getaffinity(0)),
        'memory_max': (cgroup / 'memory.max').read_text().strip(),
    }


def run_with_boundary_evidence(argv: list[str]) -> int:
    """Record measured child boundary/audit from inside unshare or the container."""
    parser = argparse.ArgumentParser(description='Internal worker boundary recorder')
    parser.add_argument('output', type=Path)
    parser.add_argument('px4_build', type=Path)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    before = snapshot_px4_build(args.px4_build)
    result = {'boundary': capture_worker_boundary(args.px4_build)}
    result['episode_started_monotonic'] = time.monotonic_ns()
    try:
        return subprocess.run(args.command, check=False).returncode
    finally:
        result['episode_finished_monotonic'] = time.monotonic_ns()
        result['px4_writable_isolation'] = verify_px4_build_untouched(before, args.px4_build)
        with args.output.open('x', encoding='utf-8') as fh:
            json.dump(result, fh, ensure_ascii=False, indent=2)


ENV_SHM_ISOLATED = 'AGC_WORKER_SHM_ISOLATED'
DEFAULT_SHM_SIZE = '2G'
DEFAULT_TMP_SIZE = '512M'
APPARMOR_UNSHARE = Path('/usr/local/libexec/agc/unshare')

BASE_AGENT0_PORT = 8888
BASE_AGENT1_PORT = 8889
BASE_DISCOVERY_PORT = 11811
WORKER_PORT_STRIDE = 10

PX4_AUDITED_FILES = (
    'parameters.bson',
    'parameters_backup.bson',
    'dataman',
    'etc/init.d-posix/px4-rc.params',
)

_TRUTHY = {'1', 'true', 'yes', 'on'}
_FALSY = {'0', 'false', 'no', 'off'}


def in_container() -> bool:
    """Return True when running inside a container with its own `/dev/shm` mount."""
    return Path('/.dockerenv').exists() or Path('/run/.containerenv').exists()


def is_shm_isolated(env: dict[str, str] | None = None) -> bool:
    """Return True if the worker runs with an isolated `/dev/shm` (mount ns or container)."""
    source = os.environ if env is None else env
    raw = str(source.get(ENV_SHM_ISOLATED, '')).strip().lower()
    if raw in _TRUTHY:
        return True
    if raw in _FALSY:
        return False
    return in_container()


def worker_ports(worker_id: int | str) -> dict[str, int]:
    """Deterministic, non-overlapping per-worker uXRCE-DDS and Discovery Server ports."""
    try:
        wid = int(worker_id)
    except (TypeError, ValueError) as exc:
        raise ValueError('worker_id must be a non-negative integer, got %r' % (worker_id,)) from exc
    if wid < 0 or wid > 200:
        raise ValueError('worker_id out of range [0, 200]: %d' % wid)
    offset = wid * WORKER_PORT_STRIDE
    return {
        'worker_id': wid,
        'agent0_port': BASE_AGENT0_PORT + offset,
        'agent1_port': BASE_AGENT1_PORT + offset,
        'discovery_port': BASE_DISCOVERY_PORT + offset,
        'discovery_server_id': wid,
    }


def build_unshare_command(
    inner_argv: list[str],
    worker_id: int | str,
    *,
    shm_size: str = DEFAULT_SHM_SIZE,
    tmp_size: str = DEFAULT_TMP_SIZE,
    private_tmp: bool = True,
    ro_bind_dirs: list[str | Path] | None = None,
    extra_setup: str = '',
) -> list[str]:
    """Build an `unshare -Urnm` command mounting private tmpfs `/dev/shm` and `/tmp`.

    When `ro_bind_dirs` is given (e.g. shared PX4 build directory), bind-mounts each
    directory read-only inside the worker's mount namespace so the kernel enforces
    zero writes to shared build artifacts.
    Never deletes or touches host `/dev/shm/fastrtps_*`; exiting the mount namespace
    automatically reclaims the private tmpfs with zero host residue.
    """
    if not inner_argv:
        raise ValueError('inner_argv must not be empty')
    quoted = ' '.join(shlex.quote(str(arg)) for arg in inner_argv)
    lines = [
        'set -e',
        'mount -t tmpfs -o mode=1777,size=%s tmpfs /dev/shm' % shlex.quote(shm_size),
        'ip link set lo up',
        'export %s=1' % ENV_SHM_ISOLATED,
    ]
    if private_tmp:
        lines.extend([
            'mount -t tmpfs -o mode=1777,size=%s tmpfs /tmp' % shlex.quote(tmp_size),
            'export TMPDIR=/tmp',
        ])
    for path in (ro_bind_dirs or []):
        qpath = shlex.quote(str(Path(path).resolve()))
        lines.append('mount --bind %s %s' % (qpath, qpath))
        lines.append('mount -o remount,ro,bind %s' % qpath)
    if extra_setup:
        lines.append(extra_setup)
    lines.append('exec %s' % quoted)
    script = '\n'.join(lines) + '\n'
    return [_unshare_executable(), '-Urnm', 'bash', '-c', script, 'agc-worker-%s' % worker_id]


def _unshare_executable() -> str:
    # The optional AppArmor profile attaches to a dedicated, administrator-owned executable.
    # Prefer it only as a fallback when the host restricts creation of user namespaces.
    restriction = Path('/proc/sys/kernel/apparmor_restrict_unprivileged_userns')
    try:
        if restriction.read_text().strip() == '1' and APPARMOR_UNSHARE.is_file():
            return str(APPARMOR_UNSHARE)
    except OSError:
        pass
    return 'unshare'


def apply_worker_dds_env(
    env: dict[str, str],
    worker_id: int | str,
    dds_module,
    *,
    shm_isolated: bool | None = None,
    tmpdir: str | None = None,
    discovery_port: int | None = None,
    server_id: int | None = None,
    policy: str | None = None,
) -> tuple[str, str | None]:
    """Configure DDS transport env for a worker, preserving SHM when `/dev/shm` is isolated.

    Returns `(resolved_policy, warning_or_none)`.
    """
    isolated = is_shm_isolated(env) if shm_isolated is None else bool(shm_isolated)
    resolved_policy = dds_module.resolve(policy)

    if resolved_policy == 'discovery-server' and discovery_port is None:
        try:
            ports = worker_ports(worker_id)
            discovery_port = ports['discovery_port']
            if server_id is None:
                server_id = ports['discovery_server_id']
        except ValueError:
            pass

    resolved = dds_module.apply(
        env,
        policy=resolved_policy,
        tmpdir=tmpdir,
        discovery_port=discovery_port,
        server_id=server_id,
        enable_shm=isolated,
    )
    env['AGC_WORKER_ID'] = str(worker_id)
    env['GZ_PARTITION'] = 'agc_w_%s' % worker_id
    env['ROS_DOMAIN_ID'] = '0'

    if isolated:
        env[ENV_SHM_ISOLATED] = '1'
        return resolved, None

    if resolved == 'discovery-server':
        warning = (
            'worker %s running without isolated /dev/shm: Discovery Server using loopback '
            'UDPv4-only profile on port %s (SHM disabled to prevent cross-worker /dev/shm '
            'collision); use unshare or container isolation to restore FastDDS SHM'
            % (worker_id, discovery_port)
        )
        return resolved, warning

    # Unisolated host fallback: disable SHM to avoid cross-worker `/dev/shm` collision,
    # and explicitly drop any SHM-only XML profile so FastDDS does not see conflicting
    # `<useBuiltinTransports>false</useBuiltinTransports>` alongside `UDPv4`.
    env.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    env['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'
    warning = (
        'worker %s running without isolated /dev/shm: degraded to UDPv4; '
        'wrap with scripts/tools/worker_isolation.py (private tmpfs /dev/shm) '
        'or container isolation to restore FastDDS SHM' % worker_id
    )
    return resolved, warning


def _sha256_file(path: Path) -> str | None:
    if not path.is_file():
        return None
    h = hashlib.sha256()
    with path.open('rb') as fh:
        for chunk in iter(lambda: fh.read(65536), b''):
            h.update(chunk)
    return h.hexdigest()


def _dir_log_summary(directory: Path) -> dict:
    if not directory.is_dir():
        return {'exists': False, 'file_count': 0, 'latest_mtime': None}
    count = 0
    latest = None
    for entry in directory.rglob('*'):
        if entry.is_file():
            count += 1
            mt = entry.stat().st_mtime
            if latest is None or mt > latest:
                latest = mt
    return {'exists': True, 'file_count': count, 'latest_mtime': latest}


def snapshot_px4_build(px4_build: str | Path) -> dict:
    """Capture sha256 + `log/` file count/mtime snapshot of shared PX4 build directory."""
    root = Path(px4_build)
    files = {}
    for rel in PX4_AUDITED_FILES:
        p = root / rel
        files[rel] = {
            'exists': p.is_file(),
            'sha256': _sha256_file(p),
            'size': p.stat().st_size if p.is_file() else None,
        }
    return {
        'px4_build': str(root),
        'files': files,
        'log': _dir_log_summary(root / 'log'),
        'rootfs_log': _dir_log_summary(root / 'rootfs' / 'log'),
    }


def verify_px4_build_untouched(before: dict, px4_build: str | Path) -> dict:
    """Compare shared PX4 build against pre-run snapshot (`px4_writable_isolation.json`)."""
    after = snapshot_px4_build(px4_build)
    changed_files = []
    for rel in PX4_AUDITED_FILES:
        b = before.get('files', {}).get(rel, {})
        a = after.get('files', {}).get(rel, {})
        if b.get('sha256') != a.get('sha256') or b.get('exists') != a.get('exists'):
            changed_files.append({
                'file': rel,
                'before_sha256': b.get('sha256'),
                'after_sha256': a.get('sha256'),
            })
    log_changed = []
    for key in ('log', 'rootfs_log'):
        b_log = before.get(key, {})
        a_log = after.get(key, {})
        if (a_log.get('file_count', 0) > b_log.get('file_count', 0)
                or (a_log.get('latest_mtime') is not None
                    and b_log.get('latest_mtime') is not None
                    and a_log['latest_mtime'] > b_log['latest_mtime'])
                or (b_log.get('latest_mtime') is None and a_log.get('latest_mtime') is not None)):
            log_changed.append({'dir': key, 'before': b_log, 'after': a_log})
    return {
        'ok': (not changed_files) and (not log_changed),
        'changed_files': changed_files,
        'log_changed': log_changed,
        'before': before,
        'after': after,
    }


def prepare_worker_px4_run_root(
    px4_run_root: str | Path,
    px4_build: str | Path,
    *,
    canonical_seed_dir: str | Path | None = None,
    instances: tuple[int, ...] = (0, 1, 3),
    reset: bool = True,
) -> dict:
    """Prepare isolated writable PX4 run root seeded from canonical parameters snapshot.

    Never writes back to `px4_build`. Returns initial parameter sha256 records.
    """
    root = Path(px4_run_root)
    build = Path(px4_build)
    seed_src = Path(canonical_seed_dir) if canonical_seed_dir is not None else build
    root.mkdir(parents=True, exist_ok=True)

    etc_dst = root / 'etc'
    if reset and etc_dst.exists():
        shutil.rmtree(etc_dst)
    if not etc_dst.exists() and (build / 'etc').is_dir():
        shutil.copytree(build / 'etc', etc_dst)

    seeded_hashes = {}
    for inst in instances:
        inst_dir = root / ('instance_%d' % inst)
        if reset and inst_dir.exists():
            shutil.rmtree(inst_dir)
        inst_dir.mkdir(parents=True, exist_ok=True)
        inst_hashes = {}
        for name in ('parameters.bson', 'parameters_backup.bson'):
            src = seed_src / name
            dst = inst_dir / name
            if src.is_file():
                shutil.copy2(src, dst)
                inst_hashes[name] = _sha256_file(dst)
        seeded_hashes['instance_%d' % inst] = inst_hashes
    return {
        'px4_run_root': str(root),
        'canonical_seed_dir': str(seed_src),
        'instances': seeded_hashes,
    }


def probe_unshare_capability(*, private_tmp: bool = True) -> tuple[bool, str]:
    """Probe whether unprivileged `unshare -Urnm` + tmpfs `/dev/shm` works on this host."""
    cmd = build_unshare_command(
        ['bash', '-c', 'test -w /dev/shm' + (' && test -w /tmp' if private_tmp else '')],
        worker_id='probe',
        shm_size='16M',
        tmp_size='16M',
        private_tmp=private_tmp,
    )
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, 'unshare probe failed: %s' % exc
    if res.returncode == 0:
        return True, 'unshare -Urnm with private tmpfs /dev/shm%s is available' % (
            ' and /tmp' if private_tmp else '')
    stderr = (res.stderr or res.stdout or '').strip()
    hint = ''
    apparmor_sysctl = Path('/proc/sys/kernel/apparmor_restrict_unprivileged_userns')
    try:
        if apparmor_sysctl.is_file() and apparmor_sysctl.read_text().strip() == '1':
            hint = (
                ' (host sets kernel.apparmor_restrict_unprivileged_userns=1; '
                'use container isolation or grant an AppArmor userns profile)'
            )
    except OSError:
        pass
    return False, '%s%s' % (stderr or 'unshare exited %d' % res.returncode, hint)


def probe_docker_capability() -> tuple[bool, str]:
    """Probe whether Docker CLI and daemon are available for containerized multi-worker."""
    docker_bin = shutil.which('docker')
    if not docker_bin:
        return False, 'docker CLI not installed on this host'
    try:
        res = subprocess.run(
            [docker_bin, 'info', '--format', '{{.ServerVersion}}'],
            capture_output=True, text=True, timeout=5,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, 'docker probe failed: %s' % exc
    if res.returncode != 0:
        return False, (res.stderr or res.stdout or 'docker info exited %d' % res.returncode).strip()
    try:
        compose = subprocess.run([docker_bin, 'compose', 'version'], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, f'Docker Compose probe failed: {exc}'
    if compose.returncode != 0:
        return False, (compose.stderr or compose.stdout or 'Docker Compose unavailable').strip()
    return True, 'Docker daemon %s; %s' % (res.stdout.strip() or 'unknown', compose.stdout.strip())


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ['--boundary-evidence']:
        return run_with_boundary_evidence(argv[1:])
    ap = argparse.ArgumentParser(
        description='Run a worker command inside an isolated net+mount namespace with private /dev/shm')
    ap.add_argument('--probe', action='store_true',
                    help='Probe unshare -Urnm + private /dev/shm and docker capabilities and exit')
    ap.add_argument('--worker-id', default='0', help='Worker identifier')
    ap.add_argument('--cpuset', help='Pin the owned outer scope (or CPU-only taskset fallback)')
    ap.add_argument('--memory-max', default=DEFAULT_MEMORY_MAX, help='Scope MemoryMax when --cpuset is set')
    ap.add_argument('--shm-size', default=DEFAULT_SHM_SIZE, help='Private /dev/shm tmpfs size')
    ap.add_argument('--tmp-size', default=DEFAULT_TMP_SIZE, help='Private /tmp tmpfs size')
    ap.add_argument('--ro-bind', action='append', default=[],
                    help='Directory to bind-mount read-only inside mount ns (repeatable)')
    ap.add_argument('cmd', nargs=argparse.REMAINDER, help='Command to run after --')
    args = ap.parse_args(argv)

    if args.probe:
        ok, msg = probe_unshare_capability()
        dok, dmsg = probe_docker_capability()
        print(msg)
        print(dmsg)
        return 0 if (ok or dok) else 1

    inner = list(args.cmd)
    if inner and inner[0] == '--':
        inner = inner[1:]
    if not inner:
        ap.error('missing command (pass `-- <cmd...>`)')

    wrapped = build_unshare_command(
        inner,
        worker_id=args.worker_id,
        shm_size=args.shm_size,
        tmp_size=args.tmp_size,
        ro_bind_dirs=args.ro_bind,
    )
    common = lifecycle_module()
    try:
        env = dict(os.environ, AGC_WORKER_ID=args.worker_id)
        if common.inherited_scope(env):
            if args.cpuset:
                raise RuntimeError('cannot apply new worker limits inside an existing owned scope')
            os.execvpe(wrapped[0], wrapped, env)
        if args.cpuset:
            wrapped, env, scope, backend, reason = prepare_worker_scope(
                wrapped, env, worker_id=args.worker_id, run_id='worker',
                cpuset=args.cpuset, memory_max=args.memory_max)
        else:
            wrapped, env, scope, backend, reason = common.prepare_scope(
                wrapped, env, worker_id=args.worker_id, run_id='worker')
        if scope:
            return run_scope_command(wrapped, env, scope)
        print(f'[worker] WARN fallback {backend}: {reason}', file=sys.stderr)
        os.execvpe(wrapped[0], wrapped, env)
    except (OSError, RuntimeError, ValueError) as exc:
        ap.error(str(exc))
    return 127


if __name__ == '__main__':
    sys.exit(main())
