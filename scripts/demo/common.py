#!/usr/bin/env python3
"""run_demo 的共享底层：进程组 / 运行状态文件 / 人话错误 / 证据落点。

定位：[实验产物规范](../../docs/conventions/实验产物规范.md#demo) 的**薄封装**基础层。
本模块只提供四类机械能力，**不含**任何启动编排 / launch 参数语义 / 任务状态解释：

 1. **运行状态文件**（`experiments/demo/.run/`）—— 让 `stop` 能在**另一个终端**里按
 PID / PGID 找到并回收本次启动，而不靠 `pkill -f`（[整链排障速查](../../docs/conventions/整链排障速查.md#0-三条环境铁律)）。
 2. **进程组回收** —— SIGINT（优雅）→ 轮询 → SIGKILL（清理游离子进程）→ 轮询确认。
 供[共享执行层](../lib/simulation.py) 和外部 `stop` 使用：只回收本 run 的进程组
 （`start_new_session=True`），不按裸名匹配、不杀其它会话。
 3. **人话错误** —— 统一的 `[run_demo] 错误：…` + 建议行，绝不把 Python 栈丢给使用者。
 4. **证据落点** —— `experiments/demo/<timestamp>/`（实验产物规范 campaign=demo）。

不做：不 source 环境（由 `run_demo.sh` 负责）、不写 `/agc/ground/cmd_vel`、不写模型位姿
（[唯一执行口](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#execution-port)）。
"""

import json
import os
import re
import select
import shutil
import signal
import stat
import sys
import socket
import subprocess
import time
import uuid

# 项目根**自定位**（2026-10-31 ，裁定 A）：
# 原来写死 `/home/chen/AGC` —— 在别处 clone 后跑 `run_demo.sh` 会操作**原仓库**
# （实测：克隆目录 `doctor` 误报 PASS 14/14、产物落原仓库、启动的是原仓库的仿真）。
# 本文件在 `<ROOT>/scripts/demo/common.py`，故上溯三级即为项目根。
# `start.py` 已把 `agc_root:=common.ROOT` 显式透传给 launch → 修这一处，整链即用克隆自己的根。
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
DEMO_ROOT = os.path.join(ROOT, 'experiments', 'demo')
STATE_DIR = os.path.join(DEMO_ROOT, '.run')
CURRENT_JSON = os.path.join(STATE_DIR, 'current.json')
PIDS_FILE = os.path.join(STATE_DIR, 'pids')
LOCK_FILE = os.path.join(STATE_DIR, 'instance.lock')

# 主场景口径（用户 2026-10-29 裁定； 验收口径）——**脚本固定**，不对外暴露。
DEFAULT_SCENE = 'custom'
DEFAULT_MAP = 'yard'
DEFAULT_BACKEND = 'full'
DEFAULT_SEED = 0
# 观测指向臂的**实际生效值**（仅供展示 / 记录，**不**作为 launch 参数传递）。
#
# 2026-11-04 修正：`observe_yaw_mode` 的 launch 参数已清退（对照臂结档），
# 现只有「场景覆盖 > `air.yaml` 配置文件」两级，**没有** run 级 CLI 覆盖口。
# 默认配置 `custom` 在 `scenarios.yaml` 设为 `track`（机头对准 `/agc/targets` 感知航迹，
# **非** oracle）；`air.yaml` 缺省 `velocity`。
# ⚠ 此前 demo 仍传 `observe_yaw_mode:=target`，而 ros2 launch 对**未声明**的
# `name:=value` 是**静默忽略**（实测：加 `totally_bogus:=1` 也不报错），
# 故产物里报告的 `target` 与实际生效的 `track` **不一致**。本值改为如实反映实际生效档。
DEFAULT_OBSERVE_YAW_MODE = 'track'

WORLD_SDF = os.path.join(ROOT, 'install', 'agc_sim', 'share', 'agc_sim', 'worlds', 'agc_world.sdf')
GZ_PLUGIN_DIR = os.path.join(ROOT, 'install', 'agc_sim', 'lib')

# 进程组回收时间预算（与 episode_runner 的同名常量口径一致：优雅 → 强杀各一段）。
REAP_SIGINT_S = 12.0
REAP_SIGKILL_S = 6.0


_SCOPE_UNIT = re.compile(r'agc-w(?:[0-9]{1,3}|single)-[A-Za-z0-9_-]{1,96}-[a-f0-9]{32}\.scope\Z')
_AGC_CGROUP_SCOPE = re.compile(r'agc-w(?:[0-9]{1,3}|single)-[A-Za-z0-9_-]+\.scope\Z')
_SCOPE_OWNER = re.compile(r'AGC run ownership [a-f0-9]{32}\Z')
_SCOPE_ENV = 'AGC_INTERNAL_USER_SCOPE'
_SCOPE_PROPERTIES = ('-p', 'KillSignal=SIGINT', '-p', 'TimeoutStopSec=12s',
                     '-p', 'SendSIGKILL=yes')


def _user_systemd(argv, *, timeout):
    return subprocess.run(argv, capture_output=True, text=True, timeout=timeout,
                          env=dict(os.environ, LC_ALL='C'))


def _scope_limits(env):
    limits = []
    for key, prop, pattern in (
        ('AGC_RUN_MEMORY_MAX', 'MemoryMax', r'[1-9][0-9]*[KMGT]?'),
        ('AGC_RUN_CPU_QUOTA', 'CPUQuota', r'[1-9][0-9]*%'),
    ):
        if value := env.get(key):
            if not re.fullmatch(pattern, value):
                raise ValueError(f'{key} has an invalid value: {value!r}')
            limits.extend(('-p', f'{prop}={value}'))
    return limits


def probe_systemd_user_scope(env=None):
    """Check native cgroup v2, the caller's user bus and actual scope support."""
    env = os.environ if env is None else env
    if os.path.exists('/.dockerenv') or os.path.exists('/run/.containerenv'):
        return False, 'container PID namespace'
    if env.get('AGC_WORKER_SHM_ISOLATED') == '1':
        return False, 'already inside a private worker namespace'
    if sys.platform != 'linux' or not os.path.isfile('/sys/fs/cgroup/cgroup.controllers'):
        return False, 'native cgroup v2 unavailable'
    if not (shutil.which('systemctl') and shutil.which('systemd-run')):
        return False, 'systemd user tools unavailable'
    runtime = env.get('XDG_RUNTIME_DIR', '')
    try:
        # A path alone is not proof that the manager can launch transient scopes.
        if not os.path.isabs(runtime):
            return False, 'XDG_RUNTIME_DIR not set to an absolute path'
        runtime_stat = os.stat(runtime)
        if not stat.S_ISDIR(runtime_stat.st_mode) or runtime_stat.st_uid != os.getuid():
            return False, 'XDG_RUNTIME_DIR is not owned by the current user'
        if not stat.S_ISSOCK(os.stat(os.path.join(runtime, 'bus')).st_mode):
            return False, 'systemd user bus socket unavailable'
        probe = subprocess.run([
            'systemd-run', '--user', '--scope', '--collect', '--quiet',
            f'--unit=agc-scope-probe-{uuid.uuid4().hex}.scope', *_SCOPE_PROPERTIES,
            '--', '/usr/bin/true',
        ], env=dict(env, LC_ALL='C'), capture_output=True, text=True, timeout=5)
        if probe.returncode:
            return False, (probe.stderr.strip() or f'systemd scope probe exited {probe.returncode}')
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, f'systemd scope probe unavailable: {exc}'
    return True, 'systemd user scope available'


def _scope_identity_valid(identity):
    return (isinstance(identity, dict)
            and isinstance(identity.get('scope_unit'), str)
            and _SCOPE_UNIT.fullmatch(identity['scope_unit']) is not None
            and isinstance(identity.get('scope_owner'), str)
            and _SCOPE_OWNER.fullmatch(identity['scope_owner']) is not None)


def process_scope(pid):
    """Read the innermost AGC user scope from the unified cgroup, not from process names."""
    with open(f'/proc/{int(pid)}/cgroup') as stream:
        for line in stream:
            if line.startswith('0::'):
                return next((unit for unit in reversed(line[3:].strip().split('/'))
                             if _AGC_CGROUP_SCOPE.fullmatch(unit)), None)
    return None


def inherited_scope(env=None):
    """Accept an inherited scope only when the kernel shows we are actually inside it."""
    env = os.environ if env is None else env
    try:
        identity = json.loads(env.get(_SCOPE_ENV, 'null'))
        if _scope_identity_valid(identity) and process_scope(os.getpid()) == identity['scope_unit']:
            return identity
    except (ValueError, OSError):
        pass
    return None


def prepare_scope(argv, env, *, worker_id=None, run_id):
    """Wrap an already-built command (including unshare) exactly once, before spawning."""
    if not argv:
        raise ValueError('missing scope command')
    if worker_id is None:
        worker = 'single'
    else:
        worker = str(worker_id)
        if not re.fullmatch(r'0|[1-9][0-9]{0,2}', worker) or int(worker) > 200:
            raise ValueError(f'invalid scope worker ID: {worker_id!r}')
    if not isinstance(run_id, str) or re.fullmatch(r'[A-Za-z0-9_-]{1,96}', run_id) is None:
        raise ValueError(f'invalid scope run ID: {run_id!r}')
    limits = _scope_limits(env)
    child_env = dict(env)
    child_env.pop(_SCOPE_ENV, None)
    ok, reason = probe_systemd_user_scope(env)
    if not ok:
        if limits:
            raise RuntimeError(f'requested resource limits require a user scope: {reason}')
        backend = 'container' if reason == 'container PID namespace' else 'pgid'
        return list(argv), child_env, None, backend, reason
    identity = {'scope_unit': f'agc-w{worker}-{run_id}-{uuid.uuid4().hex}.scope',
                'scope_owner': f'AGC run ownership {uuid.uuid4().hex}'}
    child_env[_SCOPE_ENV] = json.dumps(identity, separators=(',', ':'))
    command = ['systemd-run', '--user', '--scope', '--collect',
               f'--unit={identity["scope_unit"]}', f'--description={identity["scope_owner"]}',
               *_SCOPE_PROPERTIES, *limits, '--', *argv]
    return command, child_env, identity, 'scope', reason


def scope_status(identity):
    """Return (active/inactive/unknown, diagnostic); a same-name unit is not sufficient."""
    if not _scope_identity_valid(identity):
        return 'unknown', 'invalid AGC scope identity'
    unit = identity['scope_unit']
    try:
        info = _user_systemd(['systemctl', '--user', 'show', '--no-pager',
                              '--property=LoadState,ActiveState,Description,ControlGroup', '--', unit],
                             timeout=3)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return 'unknown', str(exc)
    props = dict(line.split('=', 1) for line in info.stdout.splitlines() if '=' in line)
    active = props.get('ActiveState')
    if props.get('LoadState') == 'not-found' and active == 'inactive':
        return 'inactive', None
    if info.returncode or props.get('LoadState') != 'loaded':
        return 'unknown', info.stderr.strip() or 'user scope status unverifiable'
    if props.get('Description') != identity['scope_owner']:
        return 'unknown', 'scope name collision: ownership description does not match'
    cgroup = props.get('ControlGroup', '')
    if cgroup.rsplit('/', 1)[-1] != unit and (cgroup or active not in ('inactive', 'failed')):
        return 'unknown', 'scope control group does not match'
    if active in ('inactive', 'failed'):
        return 'inactive', None
    if active in ('active', 'activating', 'deactivating', 'reloading', 'refreshing'):
        return 'active', None
    return 'unknown', f'unrecognized scope state: {active!r}'


def reap_scope(identity, *, proc=None, launch_pgid=None, launch_owner=None):
    """Give owned ros2 launch a grace period, then reap only a revalidated scope."""
    t0 = time.monotonic()
    unit = identity.get('scope_unit') if isinstance(identity, dict) else None
    res = {'scope_unit': unit, 'confirmed': False, 'sigint_sent': False, 'sigkill_sent': False,
           'members_before': [], 'members_after': [], 'cleaned_count': 0, 'returncode': None}
    state, error = scope_status(identity)
    # Popen may succeed before systemd-run submits the D-Bus request. Do not mistake
    # a not-yet-created scope for a completed stop of our still-running launcher.
    deadline = t0 + 3
    while state == 'inactive' and proc is not None and proc.poll() is None:
        if time.monotonic() >= deadline:
            state, error = 'unknown', 'scope is absent but its launcher is still running'
            break
        time.sleep(0.05)
        state, error = scope_status(identity)
    if state == 'active':
        if launch_owner is not None:
            # systemd-run is the Popen PID; find the actual launch leader in its
            # private process group, scope and run, and pin it before signalling.
            res['sigint_sent'] = scope_launch_sigint(unit, launch_pgid, launch_owner)
            deadline = time.monotonic() + 9.0
            while state == 'active' and time.monotonic() < deadline:
                time.sleep(0.1)
                state, error = scope_status(identity)
        else:
            # The outer envelope may have no direct ros2 launch child. The
            # supervisor is expected to finalize its own run before this fallback.
            try:
                stopped = _user_systemd(['systemctl', '--user', 'stop', '--', unit], timeout=15)
                res['sigint_sent'] = stopped.returncode == 0
            except (OSError, subprocess.TimeoutExpired):
                pass
            state, error = scope_status(identity)
        if state == 'active':
            try:
                killed = _user_systemd(['systemctl', '--user', 'kill', '--kill-whom=all',
                                        '--signal=SIGKILL', '--', unit], timeout=3)
                res['sigkill_sent'] = killed.returncode == 0
            except (OSError, subprocess.TimeoutExpired):
                pass
            deadline = time.monotonic() + 3
            while state == 'active' and time.monotonic() < deadline:
                state, error = scope_status(identity)
                if state == 'active':
                    time.sleep(0.1)
    if proc is not None:
        try:
            res['returncode'] = proc.wait(timeout=2) if state == 'inactive' else proc.poll()
        except subprocess.TimeoutExpired:
            state, error = 'unknown', 'scope launcher did not exit'
    res.update(confirmed=state == 'inactive', wall_s=round(time.monotonic() - t0, 2))
    if not res['confirmed']:
        res['error'] = error or 'scope still active'
    return res


# --------------------------------------------------------------------------------------
# 人话错误
# --------------------------------------------------------------------------------------

class DemoError(Exception):
    """可预期的失败（预检不过 / 已实例在跑 / 端口占用…）——由入口打印**人话**而非栈。"""

    def __init__(self, message, hint=None, exit_code=1, detail=None):
        super().__init__(message)
        self.message = message
        self.hint = hint
        self.exit_code = exit_code
        self.detail = detail or {}


def human_block(title, lines):
    """统一的人话错误块（供 shell 侧复用同一外观）。"""
    width = 74
    out = ['', '=' * width, '[run_demo] 错误：%s' % title, '-' * width]
    for ln in lines:
        out.append('  ' + ln if ln else '')
    out.append('=' * width)
    return '\n'.join(out)


def fail(title, lines=(), exit_code=1, stream=None):
    import sys
    stream = stream or sys.stderr
    print(human_block(title, list(lines)), file=stream, flush=True)
    return exit_code


# --------------------------------------------------------------------------------------
# 时间 / 文件
# --------------------------------------------------------------------------------------

def now_iso():
    return time.strftime('%Y-%m-%dT%H:%M:%S%z', time.localtime())


def stamp_dir():
    """`YYYYmmdd-HHMMSS`（本地时区）——演示产物目录名（实验产物规范 的 <timestamp>）。"""
    return time.strftime('%Y%m%d-%H%M%S', time.localtime())


def ensure_dir(path):
    os.makedirs(path, exist_ok=True)
    return path


# --------------------------------------------------------------------------------------
# PX4 每实例可写运行根（ADR-0020 (d) 的 demo 默认开关）
# --------------------------------------------------------------------------------------

def px4_run_root(run_dir):
    """本 run 的 PX4 可写运行根：`<run_dir>/px4`。

 **为什么 demo 必须隔离**（2026-11-03 实测）：
 不隔离时 own（实例 0）/ target（实例 1）**共用** `build/px4_sitl_default/rootfs/`
 这一个工作目录——PX4 以 `cwd=<build>` 启动，看到 `PX4_BINARY_DIR/etc` 存在就落回
 `rootfs/` 且**不追加实例号**（日志 `assuming working directory is rootfs, no symlinks
 needed.`；`rootfs/` 下确实没有 `0/`、`1/`）。两个实例于是共用同一份 `parameters.bson`
 与 `dataman`，`MAV_SYS_ID` / `UXRCE_DDS_KEY` 每次启动互相覆写。

 实测后果：`px4_1` 的 EKF 间歇性报 `Preflight Fail: Yaw estimate error` + `ekf2 missing
 data` → `ekf2` 不发布 `vehicle_odometry` → `target_driver` 收不到 odom → 不 ARM →
 目标机停在地面 → 全程 `AIR_SEARCH` 失败。对照证据：目视成功的探针轮 0 次
 `Yaw estimate error`，两次 `run_demo.sh` 失败轮各 3–5 次。

 2026-11-03 更正：旧注释以"3D 距离 ≥14 m > 感知量程 12 m ⇒ 感知恒盲"为**诊断特征**。
 量程改为 30.0 后 √(26.17²+14²)=29.68 m 仍在量程内（余量 0.32 m），该特征**已失效**：
 目标停地面时感知照样有航迹。⇒ 判定"目标没起飞"**只能**靠 `target_driver` 的
 `have_odom` 错误日志与 `target_takeoff_guard`，**不得**依赖感知致盲。

 隔离后每实例独占 `instance_<n>/{dataman,parameters*.bson,log/,eeprom/}`，共享 build
 只读（ADR-0020 (d) 的既有机制，此处只是把 opt-in 打开并固定落点）。
    """
    return os.path.join(run_dir, 'px4')


def read_json(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def write_json(path, doc):
    """原子写（tmp + rename）：避免 `stop` 读到半截 JSON。"""
    ensure_dir(os.path.dirname(path))
    tmp = '%s.tmp.%d' % (path, os.getpid())
    with open(tmp, 'w') as f:
        json.dump(doc, f, indent=2, ensure_ascii=False, sort_keys=True)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    return path


def sha256_file(path):
    import hashlib
    h = hashlib.sha256()
    try:
        with open(path, 'rb') as f:
            for chunk in iter(lambda: f.read(1 << 20), b''):
                h.update(chunk)
    except OSError:
        return None
    return h.hexdigest()


# --------------------------------------------------------------------------------------
# 进程 / 进程组（只按 PID / PGID 操作，绝不按名字匹配）
# --------------------------------------------------------------------------------------

def pid_alive(pid):
    if not pid:
        return False
    try:
        os.kill(int(pid), 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def read_stat(pid):
    """返回 `/proc/<pid>/stat` 的 (state, ppid, pgrp, ...)；读不到 → None。

 解析注意：`comm` 可含空格与括号，故按**最后一个** `)` 切分。
    """
    try:
        with open('/proc/%d/stat' % int(pid)) as f:
            data = f.read()
    except (OSError, ValueError):
        return None
    cut = data.rfind(')')
    if cut < 0:
        return None
    fields = data[cut + 2:].split()
    if len(fields) < 20:
        return None
    try:
        return {'state': fields[0], 'ppid': int(fields[1]), 'pgrp': int(fields[2]),
                'start_ticks': int(fields[19])}
    except ValueError:
        return None


def boot_id():
    try:
        with open('/proc/sys/kernel/random/boot_id') as stream:
            return stream.read().strip() or None
    except OSError:
        return None


def supervisor_matches(record, pid):
    if type(pid) is not int or pid <= 1:
        return False
    st = read_stat(pid)
    return bool(st and st['state'] != 'Z' and record.get('supervisor_start_ticks') is not None
                and st['start_ticks'] == record['supervisor_start_ticks']
                and record.get('supervisor_boot_id') is not None
                and record['supervisor_boot_id'] == boot_id())


def proc_pgid(pid):
    st = read_stat(pid)
    return st['pgrp'] if st else None


def proc_cmdline(pid):
    try:
        with open('/proc/%d/cmdline' % int(pid), 'rb') as f:
            raw = f.read().decode('utf-8', 'replace').split('\x00')
    except (OSError, ValueError):
        return ''
    return ' '.join(x for x in raw if x).strip()


def proc_argv0(pid):
    try:
        with open('/proc/%d/cmdline' % int(pid), 'rb') as f:
            raw = f.read().decode('utf-8', 'replace').split('\x00')
    except (OSError, ValueError):
        return ''
    return raw[0].strip() if raw else ''


def proc_exe(pid):
    try:
        return os.readlink('/proc/%d/exe' % int(pid))
    except OSError:
        return ''


def pgid_members(pgid, uid_only=True):
    """该进程组的全部存活成员 `[(pid, cmdline), ...]`（默认只看本用户）。"""
    if not pgid:
        return []
    me = os.getpid()
    my_uid = os.getuid()
    out = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == me:
            continue
        if uid_only:
            try:
                if os.stat('/proc/%d' % pid).st_uid != my_uid:
                    continue
            except OSError:
                continue
        st = read_stat(pid)
        if st is None or st['state'] == 'Z':
            continue
        if st['pgrp'] != int(pgid):
            continue
        out.append((pid, proc_cmdline(pid)))
    return out


def pgid_alive(pgid):
    """进程组是否仍存活（`killpg(pgid, 0)`；与 episode_runner `_group_alive` 同口径）。"""
    if not pgid:
        return False
    try:
        os.killpg(int(pgid), 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def process_environment(pid):
    with open(f'/proc/{int(pid)}/environ', 'rb') as stream:
        return stream.read().split(b'\0')


def process_matches(pid, expected, *, scope_unit=None):
    try:
        if process_scope(pid) != scope_unit:
            return False  # Never cross scope boundaries via PID/PGID cleanup.
        env = process_environment(pid)
        for key, value in expected.items():
            prefix = os.fsencode(key + '=')
            values = {item for item in env if item.startswith(prefix)}
            if values != (set() if value is None else {prefix + os.fsencode(str(value))}):
                return False
        return True
    except (OSError, ValueError):
        return False


def signal_owned_pid(pid, sig, predicate):
    """Pin the PID before comparing identity. Never signal a reused numeric PID."""
    if type(pid) is not int or pid <= 1 or pid == os.getpid():
        return False
    if not hasattr(os, 'pidfd_open') or not hasattr(signal, 'pidfd_send_signal'):
        return False
    try:
        fd = os.pidfd_open(pid)
        try:
            if not predicate(pid):
                return False
            signal.pidfd_send_signal(fd, sig)
            return True
        finally:
            os.close(fd)
    except OSError:
        return False


def scope_launch_sigint(unit, pgid, owner):
    """A matching wrapper, executable name or recorded PGID alone is not ownership."""
    if type(pgid) is not int or pgid <= 1 or pgid == os.getpgrp() or not owner:
        return False

    def matches(pid):
        st = read_stat(pid)
        if not st or st['state'] == 'Z' or st['pgrp'] != pgid or not process_matches(
                pid, owner, scope_unit=unit):
            return False
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as stream:
                argv = stream.read().rstrip(b'\x00').split(b'\x00')
        except OSError:
            return False
        # A Python shebang presents [python3, /path/to/ros2, launch, ...].
        return any(os.path.basename(argv[i]) == b'ros2' and argv[i + 1:i + 4] ==
                   [b'launch', b'agc_task', b'main.launch.py'] for i in range(min(2, len(argv))))

    candidates = [pid for pid, _ in pgid_members(pgid) if matches(pid)]
    return len(candidates) == 1 and signal_owned_pid(candidates[0], signal.SIGINT, matches)


def reap_process_group(pgid, sigint_s=REAP_SIGINT_S, sigkill_s=REAP_SIGKILL_S,
                       on_tick=None, proc=None, *, expected=None, scope_unit=None,
                       include_detached=False):
    """受限进程组回收：SIGINT → 等待 → SIGKILL → 轮询确认整组退出。

 只处理本 run 的进程组；episode 可凭独立运行令牌及同 scope 归属补收脱组子进程。
 本实现额外**计数**被回收的成员并支持进度回调，因为演示过程要把"已清理 N 个进程"
 如实告诉使用者。

 返回 `{confirmed, members_before, members_after, sigint_sent, sigkill_sent,
 returncode, wall_s}`。
    """
    t0 = time.monotonic()
    valid = type(pgid) is int and pgid > 1 and pgid != os.getpgrp()
    # The Gazebo Ruby wrapper can exit while its server is still running in a
    # different PGID. Extend only for episodes with a per-launch ownership token.
    match_detached = bool(include_detached and expected and
                          expected.get('AGC_EPISODE_OWNER') and expected.get('AGC_EPISODE_RUN'))

    def matches(pid):
        st = read_stat(pid)
        return bool(expected and st and st['state'] != 'Z' and
                    (match_detached or st['pgrp'] == pgid) and
                    process_matches(pid, expected, scope_unit=scope_unit))

    def members():
        group = dict(pgid_members(pgid))
        if match_detached:
            for entry in os.listdir('/proc'):
                if entry.isdigit():
                    pid = int(entry)
                    if pid > 1 and pid != os.getpid() and pid not in group and matches(pid):
                        group[pid] = proc_cmdline(pid)
        return list(group.items())

    before = members() if valid else []
    res = {'pgid': pgid, 'members_before': [{'pid': p, 'cmd': c} for p, c in before],
           'cleaned_count': 0, 'sigint_sent': False, 'sigkill_sent': False,
           'confirmed': True, 'returncode': None, 'wall_s': 0.0}
    if pgid is not None and not valid:
        return dict(res, confirmed=False, members_after=[], error='invalid launch PGID')

    def signal_members(sig):
        if expected is None:
            return False  # A recorded PGID alone is not ownership proof.
        sent = [signal_owned_pid(pid, sig, matches) for pid, _ in members()]
        return any(sent)
    if not pgid or not before:
        # 进程组已空：仍需确认 leader 已回收（Popen 可能尚未 wait）
        if proc is not None:
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                res.update(confirmed=False, error='launch process did not exit')
            res['returncode'] = proc.returncode
        res['wall_s'] = round(time.monotonic() - t0, 2)
        res['members_after'] = []
        return res

    # Let ros2 launch pause Gazebo before it signals the flight controllers.
    # A dead or absent launch leader still needs the ordinary owned-member cleanup.
    res['sigint_sent'] = (scope_launch_sigint(scope_unit, pgid, expected) or
                          signal_members(signal.SIGINT))
    if not res['sigint_sent'] and members():
        return dict(res, confirmed=False, members_after=res['members_before'],
                    error='live PGID has no verified owned members')
    deadline = time.monotonic() + sigint_s
    last_tick = 0.0
    while members() and time.monotonic() < deadline:
        if proc is not None and proc.poll() is None:
            try:
                proc.wait(timeout=0.2)
            except subprocess.TimeoutExpired:
                pass
        else:
            time.sleep(0.2)
        if on_tick is not None:
            t = time.monotonic() - t0
            if t - last_tick >= 2.0:
                last_tick = t
                on_tick(len(members()), t)

    if members():
        res['sigkill_sent'] = signal_members(signal.SIGKILL)
        deadline = time.monotonic() + (sigkill_s if res['sigkill_sent'] else 0)
        while members() and time.monotonic() < deadline:
            time.sleep(0.2)

    if proc is not None:
        try:
            proc.wait(timeout=max(1.0, sigkill_s))
        except subprocess.TimeoutExpired:
            pass
        res['returncode'] = proc.returncode

    after = members()
    res['members_after'] = [{'pid': p, 'cmd': c} for p, c in after]
    # **判据口径**（实测修正）：`pgid_members` 只看**非僵尸**活进程，而
    # `killpg(pgid, 0)` 对"只剩僵尸"的组仍返回成功（僵尸已被回收、不再执行任何代码）。
    # 若用 `and not pgid_alive(pgid)`，会出现"members_after=[] 但 confirmed=False"的自相矛盾
    # （实测于 Ctrl-C 回收：36 个进程全清、无任何残留进程，却被判 FAIL）。
    # → 以**非僵尸成员清零**为判据；僵尸组单独记 `zombie_group_remaining` 供审计。
    res['confirmed'] = not after and (proc is None or proc.returncode is not None)
    res['cleaned_count'] = len({p for p, _ in before} - {p for p, _ in after})
    res['pgid_still_visible'] = pgid_alive(pgid)
    res['zombie_group_remaining'] = bool(not after and res['pgid_still_visible'])
    res['wall_s'] = round(time.monotonic() - t0, 2)
    return res


# --------------------------------------------------------------------------------------
# 本项目的进程特征（只用于**检测**残留 / 统计，不用于杀进程）
# --------------------------------------------------------------------------------------

# 与 `episode_runner.sweep_stale_processes` 同源的匹配口径：以 argv[0] 为准，`gz sim` 例外
# （其 argv[0] 是 ruby，改按命令行 + 守卫匹配，并排除 shell 自身）。
SHELL_EXES = ('/bin/bash', '/bin/sh', '/bin/dash', '/usr/bin/bash', '/usr/bin/sh')
STALE_RULES = (
    ('/install/agc_', ()),
    ('MicroXRCEAgent', ()),
    ('px4_sitl_default/bin/px4', ()),
    ('ros_gz_bridge/parameter_bridge', ('agc_world',)),
    ('tf2_ros/static_transform_publisher', ('agc_car', 'car/')),
    ('rviz2', ('agc_demo.rviz',)),
    ('gz sim', ('agc_world.sdf',)),
)


def reap_orphan_processes(keep_pgids=(), sigkill_s=REAP_SIGKILL_S, on_tick=None,
                          *, expected):
    """回收**本项目特征的孤儿进程**（不属于任何登记 PGID 的那些）。

    ## 为什么需要它（2026-11-10 实测）

    `stop` 只按 `current.json` 登记的 PGID 回收。但**外部终止**（工具宿主只杀 leader /
    终端被关 / Ctrl-C 落在 supervisor 而非进程组）会留下两类东西：

    * `ros2 launch` 的**子进程**（gz sim / parameter_bridge / 各节点）逃出登记 PGID；
    * supervisor 本身卡在收尾（实测 39288 卡了 1 分 55 秒未退出）。

    此时 `stop` 会幂等返回"上一次演示已结束，无进程组成员"——而 preflight 同时报
    "有 34 个本项目残留进程"。两条信息互相打架，使用者只能手动 `kill` 一串 PID。

    ## 边界（**不**扩大成全局清除）

    * 只杀 `project_processes()` 命中的**本项目特征进程**（7 类规则，与 preflight 同一口径）；
    * 显式**排除** `keep_pgids` 的成员——正在运行的实例绝不能被 `stop` 误杀；
    * 只回收本用户且带本工作区演示归属标识的进程；永不按特征杀批跑 worker；
    * 先 SIGTERM 再 SIGKILL（给 run_logger / PX4 落盘机会），并如实返回每一步结果。

    返回 `{candidates, killed, survivors, wall_s}`。
    """
    t0 = time.monotonic()
    keep = {int(g) for g in keep_pgids if g}
    candidates = []
    own_net = process_network_namespace(os.getpid())
    for p in project_processes() if own_net is not None else ():
        if not hasattr(os, 'pidfd_open') or not hasattr(signal, 'pidfd_send_signal'):
            break  # Never signal a recycled PID if pidfds are unavailable.
        try:
            fd = os.pidfd_open(p['pid'])
        except OSError:
            continue
        accepted = False
        try:
            st = read_stat(p['pid'])
            if st is None:
                continue
            if st['pgrp'] in keep:
                continue
            accepted = (process_network_namespace(p['pid']) == own_net
                        and process_matches(p['pid'], expected))
            if accepted:
                candidates.append(dict(p, pidfd=fd))
        except OSError:
            continue
        finally:
            if not accepted:
                os.close(fd)

    res = {'candidates': [{'pid': c['pid'], 'cmd': c['cmd']} for c in candidates],
           'killed': [], 'survivors': [], 'wall_s': 0.0}
    if not candidates:
        res['wall_s'] = round(time.monotonic() - t0, 2)
        return res

    def still_running(entries):
        fds = [c['pidfd'] for c in entries]
        poller = select.poll()
        for fd in fds:
            poller.register(fd, select.POLLIN)
        ended = {fd for fd, _ in poller.poll(0)}
        return [c for c in entries if c['pidfd'] not in ended]

    alive = candidates
    try:
        for sig, budget in ((signal.SIGTERM, 5.0), (signal.SIGKILL, sigkill_s)):
            for c in alive:
                try:
                    signal.pidfd_send_signal(c['pidfd'], sig)
                except OSError:
                    pass
            deadline = time.monotonic() + budget
            while (alive := still_running(alive)) and time.monotonic() < deadline:
                if on_tick is not None:
                    on_tick(len(alive), time.monotonic() - t0)
                time.sleep(0.2)
        survivor_fds = {c['pidfd'] for c in alive}
        for c in candidates:
            res['survivors' if c['pidfd'] in survivor_fds else 'killed'].append(
                {'pid': c['pid'], 'cmd': c['cmd']})
    finally:
        for c in candidates:
            os.close(c['pidfd'])
    res['wall_s'] = round(time.monotonic() - t0, 2)
    return res


def _alive_non_zombie(pid):
    """存活且**不是僵尸**（僵尸已被回收、不再执行代码，算已清理）。"""
    st = read_stat(pid)
    if st is None or st['state'] == 'Z':
        return False
    return pid_alive(pid)


def process_network_namespace(pid):
    try:
        return os.readlink('/proc/%s/ns/net' % pid)
    except OSError:
        return None


def project_processes():
    """本项目的仿真相关进程 `[{pid, cmd, exe, rule}]`（**只读**扫描，不杀）。"""
    me = os.getpid()
    my_uid = os.getuid()
    out = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == me:
            continue
        try:
            if os.stat('/proc/%d' % pid).st_uid != my_uid:
                continue
        except OSError:
            continue
        st = read_stat(pid)
        if st is None or st['state'] == 'Z':
            continue
        argv0 = proc_argv0(pid)
        if not argv0:
            continue
        cmd = proc_cmdline(pid)
        exe = proc_exe(pid)
        for pat, guard in STALE_RULES:
            if guard and pat == 'gz sim':
                if 'gz sim' in cmd and any(g in cmd for g in guard) and \
                        exe not in SHELL_EXES and argv0 not in SHELL_EXES:
                    out.append({'pid': pid, 'cmd': cmd, 'exe': exe, 'rule': pat})
                    break
                continue
            if pat in argv0 or pat in exe:
                if not guard or any(g in cmd for g in guard):
                    out.append({'pid': pid, 'cmd': cmd, 'exe': exe, 'rule': pat})
                    break
    return out


def gz_processes():
    """`gz sim` 进程（GUI 与 headless 的**结构性**区别：命令行是否含 `-s`）。"""
    out = []
    for p in project_processes():
        if p['rule'] == 'gz sim':
            argv = p['cmd']
            out.append({'pid': p['pid'], 'headless_flag': bool(re.search(r'(^|\s)-s(\s|$)', argv)),
                        'cmd': argv})
    return out


def rviz_processes():
    return [p for p in project_processes() if p['rule'] == 'rviz2']


# --------------------------------------------------------------------------------------
# 端口 / /dev/shm
# --------------------------------------------------------------------------------------

def port_is_free(port, host='127.0.0.1'):
    """尝试独占绑定（不监听外部），立刻释放 —— 与"端口空闲"判据等价，且不启动仿真。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 0)
        s.bind((host, int(port)))
        return True, ''
    except OSError as e:
        return False, '%s' % e
    finally:
        s.close()


def shm_segment_count(pattern='fastrtps'):
    try:
        names = os.listdir('/dev/shm')
    except OSError:
        return None
    return sum(1 for n in names if pattern in n)


# --------------------------------------------------------------------------------------
# 运行状态文件（`stop` 的唯一定位依据）
# --------------------------------------------------------------------------------------

def _try_lock():
    """独占实例锁；已有活实例 → 返回已占用（读 current.json 供人话提示）。"""
    ensure_dir(STATE_DIR)
    fd = os.open(LOCK_FILE, os.O_CREAT | os.O_RDWR, 0o644)
    try:
        import fcntl
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return fd, None
    except OSError:
        cur = read_json(CURRENT_JSON, {}) or {}
        os.close(fd)
        return None, cur


def acquire_instance(run_dir, **meta):
    """登记本次启动的唯一身份。已有活实例 → 抛 `DemoError`（exit 4，不抢占）。"""
    fd, cur = _try_lock()
    if fd is None:
        cur = cur or {}
        # The held lock is authoritative even before the holder registers its PID.
        raise DemoError('已有演示实例占用运行锁（pid=%s，目录=%s）' % (
            cur.get('supervisor_pid'), cur.get('run_dir')),
            ['同一工作区只允许一个演示实例。', '停止它：./run_demo.sh stop'],
            exit_code=4, detail={'existing': cur})
    stale = read_json(CURRENT_JSON, {}) or {}
    if stale.get('scope_unit') or stale.get('scope_identity'):
        status, detail = scope_status(stale.get('scope_identity'))
        if status != 'inactive':
            os.close(fd)
            raise DemoError(f'上一演示的作用域未确认退出：{detail or status}',
                            ['先运行 ./run_demo.sh stop；保留了原状态及产物。'], exit_code=4)
    if stale.get('state') == 'leaked' or (stale.get('cleanup_backend') in ('pgid', 'container')
            and stale.get('state') in ('starting', 'running', 'terminating')):
        os.close(fd)
        raise DemoError('上一演示未确认回收', ['先运行 ./run_demo.sh stop。'], exit_code=4)
    if stale.get('state') not in ('starting', 'running'):
        stale = None
    with os.fdopen(os.dup(fd), 'w') as f:
        f.seek(0)
        f.truncate()
        f.write('%d\n' % os.getpid())

    doc = {
        'schema': 'demo-instance-v1',
        'instance_id': uuid.uuid4().hex[:12],
        'state': 'starting',
        'run_dir': run_dir,
        'supervisor_pid': os.getpid(),
        'supervisor_pgid': os.getpgid(0),
        'supervisor_start_ticks': (read_stat(os.getpid()) or {}).get('start_ticks'),
        'supervisor_boot_id': boot_id(),
        'launch_pid': None,
        'launch_pgid': None,
        'started_at': now_iso(),
        'stale_previous': stale,
    }
    doc.update(meta)
    update_instance(doc, replace=True)
    return fd, doc


def update_instance(patch, *, instance_id=None, replace=False):
    """Serialize record updates across a running supervisor, stop and a new start."""
    import fcntl

    ensure_dir(STATE_DIR)
    with open(os.path.join(STATE_DIR, 'state.lock'), 'a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        cur = read_json(CURRENT_JSON, {}) or {}
        if instance_id is not None and cur.get('instance_id') != instance_id:
            return None
        cur = dict(patch) if replace else dict(cur, **patch)
        write_json(CURRENT_JSON, cur)
        _write_pids(cur)
        return cur


def release_instance(fd, final_state='finished', keep_record=True):
    """退出时释放锁；`current.json` 置终态（保留为证据，`stop` 见非 running 即幂等返回）。"""
    try:
        return update_instance(dict(state=final_state, released_at=now_iso()))
    finally:
        if fd is not None:
            os.close(fd)


def _write_pids(doc):
    """人可读的 PID 清单（派工单"记录 PID"；机器可读的是 current.json）。"""
    lines = ['# run_demo 运行状态（机器可读版：current.json；本文件供人看）',
             'state=%s' % doc.get('state'),
             'instance=%s' % doc.get('instance_id'),
             'run_dir=%s' % doc.get('run_dir'),
             'supervisor_pid=%s' % doc.get('supervisor_pid'),
             'supervisor_pgid=%s' % doc.get('supervisor_pgid'),
             'launch_pid=%s' % doc.get('launch_pid'),
             'launch_pgid=%s' % doc.get('launch_pgid'),
             'started_at=%s' % doc.get('started_at')]
    tmp = '%s.tmp.%d' % (PIDS_FILE, os.getpid())
    try:
        with open(tmp, 'w') as f:
            f.write('\n'.join(lines) + '\n')
        os.replace(tmp, PIDS_FILE)
    except OSError:
        pass


def current_instance():
    return read_json(CURRENT_JSON, {}) or {}
