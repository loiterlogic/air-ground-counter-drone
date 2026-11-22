#!/usr/bin/env python3
"""生命周期失联停机核查（L4，需 ROS 图，**不需仿真**）：独立启动 / bond 失联 / 再配置。

判据来自 [ADR-0019](../../docs/adr/0019-lifecycle-and-startup-robustness.md#top)：

| # | 阶段 | 期望 |
|---|---|---|
| a | 独立激活（无 manager）跨过 bond 超时 | 保持 `ACTIVE` |
| b | manager 建立 bond 后被杀 | 恰好一次 deactivate + cleanup，落到 `UNCONFIGURED` |
| c | 失联后再观察一个超时窗口 | 清理**不重复**（计数不增） |
| d | 清理后重新 configure / activate | 都能成功 |

节点用 `lifecycle_bond_bench`（`agc_air` 的无控制输出台架节点）：它在每个生命周期回调
计数并在退出时打一行 JSON，因此"停了几次"是**计数**而不是日志推断。

每次运行使用独立的 ROS 命名空间，回收范围为本台架启动的子进程。

用法：
    source install/local_setup.bash
    python3 scripts/checks/check_lifecycle_bond_stop.py [out_dir]

退出码：0 = 四条判据全部通过；1 = 有判据未通过。
"""

from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import sys
import time
import uuid
from contextlib import ExitStack

DOMAIN = '77'
NODE = 'lifecycle_bond_bench'
NAMESPACE = '/agc_lifecycle_' + uuid.uuid4().hex[:12]
NODE_PATH = NAMESPACE + '/' + NODE
BOND_TIMEOUT_S = 4.0          # agc_lifecycle_node.hpp 的 setHeartbeatTimeout(4.0)
HEARTBEAT_PERIOD = '0.1'
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))


def env():
    e = dict(os.environ)
    e['ROS_DOMAIN_ID'] = DOMAIN
    e.pop('ROS_LOCALHOST_ONLY', None)
    return e


def state_of(name):
    p = subprocess.run(['ros2', 'lifecycle', 'get', name],
                       capture_output=True, text=True, timeout=20, env=env())
    out = ((p.stdout or '') + (p.stderr or '')).strip()
    for line in out.splitlines():
        line = line.strip()
        if line.startswith('id:') or line.startswith('label:'):
            continue
    # `ros2 lifecycle get` 打印 `<state> [<id>]`（无 `label:` 前缀）
    m = re.search(r'^\s*([a-z_]+)\s*\[\d+\]', out, re.M)
    if m:
        return m.group(1).upper()
    m = re.search(r'label:\s*([a-zA-Z_]+)', out)
    return m.group(1).upper() if m else 'UNKNOWN:' + out[:120]


def set_state(name, transition):
    p = subprocess.run(['ros2', 'lifecycle', 'set', name, transition],
                       capture_output=True, text=True, timeout=40, env=env())
    out = ((p.stdout or '') + (p.stderr or '')).strip()
    m = re.search(r'label:\s*([a-zA-Z_]+)', out)
    return (m.group(1).upper() if m else 'UNKNOWN'), out


def wait_state(name, target, timeout_s=25.0):
    t0 = time.monotonic()
    last = None
    while time.monotonic() - t0 < timeout_s:
        last = state_of(name)
        if last == target:
            return True, last, time.monotonic() - t0
        time.sleep(0.25)
    return False, last, time.monotonic() - t0


def wait_for_node(name, timeout_s=30.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        p = subprocess.run(['ros2', 'node', 'list'], capture_output=True, text=True,
                           timeout=20, env=env())
        if name in (p.stdout or '').split():
            return True
        time.sleep(0.5)
    return False


def stop_child(process):
    if process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5)


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else '/tmp/agc-lifecycle'
    os.makedirs(out_dir, exist_ok=True)
    with ExitStack() as resources:
        return run_probe(out_dir, resources)


def run_probe(out_dir, resources):
    timeline = []

    def mark(stage, **kw):
        row = dict(t=round(time.monotonic(), 3), stage=stage, **kw)
        timeline.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)

    node_log = resources.enter_context(open(os.path.join(out_dir, 'node.log'), 'w', encoding='utf-8'))
    node = subprocess.Popen(
        [os.path.join(ROOT, 'install/agc_air/lib/agc_air', NODE), '--ros-args',
         '-r', '__ns:=' + NAMESPACE, '-p',
         'bond_heartbeat_period:=%s' % HEARTBEAT_PERIOD],
        stdout=node_log, stderr=subprocess.STDOUT, env=env(), start_new_session=True)
    resources.callback(stop_child, node)
    ok = wait_for_node(NODE_PATH)
    mark('node_started', found=ok, pid=node.pid, namespace=NAMESPACE)
    if not ok:
        return 1

    set_state(NODE_PATH, 'configure')
    set_state(NODE_PATH, 'activate')
    mark('standalone_state', state=state_of(NODE_PATH))
    time.sleep(BOND_TIMEOUT_S + 2.0)
    mark('standalone_after_timeout', state=state_of(NODE_PATH))
    set_state(NODE_PATH, 'deactivate')
    set_state(NODE_PATH, 'cleanup')

    # B. 起 manager（autostart）→ 由它完成 configure + activate 并建立 bond
    mgr_log = resources.enter_context(open(os.path.join(out_dir, 'manager.log'), 'w', encoding='utf-8'))
    mgr = subprocess.Popen(
        ['/opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager', '--ros-args',
         '-r', '__ns:=' + NAMESPACE,
         '-p', 'node_names:=[%s]' % NODE,
         '-p', 'autostart:=True',
         '-p', 'bond_timeout:=%s' % BOND_TIMEOUT_S],
        stdout=mgr_log, stderr=subprocess.STDOUT, env=env(), start_new_session=True)
    resources.callback(stop_child, mgr)
    mark('manager_started', pid=mgr.pid)

    formed = False
    t0 = time.monotonic()
    while time.monotonic() - t0 < 20.0:
        node_log.flush()
        with open(os.path.join(out_dir, 'node.log'), encoding='utf-8') as f:
            if 'bond formed' in f.read():
                formed = True
                break
        time.sleep(0.25)
    mark('bond_formed', formed=formed, elapsed_s=round(time.monotonic() - t0, 2))
    # 等两侧连接稳定再杀：bond 刚 formed 就 SIGKILL 会让管理端侧尚未进入心跳期（实测）。
    if formed:
        time.sleep(3.0)
        mark('bond_stable', state=state_of(NODE_PATH))

    # D. 管理端退出 → 看门狗应执行一次 deactivate + cleanup，落到 UNCONFIGURED
    mgr.send_signal(signal.SIGKILL)
    killed_at = time.monotonic()
    mark('manager_killed', at=killed_at)
    mgr.wait(timeout=5)

    reached, last, waited = wait_state(NODE_PATH, 'UNCONFIGURED', timeout_s=25.0)
    mark('after_loss', reached=reached, state=last, waited_s=round(waited, 2))
    # 再多观察一个心跳超时窗口：清理**不得重复**（一次 deactivate + 一次 cleanup）
    time.sleep(BOND_TIMEOUT_S + 1.0)
    mark('after_loss_settled', state=state_of(NODE_PATH))
    node_log.flush()
    with open(os.path.join(out_dir, 'node.log'), encoding='utf-8') as f:
        body = f.read()
    mark('cleanup_counts',
         deactivate_logs=body.count('bond 断开'),
         cleanup_cb=body.count('on_cleanup'),
         errors=body.count('[ERROR]'))

    # E. 再配置 + 激活（清理后应能重新走完）
    for tr, expect in (('configure', 'INACTIVE'), ('activate', 'ACTIVE')):
        got, _ = set_state(NODE_PATH, tr)
        mark('re_transition', transition=tr, result=got)
        mark('re_state', after=tr, state=state_of(NODE_PATH), expected=expect)

    # 收尾
    stop_child(node)

    with open(os.path.join(out_dir, 'node.log'), encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if line.startswith('{"node"'):
                mark('counts', **json.loads(line))

    with open(os.path.join(out_dir, 'timeline.json'), 'w', encoding='utf-8') as f:
        json.dump(timeline, f, ensure_ascii=False, indent=1)

    # 判据逐条判定（ADR-0019）
    # 同名 stage 有多行时取**最后一行**（如 configure / activate 各两轮）
    by = {}
    for row in timeline:
        by[row['stage']] = row
    counts = by.get('counts') or {}
    checks = [
        ('独立运行跨过 bond 超时仍保持状态',
         by.get('standalone_state', {}).get('state') == 'ACTIVE' ==
         by.get('standalone_after_timeout', {}).get('state')),
        ('bond 失联后落到 UNCONFIGURED', reached),
        ('失联清理恰好一次',
         formed and counts.get('deactivate') == 2 and counts.get('cleanup') == 2
         and counts.get('bond_broken') == 1),
        ('清理不重复',
         (by.get('after_loss_settled') or {}).get('state') == 'UNCONFIGURED'),
        ('清理后可重新 configure / activate',
         (by.get('re_state') or {}).get('state') == 'ACTIVE'),
    ]
    failed = [name for name, ok in checks if not ok]
    for name, ok in checks:
        print('%s %s' % ('PASS' if ok else 'FAIL', name))
    print('counts=%s' % json.dumps(counts, ensure_ascii=False))
    return 0 if not failed else 1


if __name__ == '__main__':
    raise SystemExit(main())
