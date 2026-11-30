#!/usr/bin/env python3
"""Stop only the recorded demo scope or ownership-verified fallback processes."""

import os
import signal
import sys
import time

import common


def stop(stream=None, force=False):
    stream = stream or sys.stdout
    cur = common.current_instance()

    def say(text):
        print('[stop] ' + text, file=stream, flush=True)

    if not cur:
        say('没有演示实例记录；不按进程名称清场')
        return 0
    instance = cur.get('instance_id')
    sup = cur.get('supervisor_pid')
    def matches_supervisor(pid):
        return common.supervisor_matches(cur, pid)

    if cur.get('state') == 'starting' or cur.get('scope_inherited'):
        # In the startup window the wrapper may not yet be registered. In an inherited
        # scope, let the supervisor write evidence before the outer scope is reclaimed.
        if common.signal_owned_pid(sup, signal.SIGTERM, matches_supervisor):
            deadline = time.monotonic() + (18 if cur.get('scope_inherited') else 4)
            while matches_supervisor(sup) and time.monotonic() < deadline:
                time.sleep(0.1)
            latest = common.current_instance()
            if latest.get('instance_id') != instance:
                say('实例记录已更换；不操作新的演示')
                return 3
            cur = latest
    if cur.get('state') == 'starting' and matches_supervisor(sup):
        say('监督进程仍在启动；未确认回收，请重试')
        return 3

    scope = cur.get('scope_identity')
    unit = cur.get('scope_unit')
    backend = cur.get('cleanup_backend')
    if scope is not None or unit is not None or backend == 'scope':
        # A malformed scope record is not permission to try another cleanup backend.
        if not isinstance(scope, dict) or not unit or scope.get('scope_unit') != unit:
            res = {'confirmed': False, 'error': 'invalid recorded scope identity'}
        else:
            pid = cur.get('launch_pid')
            start_ticks = cur.get('launch_start_ticks')
            stat = common.read_stat(pid) if type(pid) is int and pid > 1 else None
            same_boot = cur.get('supervisor_boot_id') and cur['supervisor_boot_id'] == common.boot_id()
            if (same_boot and start_ticks is not None and stat and stat['state'] != 'Z'
                    and stat['start_ticks'] == start_ticks and common.scope_status(scope)[0] == 'inactive'):
                res = {'confirmed': False, 'error': 'scope not yet visible but launcher is live; retry stop'}
            else:
                if (same_boot and isinstance(instance, str) and instance and
                        not cur.get('scope_inherited')):
                    res = common.reap_scope(
                        scope, launch_pgid=cur.get('launch_pgid'),
                        launch_owner={'AGC_DEMO_OWNER': common.ROOT, 'AGC_DEMO_RUN': instance,
                                      'AGC_WORKER_ID': cur.get('worker_id')})
                else:
                    res = common.reap_scope(scope)
    else:
        pgid = cur.get('launch_pgid')
        expected = None
        if isinstance(instance, str) and instance and backend in ('pgid', 'container'):
            expected = {'AGC_DEMO_OWNER': common.ROOT, 'AGC_DEMO_RUN': instance,
                        'AGC_WORKER_ID': cur.get('worker_id')}
        res = common.reap_process_group(
            pgid, expected=expected,
            on_tick=lambda n, t: say('仍在退出：%d 个进程（%.1fs）' % (n, t)))
        if expected is not None and backend == 'pgid' and res['confirmed']:
            orphan_res = common.reap_orphan_processes(
                expected=expected, keep_pgids={os.getpgrp(), pgid},
                on_tick=lambda n, t: say('仍在退出：%d 个孤儿（%.1fs）' % (n, t)))
            res['orphans'] = orphan_res
            res['confirmed'] &= not orphan_res['survivors']

    if res['confirmed']:
        if common.signal_owned_pid(sup, signal.SIGTERM, matches_supervisor):
            deadline = time.monotonic() + 5
            while matches_supervisor(sup) and time.monotonic() < deadline:
                time.sleep(0.1)
        if matches_supervisor(sup):
            res.update(confirmed=False, error='supervisor still finishing; evidence left intact')

    updated = common.update_instance(dict(state='stopped' if res['confirmed'] else 'leaked',
                                          stopped_at=common.now_iso(), stop_result=res),
                                     instance_id=instance)
    if updated is None:
        say('实例记录已更换；不覆盖新的状态')
        return 3
    run_dir = cur.get('run_dir')
    if run_dir and os.path.commonpath([os.path.realpath(run_dir), common.DEMO_ROOT]) == common.DEMO_ROOT:
        try:
            with open(os.path.join(run_dir, 'stop.txt'), 'a') as note:
                note.write('%s stop: %s %s\n' % (common.now_iso(), res['confirmed'],
                                                res.get('error') or ''))
        except OSError:
            pass
    say('%s：%s；证据保留：%s' % (unit or backend or 'PGID',
                               '已确认退出' if res['confirmed'] else res.get('error', '回收未确认'),
                               run_dir or '?'))
    return 0 if res['confirmed'] else 3


def status(stream=None):
    """Read-only demo scope, process group and residual status."""
    stream = stream or sys.stdout
    cur = common.current_instance()
    if not cur:
        print('[status] 没有演示实例记录', file=stream)
    else:
        sup = cur.get('supervisor_pid')
        print('[status] 实例=%s 状态=%s 目录=%s' % (cur.get('instance_id'), cur.get('state'),
                                                  cur.get('run_dir')), file=stream)
        print('[status] 监督 pid=%s（%s） 启动 pgid=%s'
              % (sup, '存活' if common.supervisor_matches(cur, sup) else '未确认存活',
                 cur.get('launch_pgid')), file=stream)
        if cur.get('scope_unit'):
            state, reason = common.scope_status(cur.get('scope_identity'))
            print('[status] scope=%s %s %s' % (cur['scope_unit'], state, reason or ''), file=stream)
    procs = common.project_processes()
    print('[status] 本项目特征进程（全机只读扫描）：%d' % len(procs), file=stream)
    for p in procs[:10]:
        print('[status]   pid %-7d [%s] %s' % (p['pid'], p['rule'], p['cmd'][:100]), file=stream)
    return 0
