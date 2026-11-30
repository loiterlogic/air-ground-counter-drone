#!/usr/bin/env python3
"""Process envelope for local headless runs; preserves host PID/PGID ownership."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import shutil
import sys

import worker_isolation

_ISOLATED = 'AGC_WORKER_SHM_ISOLATED'
_SCOPED = 'AGC_RUN_IN_RESOURCE_SCOPE'
_DDS = 'AGC_DDS_TRANSPORT_POLICY'


def _scope_properties(env):
    props = []
    for key, prop, pattern in (
        ('AGC_RUN_MEMORY_MAX', 'MemoryMax', r'[1-9][0-9]*[KMGT]?'),
        ('AGC_RUN_CPU_QUOTA', 'CPUQuota', r'[1-9][0-9]*%'),
    ):
        value = env.get(key, '')
        if value:
            if not re.fullmatch(pattern, value):
                raise ValueError(f'{key} has an invalid value: {value!r}')
            props.extend(('--property', f'{prop}={value}'))
    return props


def build_command(argv, env, *, isolate, resource_scope):
    """Return the wrapped command and copied env; never retry after starting it."""
    command, child_env = list(argv), dict(env)
    mode = env.get('AGC_SINGLE_ISOLATION', 'auto')
    if isolate and mode not in ('auto', 'off', 'required'):
        raise ValueError('AGC_SINGLE_ISOLATION must be auto, off, or required')

    scope = []
    if resource_scope and env.get(_SCOPED) != '1':
        props = _scope_properties(env)
        if props:
            systemd = shutil.which('systemd-run')
            if not systemd or not Path('/sys/fs/cgroup/cgroup.controllers').is_file():
                raise RuntimeError('requested resource limits require systemd-run and cgroup v2')
            scope = [systemd, '--user', '--scope', '--quiet', *props, '--']
            child_env[_SCOPED] = '1'

    if isolate and mode != 'off' and env.get(_ISOLATED) != '1':
        auto_dds = env.get(_DDS, 'auto').strip().lower() in ('', 'auto')
        if auto_dds and not shutil.which('fastdds'):
            ok, reason = False, 'fastdds discovery is not installed'
        else:
            ok, reason = worker_isolation.probe_unshare_capability(private_tmp=False)
        if ok:
            if auto_dds:
                child_env[_DDS] = 'discovery-server'
            command = worker_isolation.build_unshare_command(
                command, worker_id='single', private_tmp=False)
            print('[runtime] private /dev/shm and loopback network enabled', file=sys.stderr)
        elif mode == 'required':
            raise RuntimeError(f'required namespace unavailable: {reason}')
        else:
            print(f'[runtime] namespace unavailable; retaining host DDS policy: {reason}',
                  file=sys.stderr)
    return scope + command, child_env


def enter(argv, *, isolate=False, resource_scope=True):
    command, env = build_command(argv, os.environ, isolate=isolate, resource_scope=False)
    # Each episode normally owns a launch scope; when unshare wraps the entire
    # runner, the parent must own and reap the outer scope instead.
    if command != list(argv):
        run_envelope(command, env, resource_scope=resource_scope)


def run_envelope(command, env, *, resource_scope=True):
    common = worker_isolation.lifecycle_module()
    if resource_scope and common.inherited_scope(env) is None:
        command, env, scope, backend, reason = common.prepare_scope(
            command, env, worker_id=env.get('AGC_WORKER_ID') or None,
            run_id='envelope')
        if scope:
            raise SystemExit(worker_isolation.run_scope_command(command, env, scope))
        print(f'[runtime] WARN fallback {backend}: {reason}', file=sys.stderr)
    os.execvpe(command[0], command, env)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--isolate', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('missing command after --')
    try:
        wrapped, env = build_command(command, os.environ, isolate=args.isolate, resource_scope=False)
        run_envelope(wrapped, env)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
