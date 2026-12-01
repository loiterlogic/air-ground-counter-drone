#!/usr/bin/env python3
"""Process envelope for local headless runs; preserves host PID/PGID ownership."""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import re
import secrets
import shutil
import socket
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


def _private_host_discovery(env):
    # An ephemeral loopback UDP port keeps this run out of the shared DDS discovery graph.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    env.update({_DDS: 'discovery-server', 'AGC_DDS_DISCOVERY_PORT': str(port),
                'AGC_DDS_DISCOVERY_UDP_ONLY': '1', 'AGC_DDS_DISCOVERY_ID': '0',
                'GZ_PARTITION': 'agc_demo_' + secrets.token_hex(12)})


def build_command(argv, env, *, isolate, resource_scope, host_discovery=False):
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

    auto_dds = env.get(_DDS, 'auto').strip().lower() in ('', 'auto')
    isolated = env.get(_ISOLATED) == '1'
    if isolate and mode != 'off' and not isolated:
        if auto_dds and not shutil.which('fast-discovery-server'):
            ok, reason = False, 'fast-discovery-server is not installed'
        else:
            ok, reason = worker_isolation.probe_unshare_capability(private_tmp=False)
        if ok:
            if auto_dds:
                child_env[_DDS] = 'discovery-server'
                child_env.pop('AGC_DDS_DISCOVERY_UDP_ONLY', None)
            command = worker_isolation.build_unshare_command(
                command, worker_id='single', private_tmp=False)
            isolated = True
            print('[runtime] private /dev/shm and loopback network enabled', file=sys.stderr)
        elif mode == 'required':
            raise RuntimeError(f'required namespace unavailable: {reason}')
        else:
            print(f'[runtime] namespace unavailable: {reason}', file=sys.stderr)
    if host_discovery and auto_dds and not isolated:
        if not shutil.which('fast-discovery-server'):
            raise RuntimeError('private demo discovery requires fast-discovery-server (ros-jazzy-fastrtps)')
        _private_host_discovery(child_env)
        print('[runtime] private loopback discovery and Gazebo partition enabled (UDP only)',
              file=sys.stderr)
    return scope + command, child_env


def enter(argv, *, isolate=False, resource_scope=True):
    command, env = build_command(argv, os.environ, isolate=isolate, resource_scope=False)
    # Each episode normally owns a launch scope; when unshare wraps the entire
    # runner, the parent must own and reap the outer scope instead.
    if command != list(argv) or _hard_timeout_s(env) is not None:
        run_envelope(command, env, resource_scope=resource_scope)


def _hard_timeout_s(env):
    """Independent outer deadline (seconds); empty = legacy unbounded wait."""
    raw = str(env.get('AGC_ENVELOPE_HARD_TIMEOUT_S', '') or '').strip()
    if not raw:
        return None
    value = float(raw)
    if not math.isfinite(value) or value <= 0:
        raise ValueError('AGC_ENVELOPE_HARD_TIMEOUT_S must be finite positive seconds')
    return value


def run_envelope(command, env, *, resource_scope=True):
    timeout = _hard_timeout_s(env)
    common = worker_isolation.lifecycle_module()
    if resource_scope and common.inherited_scope(env) is None:
        command, env, scope, backend, reason = common.prepare_scope(
            command, env, worker_id=env.get('AGC_WORKER_ID') or None,
            run_id='envelope')
        if scope:
            # The supervised runner re-enters enter(); only the outer owner
            # should consume this request, never a nested/inherited scope.
            child_env = dict(env)
            child_env.pop('AGC_ENVELOPE_HARD_TIMEOUT_S', None)
            evidence = {}
            code = worker_isolation.run_scope_command(
                command, child_env, scope, timeout=timeout, evidence=evidence)
            if evidence.get('hard_timeout'):
                print(f'[runtime] hard deadline {timeout:g}s exceeded; '
                      f'scope={scope["scope_unit"]} cleanup_confirmed={evidence["confirmed"]}',
                      file=sys.stderr)
            raise SystemExit(code)
        if timeout is not None:
            raise RuntimeError(f'AGC_ENVELOPE_HARD_TIMEOUT_S requires a new owned user scope: {reason}')
        print(f'[runtime] WARN fallback {backend}: {reason}', file=sys.stderr)
    if timeout is not None:
        raise RuntimeError('AGC_ENVELOPE_HARD_TIMEOUT_S requires a new owned user scope')
    os.execvpe(command[0], command, env)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--isolate', action='store_true')
    parser.add_argument('--host-discovery', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('missing command after --')
    try:
        wrapped, env = build_command(command, os.environ, isolate=args.isolate,
                                     resource_scope=False, host_discovery=args.host_discovery)
        run_envelope(wrapped, env)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
