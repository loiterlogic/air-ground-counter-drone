"""Launch inputs and process-scope orchestration for simulation entrypoints.

The entrypoints own CLI validation, DDS policies and their report schemas. This
module uses only the standard library; callers supply the process ownership
primitives so it does not depend on demo or ROS.
"""
from __future__ import annotations

import os
import re
import shlex
import subprocess
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import Mapping


LAUNCH_FILE = 'main.launch.py'
LAUNCH_COMMAND = ('ros2', 'launch', 'agc_task', LAUNCH_FILE)


def gazebo_args(world_sdf, headless):
    # -s disables the client, not sensor rendering. Select the headless
    # rendering path explicitly to preserve sensor performance without a GUI.
    prefix = '-s -r -v 3 --headless-rendering ' if headless else '-r -v 3 '
    return prefix + shlex.quote(world_sdf)


def launch_values(**values):
    """Omit empty overrides so scene/preset/launch defaults still apply."""
    return tuple((name, value) for name, value in values.items() if value)


def validate_run_id(value, *, demo=False):
    # Demo's historical alphabet and episode's report/logger path rules differ.
    pattern = r'[A-Za-z0-9_-]+' if demo else r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}'
    if not isinstance(value, str) or re.fullmatch(pattern, value) is None:
        if demo:
            raise ValueError('demo run_id must contain only ASCII letters, digits, _ or -')
        raise ValueError('run_id must be a single path component (1–128 ASCII letters, digits, ., _, -)')
    return value


def unused_run_dir(parent, run_id, *, demo=False):
    path = os.path.join(parent, validate_run_id(run_id, demo=demo))
    if os.path.lexists(path):
        raise FileExistsError(f'logger run directory already exists: {path}')
    return path


@dataclass(frozen=True)
class SimulationConfig:
    """Resolved inputs and ordered launch overrides, not a ROS scene manifest."""

    headless: bool
    backend: str
    arguments: tuple[tuple[str, str | None], ...]

    @property
    def parameters(self) -> Mapping[str, str]:
        # Match ros2 launch override precedence: the last assignment wins.
        return MappingProxyType({name: value for name, value in self.arguments if value is not None})

    @classmethod
    def resolve(cls, *, root, scene, seed, backend, headless, gui_render_backend,
                arguments=(), extra=(), launch_backend=True, world_sdf=None, gz_args=None):
        if world_sdf is None:
            world_sdf = os.path.join(root, 'install', 'agc_sim', 'share', 'agc_sim', 'worlds',
                                     'agc_world.sdf')
        pairs = [('agc_root', root), ('scene', scene), ('seed', '%d' % seed),
                 ('gz_args', gz_args or gazebo_args(world_sdf, headless)),
                 ('gui_render_backend', gui_render_backend)]
        # An evaluation fidelity preset can supply the backend; don't let the
        # resolved record value become an explicit launch override in that case.
        if launch_backend:
            pairs.append(('backend', backend))
        # Preserve opaque extras verbatim; ROS remains responsible for rejecting them.
        legacy = ((name, value if sep else None) for arg in extra
                  for name, sep, value in [arg.partition(':=')])
        return cls(headless, backend, (*((name, str(value)) for name, value in (*pairs, *arguments)),
                                       *legacy))

    def with_run_id(self, run_id):
        return replace(self, arguments=(*self.arguments, ('run_id_override', run_id)))

    def argv(self):
        return [*LAUNCH_COMMAND, *(name if value is None else f'{name}:={value}'
                                   for name, value in self.arguments)]

    def record(self):
        params = self.parameters
        return {'launch_argv': self.argv(), 'launch_params': dict(params),
                'launch': LAUNCH_FILE, 'mode': 'headless' if self.headless else 'gui', 'scene': params['scene'],
                'seed': int(params['seed']), 'backend': params.get('backend', self.backend),
                'world_map': params.get('world_map', ''), 'px4_run_root': params.get('px4_run_root')}


@dataclass(frozen=True)
class ProcessScope:
    """Own a transient scope, inherit one, or use a private launch process group."""

    lifecycle: object
    command: list[str]
    env: dict[str, str]
    identity: dict | None
    inherited: bool
    backend: str
    reason: str

    @classmethod
    def prepare(cls, lifecycle, argv, env, *, worker_id=None, run_id):
        identity = lifecycle.inherited_scope(env)
        if identity is not None:
            return cls(lifecycle, argv, env, identity, True, 'scope', 'inherited outer user scope')
        command, child_env, identity, backend, reason = lifecycle.prepare_scope(
            argv, env, worker_id=worker_id, run_id=run_id)
        return cls(lifecycle, command, child_env, identity, False, backend, reason)

    @property
    def owns_scope(self):
        return self.identity is not None and not self.inherited

    def record(self):
        return {'scope_unit': self.identity['scope_unit'] if self.identity else None,
                'scope_identity': self.identity, 'scope_inherited': self.inherited,
                'cleanup_backend': self.backend, 'cleanup_reason': self.reason}

    def reap(self, proc, pgid, *, owner, on_tick=None, orphan_cleanup=None, **pgid_options):
        if self.owns_scope:
            return self.lifecycle.reap_scope(self.identity, proc=proc, launch_pgid=pgid,
                                             launch_owner=owner)
        unit = self.identity['scope_unit'] if self.inherited else None
        result = self.lifecycle.reap_process_group(
            pgid, proc=proc, expected=owner, scope_unit=unit, on_tick=on_tick, **pgid_options)
        if orphan_cleanup is not None and self.backend == 'pgid':
            result['orphans'] = orphan_cleanup()
            result['confirmed'] &= not result['orphans']['survivors']
        return result


def spawn(argv, *, env, stdout, cwd=None):
    """Use the child PID as PGID; looking it up can race a fast leader exit."""
    proc = subprocess.Popen(argv, cwd=cwd, env=env, stdout=stdout, stderr=subprocess.STDOUT,
                            start_new_session=True)
    return proc, proc.pid
