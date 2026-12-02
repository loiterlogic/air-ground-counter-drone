"""Launch actions for process-based readiness and shutdown checks."""

import subprocess

from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown


def start_after_gate(gate, actions, label):
    def on_gate_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason=f'{label} 就绪失败'))]
        return actions

    return [RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=on_gate_exit)), gate]


def pause_world_on_shutdown(_event, context):
    """Wait for Gazebo to stop advancing physics before launch signals PX4."""
    # A separate Transport client's discovery and signal handling are independent
    # of the shutting-down ROS launch. It inherits the launch's Gazebo partition.
    env = dict(context.environment)
    try:
        requested = subprocess.run(
            ['gz', 'service', '-s', '/world/agc_world/control', '--reqtype', 'gz.msgs.WorldControl',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '1200', '--req', 'pause: true'],
            env=env, capture_output=True, text=True, timeout=2.0)
        outcome = 'unconfirmed (world control did not accept pause)'
        if requested.returncode == 0 and 'data: true' in requested.stdout.splitlines():
            stats = subprocess.run(
                ['gz', 'topic', '-e', '-t', '/world/agc_world/stats', '-d', '0.5'],
                env=env, capture_output=True, text=True, timeout=1.5)
            outcome = ('confirmed' if stats.returncode == 0 and 'paused: true' in stats.stdout.splitlines()
                       else 'unconfirmed (no paused world statistics)')
    except (OSError, subprocess.TimeoutExpired) as exc:
        outcome = f'unconfirmed ({exc})'
    print(f'[world_bringup] shutdown physics pause: {outcome}', flush=True)
    return []
