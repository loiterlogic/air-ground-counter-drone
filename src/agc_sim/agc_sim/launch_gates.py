"""Launch actions for process-based readiness checks."""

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
