"""Offline clock-domain contract guard for core control, planning, safety, and FSM sources.

Ensures:
1. Core C++ nodes do not introduce unannotated `create_wall_timer` or `steady_clock` calls.
   Only explicitly justified compute-budget profiling, log throttling, or process-liveness
   watchdogs (marked with `wall_clock_ok:` on the same or preceding line) are permitted.
2. Core Python business nodes do not introduce unannotated `time.monotonic()` / `time.sleep()`.
3. Both `main.launch.py` and `air_bringup.launch.py` propagate `use_sim_time` to
   `nav2_lifecycle_manager`.
"""

from __future__ import annotations

from pathlib import Path
import re


ROOT = Path(__file__).resolve().parents[3]

CORE_CPP_SOURCES = (
    'src/agc_air/include/agc_air/agc_lifecycle_node.hpp',
    'src/agc_air/src/standoff_follower.cpp',
    'src/agc_air/src/takeoff_controller.cpp',
    'src/agc_air/src/trajectory_tracker.cpp',
    'src/agc_ground/src/ground_safety_filter.cpp',
    'src/agc_ground/src/ground_drive_relay.cpp',
    'src/agc_ground/src/hybrid_astar_se2_planner.cpp',
    'src/agc_ground/src/ground_baseline.cpp',
    'src/agc_task/src/task_manager.cpp',
    'src/agc_task/src/link_loss_gate.cpp',
    'src/agc_task/src/target_takeoff_guard.cpp',
    'src/agc_perception/src/map_adapter.cpp',
    'src/agc_perception/src/gt_adapter.cpp',
    'src/agc_perception/src/nadir_projection.cpp',
    'src/agc_sim/src/sim_step_controller.cpp',
    'src/agc_sim/src/agc_cmd_deadman.cpp',
    'src/agc_sim/include/agc_sim/cmd_deadman_core.hpp',
)

CORE_PYTHON_SOURCES = (
    'src/agc_rl/agc_rl/inference_node.py',
    'src/agc_rl/agc_rl/high_level_node.py',
    'src/agc_task/scripts/link_loss_monitor.py',
)

_CPP_FORBIDDEN = re.compile(r'\b(create_wall_timer|steady_clock)\b')
_PY_FORBIDDEN = re.compile(r'\btime\.(monotonic|sleep)\b')


def _strip_cpp_comment(line: str) -> str:
    return line.split('//', 1)[0]


def _strip_py_comment(line: str) -> str:
    return line.split('#', 1)[0]


def _has_whitelist_marker(lines: list[str], idx: int) -> bool:
    window = lines[max(0, idx - 2):idx + 1]
    return any('wall_clock_ok:' in item for item in window)


def test_core_cpp_sources_enforce_simulation_clock_domain():
    violations: list[str] = []
    for rel in CORE_CPP_SOURCES:
        path = ROOT / rel
        assert path.is_file(), f'missing core source: {rel}'
        lines = path.read_text(encoding='utf-8').splitlines()
        for idx, line in enumerate(lines):
            code = _strip_cpp_comment(line)
            match = _CPP_FORBIDDEN.search(code)
            if match and not _has_whitelist_marker(lines, idx):
                violations.append(f'{rel}:{idx + 1}: unannotated {match.group(1)}: {line.strip()}')
    assert not violations, 'Unannotated wall-clock usage in core C++ sources:\n' + '\n'.join(violations)


def test_core_python_nodes_enforce_simulation_clock_domain():
    violations: list[str] = []
    for rel in CORE_PYTHON_SOURCES:
        path = ROOT / rel
        assert path.is_file(), f'missing core source: {rel}'
        lines = path.read_text(encoding='utf-8').splitlines()
        for idx, line in enumerate(lines):
            code = _strip_py_comment(line)
            match = _PY_FORBIDDEN.search(code)
            if match and not _has_whitelist_marker(lines, idx):
                violations.append(f'{rel}:{idx + 1}: unannotated {match.group(0)}: {line.strip()}')
    assert not violations, 'Unannotated wall-clock usage in core Python nodes:\n' + '\n'.join(violations)


def test_lifecycle_manager_receives_use_sim_time_from_both_launch_entries():
    shared = (ROOT / 'src/agc_air/agc_air/control_launch.py').read_text(encoding='utf-8')
    assert "package='nav2_lifecycle_manager'" in shared
    assert "'use_sim_time': use_sim_time" in shared
    for rel in ('src/agc_air/launch/air_bringup.launch.py',
                'src/agc_task/launch/main.launch.py'):
        assert 'air_control_actions(' in (ROOT / rel).read_text(encoding='utf-8')
