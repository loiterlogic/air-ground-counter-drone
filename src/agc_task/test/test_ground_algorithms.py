"""判据：地面算法单一登记表、launch 透传与工作台目录一致性（ADR-0048 / ADR-0056）。
"""

from pathlib import Path
import importlib.util
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
LAUNCH_DIR = ROOT / 'src' / 'agc_task' / 'launch'
DEMO_DIR = ROOT / 'scripts' / 'demo'


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_registry_loads_via_composition_facade():
    comp = _load_module('composition_algo_test', LAUNCH_DIR / 'composition.py')
    doc = comp.load_ground_algorithms()
    assert doc['defaults']['planner'] in doc['planners']
    assert doc['defaults']['trajectory_tracker'] in doc['trajectory_trackers']

    resolved = comp.resolve_ground_algorithms('rl')
    assert resolved['planner'] == 'hybrid_astar'
    assert resolved['planner_algorithm'] == 'hybrid_astar_se2'
    assert resolved['planner_mode'] == 'host_plugin'
    assert resolved['trajectory_tracker'] == 'onboard'
    assert resolved['tracker_algorithm'] == 'samson'
    assert resolved['tracker_mode'] == 'host_plugin'
    assert resolved['launch_args']['planner_algorithm'] == 'hybrid_astar_se2'
    assert resolved['launch_args']['tracker_algorithm'] == 'samson'
    assert resolved['launch_args']['planner_node_pkg'] == ''
    assert resolved['launch_args']['tracker_node_pkg'] == ''


def test_registry_rejects_unknown_and_mismatched_command_source():
    comp = _load_module('composition_algo_reject', LAUNCH_DIR / 'composition.py')
    with pytest.raises(RuntimeError, match='未知地面路径规划算法'):
        comp.resolve_ground_algorithms('rl', planner='no_such_planner')
    with pytest.raises(RuntimeError, match='未知地面轨迹跟踪算法'):
        comp.resolve_ground_algorithms('rl', trajectory_tracker='no_such_tracker')
    with pytest.raises(RuntimeError, match='只适用于主导航实现'):
        comp.resolve_ground_algorithms('baseline', planner='hybrid_astar')
    with pytest.raises(RuntimeError, match='只适用于主导航实现'):
        comp.resolve_ground_algorithms('baseline', trajectory_tracker='onboard')


def test_registry_supports_host_plugin_and_standalone_node_modes(tmp_path):
    cfg_dir = tmp_path / 'config'
    cfg_dir.mkdir()
    sample = {
        'defaults': {'planner': 'hybrid_astar', 'trajectory_tracker': 'onboard'},
        'planners': {
            'hybrid_astar': {
                'label': 'Hybrid A*',
                'mode': 'host_plugin',
                'algorithm_id': 'hybrid_astar_se2',
                'command_sources': ['rl'],
                'retirement_rule': 'default',
            },
            'py_planner': {
                'label': 'Python Planner',
                'mode': 'standalone_node',
                'package': 'custom_pkg',
                'executable': 'py_planner_node',
                'params_file': '/tmp/custom_planner.yaml',
                'command_sources': ['rl'],
                'retirement_rule': 'experimental',
            },
        },
        'trajectory_trackers': {
            'onboard': {
                'label': 'Samson',
                'mode': 'host_plugin',
                'algorithm_id': 'samson',
                'command_sources': ['rl'],
                'retirement_rule': 'default',
            },
            'cpp_mpc': {
                'label': 'C++ MPC',
                'mode': 'standalone_node',
                'package': 'agc_ground',
                'executable': 'mpc_tracker_node',
                'command_sources': ['rl'],
                'retirement_rule': 'experimental',
            },
        },
    }
    (cfg_dir / 'ground_algorithms.yaml').write_text(
        yaml.safe_dump(sample, allow_unicode=True), encoding='utf-8')

    comp = _load_module('composition_algo_modes', LAUNCH_DIR / 'composition.py')
    res = comp.resolve_ground_algorithms(
        'rl', planner='py_planner', trajectory_tracker='cpp_mpc', task_share=str(tmp_path))
    assert res['planner_mode'] == 'standalone_node'
    assert res['launch_args']['planner_node_pkg'] == 'custom_pkg'
    assert res['launch_args']['planner_node_exe'] == 'py_planner_node'
    assert res['launch_args']['planner_params_file'] == '/tmp/custom_planner.yaml'
    assert res['tracker_mode'] == 'standalone_node'
    assert res['launch_args']['tracker_node_pkg'] == 'agc_ground'
    assert res['launch_args']['tracker_node_exe'] == 'mpc_tracker_node'


def test_demo_and_workbench_catalog_match_registry():
    comp = _load_module('composition_algo_wb', LAUNCH_DIR / 'composition.py')
    expected = comp.ground_algorithm_catalog()
    sys.path.insert(0, str(DEMO_DIR))
    try:
        demo_main = _load_module('demo_main_algo_test', DEMO_DIR / 'main.py')
        wb = _load_module('demo_wb_algo_test', DEMO_DIR / 'workbench.py')
        ws = _load_module('demo_ws_algo_test', DEMO_DIR / 'workbench_status.py')
    finally:
        if str(DEMO_DIR) in sys.path:
            sys.path.remove(str(DEMO_DIR))
    assert demo_main.ground_algorithm_catalog()['planners'] == expected['planners']
    assert demo_main.ground_algorithm_catalog()['trajectory_trackers'] == expected['trajectory_trackers']
    assert wb.PLANNERS == expected['planners']
    assert wb.TRAJECTORY_TRACKERS == expected['trajectory_trackers']
    assert ws.ALGORITHMS['planner'] == expected['planners'][expected['defaults']['planner']]
    assert ws.ALGORITHMS['tracking'] == expected['trajectory_trackers'][expected['defaults']['trajectory_tracker']]


def test_air_algorithm_registry_and_resolution():
    comp = _load_module('composition_air_algo_test', LAUNCH_DIR / 'composition.py')
    doc = comp.load_air_algorithms()
    assert doc['defaults']['air_follower'] in doc['air_followers']
    assert doc['defaults']['air_controller'] in doc['air_controllers']

    resolved = comp.resolve_air_algorithms(own_present=True)
    assert resolved['air_follower'] == 'radial_standoff'
    assert resolved['air_follower_algorithm'] == 'radial_standoff'
    assert resolved['air_controller'] == 'lqr'
    assert resolved['air_controller_plugin'] == 'agc_control/LqrController'
    assert resolved['air_param_overrides'] == {
        'standoff_follower': {'follower_algorithm': 'radial_standoff'},
        'trajectory_tracker': {'controller_plugin': 'agc_control/LqrController'},
    }

    none_res = comp.resolve_air_algorithms(own_present=False)
    assert none_res['air_follower'] is None
    assert none_res['air_param_overrides'] == {}

    with pytest.raises(RuntimeError, match='未知空中跟随算法'):
        comp.resolve_air_algorithms(air_follower='no_such_follower', own_present=True)
    with pytest.raises(RuntimeError, match='未知空中控制器算法'):
        comp.resolve_air_algorithms(air_controller='no_such_ctrl', own_present=True)
    with pytest.raises(RuntimeError, match='启用己方无人机'):
        comp.resolve_air_algorithms(air_follower='radial_standoff', own_present=False)

    sys.path.insert(0, str(DEMO_DIR))
    try:
        demo_main = _load_module('demo_main_air_algo_test', DEMO_DIR / 'main.py')
    finally:
        if str(DEMO_DIR) in sys.path:
            sys.path.remove(str(DEMO_DIR))
    expected_air = comp.air_algorithm_catalog()
    assert demo_main.air_algorithm_catalog()['air_followers'] == expected_air['air_followers']
    assert demo_main.air_algorithm_catalog()['air_controllers'] == expected_air['air_controllers']
