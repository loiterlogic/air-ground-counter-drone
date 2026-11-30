#!/usr/bin/env python3
"""地面路径规划与轨迹跟踪算法登记解析（ADR-0048 / ADR-0056 / ADR-0062）。"""

import os
from pathlib import Path

import yaml

GROUND_ALGORITHMS_FILE = 'ground_algorithms.yaml'
AIR_ALGORITHMS_FILE = 'air_algorithms.yaml'
_VALID_MODES = ('host_plugin', 'standalone_node')


def _default_task_config_dir():
    source_config = Path(__file__).resolve().parents[1] / 'config'
    if source_config.is_dir():
        return source_config
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('agc_task')) / 'config'


def _validate_entry(kind, key, spec):
    if not isinstance(spec, dict):
        raise RuntimeError(f'ground_algorithms.yaml: {kind}.{key} 必须是映射')
    mode = str(spec.get('mode') or '').strip()
    if mode not in _VALID_MODES:
        raise RuntimeError(
            f'ground_algorithms.yaml: {kind}.{key}.mode 非法（{mode!r}，可用：{_VALID_MODES}）')
    label = str(spec.get('label') or '').strip()
    if not label:
        raise RuntimeError(f'ground_algorithms.yaml: {kind}.{key}.label 不能为空')
    if not str(spec.get('retirement_rule') or '').strip():
        raise RuntimeError(f'ground_algorithms.yaml: {kind}.{key}.retirement_rule 不能为空')
    sources = spec.get('command_sources')
    if not isinstance(sources, list) or not sources:
        raise RuntimeError(f'ground_algorithms.yaml: {kind}.{key}.command_sources 必须是非空列表')
    if mode == 'host_plugin':
        if not str(spec.get('algorithm_id') or '').strip():
            raise RuntimeError(f'ground_algorithms.yaml: {kind}.{key} 缺少 algorithm_id')
    else:
        if not str(spec.get('package') or '').strip() or not str(spec.get('executable') or '').strip():
            raise RuntimeError(
                f'ground_algorithms.yaml: {kind}.{key} 为 standalone_node 时必须提供 package 与 executable')


def load_ground_algorithms(task_share=None):
    """加载并校验 ground_algorithms.yaml。"""
    if task_share:
        cfg_path = Path(task_share) / 'config' / GROUND_ALGORITHMS_FILE
    else:
        cfg_path = _default_task_config_dir() / GROUND_ALGORITHMS_FILE
    if not cfg_path.is_file():
        raise RuntimeError(f'缺少地面算法登记文件：{cfg_path}')
    doc = yaml.safe_load(cfg_path.read_text(encoding='utf-8')) or {}
    defaults = doc.get('defaults') or {}
    planners = doc.get('planners') or {}
    trackers = doc.get('trajectory_trackers') or {}
    if not planners or not trackers:
        raise RuntimeError('ground_algorithms.yaml 必须至少各登记一个 planner 与 trajectory_tracker')
    for key, spec in planners.items():
        _validate_entry('planners', key, spec)
    for key, spec in trackers.items():
        _validate_entry('trajectory_trackers', key, spec)
    def_p = str(defaults.get('planner') or '').strip()
    def_t = str(defaults.get('trajectory_tracker') or '').strip()
    if def_p not in planners:
        raise RuntimeError(f'ground_algorithms.yaml 默认 planner 未登记：{def_p!r}')
    if def_t not in trackers:
        raise RuntimeError(f'ground_algorithms.yaml 默认 trajectory_tracker 未登记：{def_t!r}')
    return {
        'source': str(cfg_path),
        'defaults': {'planner': def_p, 'trajectory_tracker': def_t},
        'planners': planners,
        'trajectory_trackers': trackers,
    }


def ground_algorithm_catalog(task_share=None):
    """返回供 CLI 与工作台使用的登记目录与默认项。"""
    doc = load_ground_algorithms(task_share)
    return {
        'planners': {k: str(v['label']) for k, v in doc['planners'].items()},
        'trajectory_trackers': {k: str(v['label']) for k, v in doc['trajectory_trackers'].items()},
        'defaults': dict(doc['defaults']),
        'raw': doc,
    }


def _launch_args_for(prefix, spec):
    if not spec:
        return {}
    mode = spec['mode']
    params_file = str(spec.get('params_file') or '').strip()
    if mode == 'host_plugin':
        return {
            f'{prefix}_algorithm': str(spec['algorithm_id']).strip(),
            f'{prefix}_node_pkg': '',
            f'{prefix}_node_exe': '',
            f'{prefix}_params_file': params_file,
        }
    return {
        f'{prefix}_algorithm': str(spec.get('algorithm_id') or '').strip(),
        f'{prefix}_node_pkg': str(spec['package']).strip(),
        f'{prefix}_node_exe': str(spec['executable']).strip(),
        f'{prefix}_params_file': params_file,
    }


def resolve_ground_algorithms(command_source, planner='', trajectory_tracker='',
                              task_share=None, entities='all'):
    """校验并解析地面路径规划与轨迹跟踪配置，生成 launch 透传参数与 manifest 记录。"""
    p_in = (planner or '').strip()
    t_in = (trajectory_tracker or '').strip()
    if (p_in or t_in) and command_source != 'rl':
        raise RuntimeError('工作台规划和跟踪算法只适用于主导航实现')
    if entities != 'all':
        return {
            'planner': None,
            'planner_algorithm': None,
            'planner_mode': None,
            'planner_label': None,
            'trajectory_tracker': None,
            'tracker_algorithm': None,
            'tracker_mode': None,
            'tracker_label': None,
            'launch_args': {},
        }
    if command_source == 'baseline':
        return {
            'planner': 'navfn',
            'planner_algorithm': 'nav2_navfn_planner::NavfnPlanner',
            'planner_mode': 'baseline',
            'planner_label': 'Navfn',
            'trajectory_tracker': 'lqr',
            'tracker_algorithm': 'agc_control/LqrController',
            'tracker_mode': 'baseline',
            'tracker_label': 'LQR',
            'launch_args': {},
        }
    if command_source != 'rl':
        return {
            'planner': None,
            'planner_algorithm': None,
            'planner_mode': None,
            'planner_label': None,
            'trajectory_tracker': None,
            'tracker_algorithm': None,
            'tracker_mode': None,
            'tracker_label': None,
            'launch_args': {},
        }

    doc = load_ground_algorithms(task_share)
    p_key = p_in or doc['defaults']['planner']
    t_key = t_in or doc['defaults']['trajectory_tracker']
    if p_key not in doc['planners']:
        raise RuntimeError(
            '未知地面路径规划算法：%r（已登记：%s）'
            % (p_key, ', '.join(sorted(doc['planners']))))
    if t_key not in doc['trajectory_trackers']:
        raise RuntimeError(
            '未知地面轨迹跟踪算法：%r（已登记：%s）'
            % (t_key, ', '.join(sorted(doc['trajectory_trackers']))))
    p_spec = doc['planners'][p_key]
    t_spec = doc['trajectory_trackers'][t_key]
    if command_source not in p_spec['command_sources']:
        raise RuntimeError(
            f'规划算法 {p_key!r} 不支持 command_source={command_source!r}')
    if command_source not in t_spec['command_sources']:
        raise RuntimeError(
            f'轨迹跟踪算法 {t_key!r} 不支持 command_source={command_source!r}')

    launch_args = {}
    launch_args.update(_launch_args_for('planner', p_spec))
    launch_args.update(_launch_args_for('tracker', t_spec))
    return {
        'planner': p_key,
        'planner_algorithm': str(p_spec.get('algorithm_id') or p_key).strip(),
        'planner_mode': str(p_spec['mode']).strip(),
        'planner_label': str(p_spec['label']).strip(),
        'trajectory_tracker': t_key,
        'tracker_algorithm': str(t_spec.get('algorithm_id') or t_key).strip(),
        'tracker_mode': str(t_spec['mode']).strip(),
        'tracker_label': str(t_spec['label']).strip(),
        'launch_args': launch_args,
    }


def _validate_air_entry(kind, key, spec, required_field):
    if not isinstance(spec, dict):
        raise RuntimeError(f'air_algorithms.yaml: {kind}.{key} 必须是映射')
    if not str(spec.get('label') or '').strip():
        raise RuntimeError(f'air_algorithms.yaml: {kind}.{key}.label 不能为空')
    if not str(spec.get(required_field) or '').strip():
        raise RuntimeError(f'air_algorithms.yaml: {kind}.{key}.{required_field} 不能为空')
    if not str(spec.get('retirement_rule') or '').strip():
        raise RuntimeError(f'air_algorithms.yaml: {kind}.{key}.retirement_rule 不能为空')


def load_air_algorithms(task_share=None):
    """加载并校验 air_algorithms.yaml。"""
    if task_share:
        cfg_path = Path(task_share) / 'config' / AIR_ALGORITHMS_FILE
    else:
        cfg_path = _default_task_config_dir() / AIR_ALGORITHMS_FILE
    if not cfg_path.is_file():
        raise RuntimeError(f'缺少空中算法登记文件：{cfg_path}')
    doc = yaml.safe_load(cfg_path.read_text(encoding='utf-8')) or {}
    defaults = doc.get('defaults') or {}
    followers = doc.get('air_followers') or {}
    controllers = doc.get('air_controllers') or {}
    if not followers or not controllers:
        raise RuntimeError('air_algorithms.yaml 必须至少各登记一个 air_follower 与 air_controller')
    for key, spec in followers.items():
        _validate_air_entry('air_followers', key, spec, 'algorithm_id')
    for key, spec in controllers.items():
        _validate_air_entry('air_controllers', key, spec, 'plugin')
    def_f = str(defaults.get('air_follower') or '').strip()
    def_c = str(defaults.get('air_controller') or '').strip()
    if def_f not in followers:
        raise RuntimeError(f'air_algorithms.yaml 默认 air_follower 未登记：{def_f!r}')
    if def_c not in controllers:
        raise RuntimeError(f'air_algorithms.yaml 默认 air_controller 未登记：{def_c!r}')
    return {
        'source': str(cfg_path),
        'defaults': {'air_follower': def_f, 'air_controller': def_c},
        'air_followers': followers,
        'air_controllers': controllers,
    }


def air_algorithm_catalog(task_share=None):
    """返回供 CLI 与工作台使用的空中算法登记目录。"""
    doc = load_air_algorithms(task_share)
    return {
        'air_followers': {k: str(v['label']) for k, v in doc['air_followers'].items()},
        'air_controllers': {k: str(v['label']) for k, v in doc['air_controllers'].items()},
        'defaults': dict(doc['defaults']),
        'raw': doc,
    }


def resolve_air_algorithms(air_follower='', air_controller='', task_share=None, own_present=True):
    """校验并解析空中跟随与控制器插件配置，产出 air_merged 覆盖项与 manifest 记录。"""
    f_in = (air_follower or '').strip()
    c_in = (air_controller or '').strip()
    if not own_present:
        if f_in or c_in:
            raise RuntimeError('空中算法参数仅在启用己方无人机（backend=full 且 entities!=target）时适用')
        return {
            'air_follower': None,
            'air_follower_algorithm': None,
            'air_controller': None,
            'air_controller_plugin': None,
            'air_param_overrides': {},
        }
    doc = load_air_algorithms(task_share)
    f_key = f_in or doc['defaults']['air_follower']
    c_key = c_in or doc['defaults']['air_controller']
    if f_key not in doc['air_followers']:
        raise RuntimeError(
            '未知空中跟随算法：%r（已登记：%s）'
            % (f_key, ', '.join(sorted(doc['air_followers']))))
    if c_key not in doc['air_controllers']:
        raise RuntimeError(
            '未知空中控制器算法：%r（已登记：%s）'
            % (c_key, ', '.join(sorted(doc['air_controllers']))))
    f_spec = doc['air_followers'][f_key]
    c_spec = doc['air_controllers'][c_key]
    f_algo = str(f_spec['algorithm_id']).strip()
    c_plugin = str(c_spec['plugin']).strip()
    return {
        'air_follower': f_key,
        'air_follower_algorithm': f_algo,
        'air_controller': c_key,
        'air_controller_plugin': c_plugin,
        'air_param_overrides': {
            'standoff_follower': {'follower_algorithm': f_algo},
            'trajectory_tracker': {'controller_plugin': c_plugin},
        },
    }
