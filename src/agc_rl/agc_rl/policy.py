"""RL 局部策略抽象与按名注册表（纯逻辑，不依赖 ROS）。见 ADR-0004。
"""

from contextlib import contextmanager
import json
import os

from agc_rl import interface

DEFAULT_POLICY_ID = 'deterministic_go_to_goal'


class Policy:
    """策略基类：只暴露 `load` 与 `act`（接口冻结，供推理节点调用）。"""

    name = 'base'

    def load(self, path):
        raise NotImplementedError

    def act(self, obs, num_sectors):
        raise NotImplementedError


class DeterministicPolicy(Policy):
    """最简确定性策略（可加载 JSON 参数）。"""

    name = DEFAULT_POLICY_ID

    DEFAULTS = {
        'name': DEFAULT_POLICY_ID,
        'avoid_obstacles': False,
        'safe_distance_norm': 0.35,
        'forward_half_width_sectors': 1,
        'prefer_side': 'left',
    }

    def __init__(self):
        self.params = dict(self.DEFAULTS)

    def load(self, path):
        if not path:
            return
        with open(os.path.expanduser(path), 'r', encoding='utf-8') as fh:
            loaded = json.load(fh)
        name = loaded.get('algorithm') or loaded.get('name')
        if name and name != self.name:
            raise ValueError(
                "policy '%s' 与加载器 '%s' 不匹配" % (name, self.name))
        self.params.update({k: v for k, v in loaded.items() if k not in ('name', 'algorithm')})

    def act(self, obs, num_sectors):
        if not bool(self.params['avoid_obstacles']):
            return 0
        half = int(self.params['forward_half_width_sectors'])
        forward = interface.forward_clearance(obs, num_sectors, half)
        if forward >= float(self.params['safe_distance_norm']):
            return 0
        left = interface.side_clearance(obs, num_sectors, +1)
        right = interface.side_clearance(obs, num_sectors, -1)
        if left > right:
            return 1
        if right > left:
            return 2
        return 1 if self.params['prefer_side'] == 'left' else 2


_REGISTRY = {
    DEFAULT_POLICY_ID: DeterministicPolicy,
}


def register_policy(name, factory, *, allow_override=False):
    """按名注册策略类或无参工厂。"""
    key = (name or '').strip()
    if not key or not callable(factory):
        raise ValueError(f'非法策略注册：{name!r}')
    if not allow_override and key in _REGISTRY:
        raise ValueError(f'策略已注册：{key!r}')
    _REGISTRY[key] = factory


def unregister_policy(name):
    """反注册策略（供单测清理）。"""
    return _REGISTRY.pop(name, None) is not None


def registered_policies():
    """返回已注册策略名称列表（排序稳定）。"""
    return sorted(_REGISTRY)


def create_policy(name=''):
    """按名实例化策略；未知名称立即报错，不静默回退。"""
    key = (name or '').strip() or DEFAULT_POLICY_ID
    factory = _REGISTRY.get(key)
    if factory is None:
        raise ValueError(
            '未知地面局部策略：%r（已注册：%s）'
            % (key, ', '.join(registered_policies())))
    policy = factory()
    if not isinstance(policy, Policy):
        raise TypeError(f'策略 {key!r} 未继承 Policy')
    return policy


@contextmanager
def scoped_policy_registration(name, factory):
    """单测用临时策略注册上下文，退出时自动反注册。"""
    register_policy(name, factory, allow_override=False)
    try:
        yield name
    finally:
        unregister_policy(name)


def _sniff_policy_id(policy_path):
    """从 JSON 配置文件读取 algorithm/name 字段（仅限 JSON 文件）。"""
    if not policy_path or not str(policy_path).lower().endswith('.json'):
        return ''
    with open(os.path.expanduser(policy_path), 'r', encoding='utf-8') as fh:
        loaded = json.load(fh)
    if not isinstance(loaded, dict):
        return ''
    return str(loaded.get('algorithm') or loaded.get('name') or '').strip()


def load_policy(policy_path='', algorithm=''):
    """按算法名或策略文件加载策略；均为空时返回默认确定性策略。"""
    algo = (algorithm or '').strip()
    if not algo and policy_path:
        algo = _sniff_policy_id(policy_path)
    policy = create_policy(algo)
    policy.load(policy_path)
    return policy
