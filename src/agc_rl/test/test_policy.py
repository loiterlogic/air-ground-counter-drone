"""判据：地面局部策略注册表、JSON 识别与自定义策略插拔（ADR-0004）。
"""

import json

import pytest

from agc_rl.policy import (
    DEFAULT_POLICY_ID,
    Policy,
    create_policy,
    load_policy,
    registered_policies,
    scoped_policy_registration,
)


def test_default_policy_is_registered_and_acts():
    assert DEFAULT_POLICY_ID in registered_policies()
    p = load_policy('')
    assert p.name == DEFAULT_POLICY_ID
    assert p.act([1.0] * 17, 12) == 0


def test_unknown_policy_is_rejected():
    with pytest.raises(ValueError, match='未知地面局部策略'):
        create_policy('nonexistent_policy')


def test_scoped_custom_policy_loads_by_json_or_explicit_name(tmp_path):
    class CustomPolicy(Policy):
        name = 'custom_test_policy'

        def __init__(self):
            self.action = 0

        def load(self, path):
            if path:
                with open(path, 'r', encoding='utf-8') as fh:
                    self.action = int(json.load(fh).get('fixed_action', 0))

        def act(self, obs, num_sectors):
            _ = (obs, num_sectors)
            return self.action

    cfg = tmp_path / 'custom.json'
    cfg.write_text(json.dumps({'algorithm': 'custom_test_policy', 'fixed_action': 2}), encoding='utf-8')

    with scoped_policy_registration('custom_test_policy', CustomPolicy):
        # 按 JSON 内 algorithm 自动分派
        p_auto = load_policy(str(cfg))
        assert p_auto.name == 'custom_test_policy'
        assert p_auto.act([1.0] * 17, 12) == 2

        # 显式指定 algorithm（不提供文件）
        p_explicit = load_policy('', algorithm='custom_test_policy')
        assert p_explicit.act([1.0] * 17, 12) == 0

    with pytest.raises(ValueError):
        create_policy('custom_test_policy')
