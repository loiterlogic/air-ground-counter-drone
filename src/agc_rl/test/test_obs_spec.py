import json

import pytest

from agc_rl import obs_spec


def test_checkpoint_header_roundtrip_and_legacy_replay(tmp_path):
    path = tmp_path / 'policy-meta.json'
    current = obs_spec.build_checkpoint_meta()
    current.save(path)
    doc = json.loads(path.read_text())
    assert (doc['meta_version'], doc['obs_version'], doc['action_version']) == (2, 2, 1)
    assert obs_spec.CheckpointMeta.load(path).to_dict() == doc

    legacy = dict(doc, meta_version=1, obs_version=1)
    del legacy['action_version']
    path.write_text(json.dumps(legacy))
    with pytest.raises(ValueError, match='obs_version'):
        obs_spec.CheckpointMeta.load(path)
    assert obs_spec.CheckpointMeta.load(path, obs_version=1).action_version == 1


@pytest.mark.parametrize('changed,match', [
    ({'meta_version': 3}, 'meta_version'),
    ({'obs_version': 3}, 'obs_version'),
    ({'action_version': 2}, 'action_version'),
    ({'action_version': '1'}, 'action_version'),
    ({'action_version': None}, 'action_version'),
])
def test_bad_checkpoint_version_is_rejected_on_load(tmp_path, changed, match):
    path = tmp_path / 'policy-meta.json'
    doc = obs_spec.build_checkpoint_meta().to_dict()
    path.write_text(json.dumps(dict(doc, **changed)))
    with pytest.raises(ValueError, match=match):
        obs_spec.CheckpointMeta.load(path)


def test_same_action_count_is_not_enough(tmp_path):
    path = tmp_path / 'policy-meta.json'
    doc = obs_spec.build_checkpoint_meta().to_dict()
    doc['action_space']['names']['1'], doc['action_space']['names']['2'] = (
        doc['action_space']['names']['2'], doc['action_space']['names']['1'])
    path.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match='action_space'):
        obs_spec.CheckpointMeta.load(path)
