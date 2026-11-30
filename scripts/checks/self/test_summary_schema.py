import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))
from summary_schema import SUMMARY_SCHEMA_VERSION, SummarySchemaError, load_summary  # noqa: E402


@pytest.mark.parametrize('data', [{}, {'schema_version': 2}, {'schema_version': '1'},
                                  {'schema_version': True}, {'schema_version': 1.0}, []])
def test_unknown_or_missing_summary_version_is_rejected(tmp_path, data):
    path = tmp_path / 'summary.json'
    path.write_text(json.dumps(data))
    with pytest.raises(SummarySchemaError, match='summary.json'):
        load_summary(path)


def test_run_logger_and_reader_agree_on_summary_version(tmp_path):
    path = tmp_path / 'summary.json'
    doc = {'schema_version': SUMMARY_SCHEMA_VERSION, 'run_id': 'test', 'collision_count': 0}
    path.write_text(json.dumps(doc))
    assert load_summary(path) == doc
    logger = (ROOT / 'src/agc_task/src/run_logger_summary.cpp').read_text()
    assert f'constexpr int kSummarySchemaVersion = {SUMMARY_SCHEMA_VERSION};' in logger
    assert r'"schema_version\": " << kSummarySchemaVersion' in logger
