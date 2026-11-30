"""Version gate for run_logger's machine-readable summary.json artifact."""

import json

SUMMARY_SCHEMA_VERSION = 1


class SummarySchemaError(ValueError):
    """The artifact is JSON but not a supported run summary."""


def require_summary_schema(doc, source, *, allow_legacy=False):
    if not isinstance(doc, dict):
        raise SummarySchemaError(f'{source}: expected a summary JSON object')
    if allow_legacy and 'schema_version' not in doc:
        # Read-only opt-in for archived run_logger products. Do not relabel or fill old metrics.
        if all(isinstance(doc.get(k), str) and doc[k] for k in ('run_id', 'terminal_state')):
            return doc
        raise SummarySchemaError(f'{source}: unrecognized legacy run summary')
    version = doc.get('schema_version')
    if type(version) is not int or version != SUMMARY_SCHEMA_VERSION:
        raise SummarySchemaError(
            f'{source}: unsupported schema_version={version!r}; expected {SUMMARY_SCHEMA_VERSION}')
    return doc


def load_summary(path):
    with open(path, encoding='utf-8') as stream:
        return require_summary_schema(json.load(stream), path)
