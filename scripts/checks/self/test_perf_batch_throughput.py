"""Offline evidence and denominator checks for the batch perf adapter."""

import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import perf_baseline as perf


def row(task, outcome, started, ended, *, final=True, **evidence):
    return {'task_id': task, 'final': final, 'started_unix_s': started, 'ended_unix_s': ended,
            'timing_complete': True, 'wall_s': ended - started, 'result': dict(outcome=outcome, **evidence)}


def test_parallel_makespan_counts_timeouts_but_not_infra_or_abort_as_valid():
    tasks = {str(i): {'arm': 'A'} for i in range(4)}
    attempts = [row('0', 'interrupted', 0, 5, final=False),
                row('0', 'success', 5, 20, summary_verified=True, sim_s=30, cold_start_s=3,
                    mission_opportunity_fraction=0.6, opportunity_bounds=[0.6, 0.6]),
                row('1', 'mission_failure', 0, 10, summary_verified=True, terminal_reason='TIMEOUT',
                    sim_s=20, cold_start_s=4, opportunity_bounds=[0.2, 0.7]),
                row('2', 'aborted', 2, 15, summary_verified=True, sim_s=0, cold_start_s=1),
                row('3', 'unsupported', 0, 1)]
    counts, arms = perf.summarize_batch(attempts, tasks)
    a = arms['A']
    assert counts['attempted'] == 4 and counts['valid_task'] == 2
    assert a['success_rate']['value'] == a['timeout_rate']['value'] == 0.5
    assert a['success_rate']['wilson_95'] == pytest.approx([0.0945312, 0.9054688])
    assert a['missing_rate']['value'] == a['infra_failure_rate']['value'] == 0.25
    opportunity = a['mission_opportunity_v1']
    assert opportunity['value'] is None and opportunity['available_case_mean'] == 0.6
    assert (opportunity['lower_bound'], opportunity['upper_bound']) == pytest.approx((0.2, 0.825))
    totals = perf.summarize_throughput(attempts, counts)
    assert totals['campaign_makespan_wall_s'] == 20
    assert totals['valid_episodes_per_hour'] == 360
    assert totals['aggregate_rtf'] == 2.5
    assert totals['cold_start_wall_fraction'] == pytest.approx(8 / 38)
    assert totals['cold_start_missing_attempts'] == totals['sim_missing_attempts'] == 1
    assert totals['infra_failure_rate'] == 0.25


def test_zero_availability_and_clock_anomaly_do_not_fake_a_number():
    attempts = [row('0', 'infra', 100, 105)]
    attempts[0]['wall_s'] = 20  # A wall clock jump disagrees with worker monotonic time.
    counts, arms = perf.summarize_batch(attempts, {'0': {'arm': 'A'}})
    assert arms['A']['success_rate']['wilson_95'] is None
    result = perf.summarize_throughput(attempts, counts)
    assert result['valid_episodes_per_hour'] is result['aggregate_rtf'] is result['cold_start_wall_fraction'] is None
    assert result['infra_failure_rate'] == 1.0


def write(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload))


def test_evidence_uses_runner_termination_and_exact_launch_owner(tmp_path):
    run = 's08-5-b123'
    report, lifecycle, timeline, summary = (tmp_path / v for v in ('report.json', 'lifecycle.json', 'timeline.json', 'summary.json'))
    episode = dict(scene='s08', seed=5, terminal_state='MISSION_FAILED', reason_code='TIMEOUT',
                   classification='mission', layer_integrity=True, outcome_class='mission_terminal', sim_elapsed_s=60)
    owner = 'a' * 32
    write(report, dict(run_id=run, episodes=[episode]))
    write(lifecycle, dict(launch_instance_id=owner, logger_run_id=run))
    write(timeline, dict(schema='startup-timeline-v1', bringup={'outcome': 'failed', 'elapsed_wall_s': 6}))
    artifact = dict(schema_version=1, run_id=run, launch_instance_id=owner, seed=5,
                    terminal_state_latched=True, terminal_state='MISSION_FAILED')
    write(summary, artifact)
    def evidence(rc):
        return perf.batch_evidence(dict(scene='s08', seed=5), run, (report, lifecycle, timeline, summary), tmp_path, rc)
    result = evidence(1)  # Runner proposition can fail even though the mission result is valid.
    assert result['outcome'] == 'mission_failure' and result['terminal_reason'] == 'TIMEOUT'
    assert result['cold_start_s'] == 6 and result['sim_s'] == 60
    assert result['artifacts']['summary'] == 'summary.json'
    assert evidence(3)['outcome'] == 'infra'
    write(summary, artifact | {'launch_instance_id': 'b' * 32})
    assert evidence(0)['outcome'] == 'infra'
    assert not evidence(0)['summary_verified']
    report.unlink()
    write(summary, artifact)
    assert evidence(None)['terminal_summary'] and evidence(None)['outcome'] == 'infra'


def test_batch_perf_cli_stays_offline_and_missing_evidence_fails_threshold(tmp_path, monkeypatch):
    attempts = [row('0', 'success', 100, 110, summary_verified=True, sim_s=20)]
    counts, _ = perf.summarize_batch(attempts, {'0': {'arm': 'A'}})
    write(tmp_path / 'metrics' / 'report.json', dict(schema='agc-batch-report-v1', attempts=attempts, counts=counts))
    monkeypatch.setattr(perf.pp, 'run_preflight_checks', lambda *a, **kw: pytest.fail('must be offline'))
    args = ['--batch-run', str(tmp_path), '--min-valid-episodes-per-hour', '350', '--min-aggregate-rtf', '1.8']
    assert perf.main(args) == 0
    assert perf.main(args + ['--max-cold-start-wall-fraction', '0.1']) == 1
    out = json.loads((tmp_path / 'metrics' / 'throughput.json').read_text())
    assert out['checks']['valid_episodes_per_hour']['passed'] is True
    assert out['checks']['cold_start_wall_fraction']['passed'] is False
