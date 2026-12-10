"""Rolling regression selection without GitHub API calls."""
import base64
import importlib.util
import json
from pathlib import Path

spec = importlib.util.spec_from_file_location('rolling_replay', Path(__file__).parents[1] / 'scripts' / 'rolling_replay.py')
rolling = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rolling)


def case(i):
    return {'seed': 4803034500212520, 'case': i, 'traffic_seed': 9106910204550512426}


def line(i, marker, value):
    return f'2026-12-08T10:00:{i:02d}.000Z {marker} {json.dumps(value)}'


def test_failed_cases_deduplicates_phases_and_keeps_interrupted_case():
    log = ['PBF_SHA256 ' + 'a' * 64]
    for i in range(3):
        log.append(line(i*10, 'RANDOM_CASE', case(i)))
        if i < 2:
            for j in range(4):
                log.append(line(i*10+j+1, 'RANDOM_RESULT', {'case': case(i), 'result': {'route_available': i == 0}}))
    checksum, rows = rolling.failed_cases('\n'.join(log))
    assert checksum == 'a' * 64
    assert {c['case'] for _, c in rows} == {1, 2}
    assert len(rows) == 2


def test_newest_eight_are_unique_and_traffic_seed_is_exact():
    rows = [(f'2026-12-08T10:00:{i:02d}Z', 123, 'a'*64, case(i)) for i in range(12)]
    rows.append(('2026-12-08T10:00:20Z', 124, 'b'*64, case(11)))
    result = rolling.newest(rows)
    fixtures = [json.loads(base64.b64decode(r['case_b64']))[0]['case'] for r in result]
    assert [c['case'] for c in fixtures] == list(range(11, 3, -1))
    assert all(c['traffic_seed'] == 9106910204550512426 for c in fixtures)
    assert result[0]['source_run'] == '124' and result[0]['checksum'] == 'b'*64
    assert all(r['shards'] == 1 for r in result)


def test_collect_uses_failed_jobs_across_runs_only(monkeypatch):
    now = rolling.datetime.now(rolling.timezone.utc).isoformat()
    runs = [dict(id=i, updated_at=now, conclusion='failure' if i < 3 else 'success', run_attempt=1) for i in (3, 2, 1)]
    def api(path, field=None):
        if field == 'workflow_runs':
            return runs
        if field == 'artifacts':
            return [dict(name='oberbayern-pbf', expired=False)]
        if field == 'jobs':
            i = int(path.split('/runs/')[1].split('/')[0])
            return [dict(id=i, name='random (4, 1, 25, 40)', conclusion='failure'),
                    dict(id=100+i, name='random (4, 0, 25, 40)', conclusion='success')]
        i = int(path.split('/jobs/')[1].split('/')[0])
        assert i in (1, 2)
        return 'PBF_SHA256 ' + 'c'*64 + '\n' + '\n'.join(
            line(j, 'RANDOM_RESULT', {'case': dict(case(j), seed=i), 'result': {'route_available': False}})
            for j in range(10))
    monkeypatch.setattr(rolling, 'api', api)
    result = rolling.collect('owner/repo')
    assert len(result) == 8
    assert {r['source_run'] for r in result} == {'1', '2'}


def test_log_api_captures_escape_sequences(monkeypatch):
    def output(cmd, **kwargs):
        assert '--allow-escape-sequences' in cmd
        assert kwargs['text']
        return '2026-12-08T10:00:00Z \x1b[36mfixture\x1b[0m'
    monkeypatch.setattr(rolling.subprocess, 'check_output', output)
    assert 'fixture' in rolling.api('repos/owner/repo/actions/jobs/1/logs')


def test_collect_refuses_missing_original_pbf(monkeypatch):
    import pytest
    now = rolling.datetime.now(rolling.timezone.utc).isoformat()
    def api(path, field=None):
        if field == 'workflow_runs':
            return [dict(id=1, updated_at=now, conclusion='failure', run_attempt=1)]
        if field == 'jobs':
            return [dict(id=2, name='random (2, 0, 5, 15)', conclusion='failure')]
        if field == 'artifacts':
            return [dict(name='oberbayern-pbf', expired=True)]
        return 'PBF_SHA256 ' + 'c'*64 + '\n' + line(1, 'RANDOM_RESULT', {'case': case(1), 'result': {'route_available': False}})
    monkeypatch.setattr(rolling, 'api', api)
    with pytest.raises(RuntimeError, match='original PBF unavailable'):
        rolling.collect('owner/repo')


def test_rolling_skips_verified_offline_map_errors_only():
    c=case(0);d=case(1)
    log='\n'.join([line(0,'RANDOM_CASE',c),line(1,'RANDOM_RESULT',dict(case=c,result=dict(route_available=False,map_failure_accepted=True))),
                   line(2,'RANDOM_CASE',d),line(3,'RANDOM_RESULT',dict(case=d,result=dict(route_available=False,map_reason='osm_unavailable')))])
    assert [row['case'] for _,row in rolling.failed_cases(log)[1]]==[1]
