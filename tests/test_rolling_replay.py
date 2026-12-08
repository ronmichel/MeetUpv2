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
