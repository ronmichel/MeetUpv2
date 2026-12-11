"""Select the eight newest reproducible random-routing failures from Actions logs."""
import base64
import json
import os
import re
import subprocess
from datetime import datetime, timedelta, timezone

LIMIT = 8
FAILURES = {'failure', 'timed_out'}
STAMP = re.compile(r'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(?:\.\d+)?Z')


def failed_cases(log):
    """Deduplicate phases, retaining exact integers and the failure timestamp."""
    cases = {}
    finished = set()
    failed = {}
    checksum = None
    for line in log.splitlines():
        if match := re.search(r'PBF_SHA256 ([a-f0-9]{64})\s*$', line):
            checksum = match[1]
        stamp = STAMP.search(line)
        if not stamp:
            continue
        if 'RANDOM_CASE ' in line:
            case = json.loads(line.split('RANDOM_CASE ', 1)[1])
            cases[case['seed'], case['case']] = (stamp[0], case)
        elif 'RANDOM_RESULT ' in line:
            row = json.loads(line.split('RANDOM_RESULT ', 1)[1])
            case, result = row['case'], row['result']
            key = case['seed'], case['case']
            finished.add(key)
            if result.get('error') or (not result.get('route_available') and not result.get('map_failure_accepted')) or result.get('audit_errors'):
                failed[key] = (stamp[0], case)
    # A runner timeout may interrupt a case before its result is printed.
    failed.update({key: value for key, value in cases.items() if key not in finished})
    return checksum, list(failed.values())


def newest(rows):
    selected = {}
    for stamp, run_id, checksum, case in sorted(rows, key=lambda r: r[0], reverse=True):
        key = case['seed'], case['case']
        if key in selected:
            continue
        selected[key] = dict(
            id=f"{run_id}-{case['seed']}-{case['case']}", source_run=str(run_id),
            case_b64=base64.b64encode(json.dumps([{'case': case}]).encode()).decode(),
            checksum=checksum, artifact='', shard=0, shards=1,
        )
        if len(selected) == LIMIT:
            break
    return list(selected.values())


def api(path, field=None):
    cmd = ['gh', 'api', path]
    if field:
        cmd += ['--paginate', '--slurp']
    else:
        # Logs contain ANSI escapes. Capture them, never print the raw log.
        cmd += ['--allow-escape-sequences']
    out = subprocess.check_output(cmd, text=True)
    return [row for page in json.loads(out) for row in page[field]] if field else out


def collect(repo, source_run=None):
    root = f'repos/{repo}/actions'
    runs = api(root + '/workflows/random-oberbayern.yml/runs?status=completed&per_page=100', 'workflow_runs')
    if source_run is not None:
        runs = [r for r in runs if str(r['id']) == str(source_run)]
        if not runs:
            runs = [json.loads(api(f'{root}/runs/{source_run}'))]
    rows = []
    # GitHub log retention bounds selection; selected original PBFs must
    # still exist. Never substitute newer maps for expired snapshots.
    cutoff = datetime.now(timezone.utc) - timedelta(days=90)
    for run in sorted(runs, key=lambda r: r['updated_at'], reverse=True):
        if datetime.fromisoformat(run['updated_at']) < cutoff:
            break
        if run['conclusion'] not in FAILURES and run['run_attempt'] == 1:
            continue
        stamps = sorted({(case['seed'], case['case']): stamp for stamp, _, _, case in sorted(rows, key=lambda r: r[0])}.values(), reverse=True)
        if len(stamps) >= LIMIT and datetime.fromisoformat(run['updated_at']) < datetime.fromisoformat(stamps[LIMIT-1]):
            break
        run_id = run['id']
        for job in api(f'{root}/runs/{run_id}/jobs?filter=all&per_page=100', 'jobs'):
            if not job['name'].startswith('random (') or job['conclusion'] not in FAILURES:
                continue
            checksum, cases = failed_cases(api(f"{root}/jobs/{job['id']}/logs"))
            if not cases:
                print(f"::notice::Run {run_id}, job {job['id']}: no reproducible routing case")
            elif not checksum:
                raise RuntimeError(f"Missing original PBF checksum for job {job['id']}")
            rows.extend((stamp, run_id, checksum, case) for stamp, case in cases)
    selected = newest(rows)
    for run_id in sorted({row['source_run'] for row in selected}):
        artifacts = api(f'{root}/runs/{run_id}/artifacts?per_page=100', 'artifacts')
        if not any(a['name'] == 'oberbayern-pbf' and not a['expired'] for a in artifacts):
            raise RuntimeError(f'Run {run_id}: original PBF unavailable for selected exact replay')
    if len(selected) < LIMIT:
        print(f'::warning::Only {len(selected)} of {LIMIT} historical failures available in retained logs')
    return selected


if __name__ == '__main__':
    repo = os.environ['GITHUB_REPOSITORY']
    matrix = collect(repo, os.environ.get('REPLAY_SOURCE_RUN') or None)
    if required := os.environ.get('REPLAY_REQUIRED_RUN'):
        # Keep the rolling cases and an explicitly requested historical set.
        seen = {row['id'] for row in matrix}
        matrix.extend(row for row in collect(repo, required) if row['id'] not in seen)
    print('Rolling exact cases:', ', '.join(row['id'] for row in matrix) or 'none')
    with open(os.environ['GITHUB_OUTPUT'], 'a') as f:
        print('matrix=' + json.dumps({'include': matrix}, separators=(',', ':')), file=f)
        print(f'count={len(matrix)}', file=f)
