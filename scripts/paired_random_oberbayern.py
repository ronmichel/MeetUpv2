"""Diagnostic-only identical-fixture runner and paired real-OSM report."""
import argparse,json,sys
from pathlib import Path
from collections import Counter
from unittest.mock import patch

def generate(args):
    import random_oberbayern as random_test
    # Sample once using the same geographic/road-near generator as the full suite.
    # No routing, traffic or solver calls while creating the fixtures.
    with patch.object(random_test.bench,'modern',return_value=[]):
        sys.argv=['random_oberbayern.py',*args]
        random_test.main()

def run(pbf,fixtures,output):
    from replay_oberbayern import replay,bench
    from custom_components.meetup.pbf import PBFIndex
    PBFIndex(pbf,pbf.with_suffix('.sqlite')).build()
    cases=json.loads(fixtures.read_text())['cases']
    assert len(cases)==12
    results=[]
    for fixture in cases:
        c=fixture['case']
        try:
            entry=replay(pbf,fixture,output.parent,c['traffic_seed'],availability_only=True)
        except Exception as exc:
            entry=dict(case=c,rows=[dict(phase='test_exception',error=repr(exc))])
        for r in entry['rows']:
            r['map_failure_accepted']=bench.offline_map_failure(r)
        results.append(entry)
        output.write_text(json.dumps(dict(results=results),allow_nan=True))
    assert len(results)==len(cases)

def compare(fixtures,main,pr,output):
    expected=[x['case'] for x in json.loads(fixtures.read_text())['cases']]
    rows={}
    for name,p in [('main',main),('pr54',pr)]:
        results=json.loads(p.read_text())['results']
        assert [x['case'] for x in results]==expected, 'Fixture mismatch'
        rows[name]={(x['case']['case'],r['phase']):r for x in results for r in x['rows']}
    phases=('cold','unchanged','moved','restored')
    summary={name:Counter() for name in rows};pairs=[]
    for c in expected:
        for phase in phases:
            key=(c['case'],phase)
            a,b=(rows[name].get(key,dict(error='missing phase')) for name in ('main','pr54'))
            for name,r in [('main',a),('pr54',b)]:
                s=summary[name];s['calculations']+=1
                available=bool(r.get('route_available'))
                audit=bool(r.get('audit_errors') or r.get('error'))
                s['available']+=available;s['audit_errors']+=audit
                s['certified']+=bool(r.get('certified'))
                s['offline_map_unavailable']+=bool(r.get('map_failure_accepted'))
                s['unexpected_unavailable']+=not available and not r.get('map_failure_accepted')
                s['map_time_limit']+=r.get('map_reason')=='map_time_limit'
                s['traffic_time_limit']+=r.get('traffic_reason')=='time_limit'
                s['uncertain']+=bool(r.get('position_assumption_uncertain'))
                s['seconds']+=r.get('seconds') or 0
            pairs.append(dict(case=c['case'],phase=phase,main=a,pr54=b))
    report=dict(summary=summary,pairs=pairs,fixtures=len(expected))
    output.write_text(json.dumps(report,allow_nan=True))
    print('PAIRED_RANDOM_SUMMARY',json.dumps(summary),flush=True)

if __name__=='__main__':
    mode,*args=sys.argv[1:]
    if mode=='generate':generate(args)
    elif mode=='run':run(*map(Path,args))
    elif mode=='compare':compare(*map(Path,args))
    else:raise SystemExit('Unknown mode')
