"""Diagnostic-only identical-fixture runner and paired real-OSM report."""
import argparse,hashlib,json,sys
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
    # Exact output capture outside the benchmark's measured interval.
    # Do not compare absolute departure timestamps or elapsed wall-clock time.
    original_row=bench.row
    def audited_row(modes,traffic,phase,elapsed,result,requests,tiles):
        r=original_row(modes,traffic,phase,elapsed,result,requests,tiles)
        r['geometry_sha256']=hashlib.sha256(json.dumps(result.get('paths'),sort_keys=True,separators=(',',':')).encode()).hexdigest()
        r['routing_details']={k:result.get(k) for k in (
            'optimal_uncertainty_status','uncertainty_solves','graph_evidence','traffic_evidence','traffic_evidence_tiles','snap_recovered',
            'target_recovered','target_air_fallback','target_parking_walk_meters',
            'traffic_gps_recovery_sources','traffic_gps_recovery_assumed',
            'conditional_map_within_tolerance','traffic_model_within_tolerance',
            'snap_covered','target_snap_sealed','graph_outside_complete',
            'lower_bound_seconds','conditional_lower_seconds','conditional_gap_seconds',
            'optimality_gap_seconds','held_previous_point','near_groups',
            'grouped_route_approximation','grouped_route_gap_seconds',
            'traffic_verified_alternative_gap_seconds','map_deferred','traffic_map_deferred')}
        return r
    bench.row=audited_row
    cases=json.loads(fixtures.read_text())['cases']
    assert 1<=len(cases)<=12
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
    for name,p in [('main',main),('pr53',pr)]:
        results=json.loads(p.read_text())['results']
        assert [x['case'] for x in results]==expected, 'Fixture mismatch'
        rows[name]={(x['case']['case'],r['phase']):r for x in results for r in x['rows']}
    phases=('cold','unchanged','moved','restored')
    summary={name:Counter() for name in rows};pairs=[]
    for c in expected:
        for phase in phases:
            key=(c['case'],phase)
            a,b=(rows[name].get(key,dict(error='missing phase')) for name in ('main','pr53'))
            for name,r in [('main',a),('pr53',b)]:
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
            pairs.append(dict(case=c['case'],phase=phase,main=a,pr53=b))
    # All measured timings are excluded; uncertainty/status differences remain
    # visible and fail the strict gate even if they might be deadline-related.
    ignored={'seconds','routing_seconds','sensitivity_seconds','proof_ready_seconds','phases','flight_logs'}
    deviations=[]
    for p in pairs:
        a,b=p['main'],p['pr53']
        changes={k:{'main':a.get(k),'pr53':b.get(k)} for k in sorted((a.keys()|b.keys())-ignored) if a.get(k)!=b.get(k)}
        if changes:
            deviations.append(dict(case=p['case'],phase=p['phase'],fields=changes))
        if a.get('error') or b.get('error') or a.get('audit_errors') or b.get('audit_errors') or not (a.get('route_available') or a.get('map_failure_accepted')) or not (b.get('route_available') or b.get('map_failure_accepted')):
            deviations.append(dict(case=p['case'],phase=p['phase'],invalid_or_unexpected=True))
    time_limited=[]
    for p in pairs:
        for version in ('main','pr53'):
            r=p[version]
            if (r.get('map_reason')=='map_time_limit' or r.get('traffic_reason')=='time_limit'
                    or r.get('uncertainty_status')=='time_limit'
                    or (r.get('routing_details') or {}).get('optimal_uncertainty_status')=='time_limit'
                    or r.get('certification_timeout')):
                time_limited.append(dict(case=p['case'],phase=p['phase'],version=version))
    report=dict(summary=summary,pairs=pairs,fixtures=len(expected),deviations=deviations,time_limited=time_limited)
    print('STRICT_PAIR_DEVIATIONS',json.dumps(deviations),flush=True)
    output.write_text(json.dumps(report,allow_nan=True))
    print('PAIRED_RANDOM_SUMMARY',json.dumps(summary),flush=True)

if __name__=='__main__':
    mode,*args=sys.argv[1:]
    if mode=='generate':generate(args)
    elif mode=='run':run(*map(Path,args))
    elif mode=='compare':compare(*map(Path,args))
    else:raise SystemExit('Unknown mode')
