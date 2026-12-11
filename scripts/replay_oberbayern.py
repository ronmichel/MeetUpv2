"""Replay historical GPS failures and saved random-run cases with reproducible traffic."""
import argparse,json,random
from collections import Counter
from pathlib import Path
from unittest.mock import patch
from cleanup_ablation import bench
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.tile_grid import point_tile


def load_fixtures(path):
    data=json.loads(path.read_text())
    if isinstance(data,list):return data
    cases=data.get('cases',data.get('results',[]))
    failed={r['case'] for r in data.get('failures',[]) if isinstance(r.get('case'),int)}
    return [r for r in cases if not failed or r['case']['case'] in failed]


def replay(pbf,fixture,output,seed,availability_only=False,expect_map_unavailable=False,evidence_audit=False):
    c=fixture['case'];points=c['points'];moved=c['moved'];modes=tuple(c['modes']);zone=c.get('zone_index')
    map_error_fixtures={(4825572034410130,0,('walking','walking','walking')),(4830871730010530,11,('car','stationary','taxi'))}
    if expect_map_unavailable and (not availability_only or (c['seed'],c['case'],modes) not in map_error_fixtures):
        raise ValueError('Expected map-error test requires an exact PBF-edge fixture and production deadlines')
    traffic_seed=c.get('traffic_seed',seed)
    variants=[c.get('traffic_flags',[False]*len(modes))]
    if 'traffic_flags' not in c and any(m in ('car','taxi') for m in modes):
        variants.append([m in ('car','taxi') for m in modes])
    all_rows=[]
    for flags in variants:
        data=dict(raw=None,key=point_tile(points[0]),feature=points[:2],starts=points,
                  cold_pbf=str(pbf),audit_routes=True,evidence_audit=evidence_audit,walking_speeds=c['walking_kmh'],
                  traffic_seed=traffic_seed,traffic_flags=flags,
                  flight_directory=str(output/'flight'/f"{c['seed']}-{c['case']}-{int(any(flags))}"),
                  zone_indices=() if zone is None else (zone,),
                  position_phases=dict(cold=points,unchanged=points,moved=moved,restored=points),
                  region=dict(tiles=[],area=600.,goal='fixed' if 'stationary' in modes else 'free',accuracy=c['accuracy_m']))
        if not availability_only:data['replay_deadline']=600.
        with patch.object(bench,'cases',lambda *args,**kw:iter(((modes,any(flags)),))):
            rows=bench.modern(data,c['people'])
        for row in rows:
            row.update(traffic_seed=traffic_seed,traffic_flags=flags)
            if availability_only:row['replay_accepted']=bool(row.get('route_available') and not row.get('audit_errors') and not row.get('error'))
            if availability_only:row['map_failure_accepted']=bench.offline_map_failure(row)
        if availability_only and {row.get('phase') for row in rows} != {'cold','unchanged','moved','restored'}:
            raise RuntimeError(f"Incomplete GPS phases for {c['seed']}/{c['case']}")
        all_rows.extend(rows)
        if any(row.get('certification_timeout') or row.get('error') or not (row.get('map_failure_accepted') if expect_map_unavailable else row.get('replay_accepted') or row.get('map_failure_accepted')) for row in rows):break
    out=dict(case=c,rows=all_rows)
    print('REPLAY_RESULT',json.dumps(out),flush=True)
    return out


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--pbf',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--fixtures',type=Path,nargs='+');p.add_argument('--shard',type=int,default=0);p.add_argument('--shards',type=int,default=1)
    p.add_argument('--seed',type=int,default=0)
    p.add_argument('--availability-only',action='store_true',help='Use production deadlines; require an audited route rather than a certificate')
    p.add_argument('--expect-map-unavailable',action='store_true',help='Separate error-handling regression for the exact historical PBF-edge snapshots')
    p.add_argument('--evidence-audit',action='store_true',help='Compare checked and unrestricted costs on the final identical graph and snapshot')
    a=p.parse_args()
    index=PBFIndex(a.pbf,a.pbf.with_suffix('.sqlite'));index.build()
    paths=a.fixtures or [Path(__file__).with_name(name) for name in ('oberbayern_failures.json','oberbayern_release_failures.json')]
    cases=[row for path in paths for row in load_fixtures(path)]
    out=[];stats=Counter();rng=random.Random(a.seed)
    seeds=[rng.getrandbits(63) for _ in cases]
    for i in range(a.shard,len(cases),a.shards):
        row=replay(a.pbf,cases[i],a.output.parent,seeds[i],a.availability_only,a.expect_map_unavailable,a.evidence_audit);out.append(row)
        for r in row['rows']:
            stats['calculations']+=1;stats['available']+=bool(r.get('route_available'))
            stats['audit_errors']+=bool(r.get('audit_errors') or r.get('error'))
            stats['certified']+=bool(r.get('route_available') and r.get('certified') and not r.get('certification_timeout'))
            stats['timeouts']+=bool(r.get('certification_timeout'))
            stats['accepted']+=bool(r.get('replay_accepted'))
            if a.expect_map_unavailable or r.get('map_failure_accepted'):
                stats['map_failure_checks']+=1
                stats['map_failure_passed']+=bool(r.get('map_failure_accepted'))
            stats['uncertain_estimates']+=bool(r.get('replay_accepted') and not r.get('certified'))
        a.output.write_text(json.dumps(dict(results=out,stats=stats)))
        if not a.availability_only and (stats['audit_errors'] or stats['accepted']!=stats['calculations']):break
    print('REPLAY_SUMMARY',json.dumps(stats),flush=True)
    import os
    if summary:=os.environ.get('GITHUB_STEP_SUMMARY'):
        with open(summary,'a') as f:
            print("### Exact replay results",file=f)
            print("| Case | Phase | Route | Certified | Map error check | Compute s | ETA s |",file=f)
            print("|---|---|---|---|---|---:|---:|",file=f)
            for entry in out:
                c=entry['case']
                for row in entry['rows']:
                    print(f"| {c['seed']}/{c['case']} | {row.get('phase')} | {bool(row.get('replay_accepted'))} | {bool(row.get('certified'))} | {row.get('map_failure_accepted','–')} | {row.get('seconds','–')} | {row.get('eta','–')} |",file=f)
    if a.expect_map_unavailable:
        if stats['map_failure_checks']!=4 or stats['map_failure_passed']!=4 or stats['audit_errors']:
            raise SystemExit('Map-error regression failed')
    elif stats['audit_errors'] or stats['accepted']+stats['map_failure_passed']!=stats['calculations']:raise SystemExit('Replay failed: availability/certification gate or route audit')


if __name__=='__main__':main()
