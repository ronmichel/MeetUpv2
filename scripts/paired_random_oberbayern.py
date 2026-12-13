"""Paired replay of all original random Oberbayern fixtures."""
import argparse,hashlib,json,sys
from collections import Counter
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from paired_random_worker import paired
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.tile_grid import point_tile

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--pbf',type=Path,required=True)
    p.add_argument('--previous',type=Path,required=True)
    p.add_argument('--baseline',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--people',type=int,required=True)
    p.add_argument('--min-km',type=float,required=True)
    p.add_argument('--max-km',type=float,required=True)
    p.add_argument('--seed',type=int,required=True)
    p.add_argument('--case',type=int)
    a=p.parse_args()
    with a.pbf.open('rb') as f:print('PBF_SHA256',hashlib.file_digest(f,'sha256').hexdigest(),flush=True)
    saved=json.loads(a.previous.read_text())['cases']
    assert len(saved)==12 and {r['case']['case'] for r in saved}==set(range(12))
    assert all(r['case']['seed']==a.seed and r['case']['people']==a.people and a.min_km<=r['case']['span_km']<=a.max_km for r in saved)
    PBFIndex(a.pbf,a.pbf.with_suffix('.sqlite')).build()
    cases=[];failures=[];stats=Counter()
    for entry in saved:
        if a.case is not None and entry['case']['case']!=a.case:continue
        c=entry['case'];i=c['case'];points=c['points'];modes=tuple(c['modes']);flags=c['traffic_flags'];zone=c['zone_index']
        print('RANDOM_CASE',json.dumps(c),flush=True)
        data=dict(raw=None,key=point_tile(points[0]),feature=points[:2],starts=points,cold_pbf=str(a.pbf),
                  traffic_seed=c['traffic_seed'],traffic_flags=flags,audit_routes=True,walking_speeds=c['walking_kmh'],
                  zone_indices=() if zone is None else (zone,),
                  position_phases=dict(cold=points,unchanged=points,moved=c['moved'],restored=points),
                  region=dict(tiles=[],area=600.,goal='fixed' if 'stationary' in modes else 'free',accuracy=c['accuracy_m']))
        pair=paired(a.baseline,data,modes,flags,a.output.parent,i,a.seed)
        for r in pair['new']:
            stats['calculations']+=1
            stats['available']+=bool(r.get('route_available'))
            stats['certified']+=bool(r.get('certified'))
            if r.get('error') or r.get('audit_errors') or not (r.get('route_available') or r.get('map_failure_accepted')):
                failures.append(dict(case=i,phase=r.get('phase'),reason=r.get('error',r.get('map_reason'))))
            print('RANDOM_RESULT',json.dumps(dict(case=c,result=r)),flush=True)
        cases.append(dict(case=c,rows=pair['new'],base_rows=pair['base'],order=pair['order'],comparison=pair['comparison'],original_main_rows=entry['base_rows']))
        a.output.write_text(json.dumps(dict(cases=cases,failures=failures,stats=stats)))
    print('RANDOM_SUMMARY',json.dumps(dict(stats=stats,failures=failures)),flush=True)
    if failures:raise SystemExit('Random real OSM route availability/correctness gate failed')

if __name__=='__main__':main()
