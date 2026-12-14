"""Random GPS scenarios in the Oberbayern polygon; PBF or bounded live Overpass."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import random
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from itertools import combinations
from math import sqrt
from cleanup_ablation import bench,compile_network
from simulated_traffic import random_flags
from custom_components.meetup.csr_graph import GPS
from custom_components.meetup.pbf import PBFIndex,polygons,covered
from types import SimpleNamespace
from custom_components.meetup.tile_grid import destination,distance,interpolate,point_tile,tile_bbox


def sample(index,rng,people,lo,hi,modes,near):
    outline=[p for shape in index.shapes for p in shape[0]]
    west,east=min(x for x,y in outline),max(x for x,y in outline)
    south,north=min(y for x,y in outline),max(y for x,y in outline)
    def covered(p):
        return index.covers(tile_bbox(point_tile(p)))
    for attempt in range(1,1001):
        a=(rng.uniform(south,north),rng.uniform(west,east))
        span=rng.uniform(max(lo+0.1,2.4 if people==4 else 1.8 if people==3 else lo+0.1),hi-.1)*1000
        b=destination(a,rng.uniform(0,360),span)
        mid=interpolate(a,b,.5)
        points=[a,b]+[destination(mid,rng.uniform(0,360),span*.43*sqrt(rng.random())) for _ in range(people-2)]
        if not all(map(covered,points)):continue
        if near:
            moved=[]
            for p,mode in zip(points,modes):
                try:n=compile_network(index.tile(tile_bbox(point_tile(p)),build=False))
                except (OSError,ValueError):break
                if mode=='car':
                    hit=n.car_index.nearest(p,1200.,lambda e,q:any(n.car.arc_flags[x]&GPS for x in n.car.arcs(e)))
                else:hit=n.walk_index.nearest(p,1200.,lambda e,q:True)
                if hit is None:break
                q=destination(hit[2],rng.uniform(0,360),rng.uniform(0,30))
                if not covered(q):break
                moved.append(q)
            if len(moved)!=people:continue
            points=moved
        lengths=[distance(p,q)/1000 for p,q in combinations(points,2)]
        if min(lengths)>=1 and lo<=max(lengths)<=hi:
            return points,attempt,min(lengths),max(lengths)
    raise RuntimeError('geographic sample generation exhausted')


def mode_cases(people,rng):
    mobile=('walking','car','taxi')
    for mode in mobile:yield (mode,)*people,None
    for a,b in combinations(mobile,2):
        modes=[a,b]+[rng.choice(mobile) for _ in range(people-2)]
        rng.shuffle(modes);yield tuple(modes),None
    for anchor in ('stationary','zone'):
        for mode in mobile:
            modes=[mode]+[rng.choice(mobile) for _ in range(people-2)]+['stationary']
            rng.shuffle(modes)
            yield tuple(modes),modes.index('stationary') if anchor=='zone' else None


def main():
    p=argparse.ArgumentParser()
    source=p.add_mutually_exclusive_group(required=True)
    source.add_argument('--pbf',type=Path);source.add_argument('--overpass-poly',type=Path)
    p.add_argument('--cases',type=int,default=12)
    p.add_argument('--people',type=int,choices=(2,3,4),required=True)
    p.add_argument('--min-km',type=float,required=True)
    p.add_argument('--max-km',type=float,required=True)
    p.add_argument('--seed',type=int,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--baseline',type=Path,required=True)
    a=p.parse_args()
    rng=random.Random(a.seed)
    if a.overpass_poly:
        if a.max_km>5 or a.cases>3:p.error('live Overpass: max 5 km and 3 scenarios')
        shapes=polygons(a.overpass_poly);index=SimpleNamespace(shapes=shapes,covers=lambda box:covered(box,shapes))
    else:
        with a.pbf.open('rb') as f:print('PBF_SHA256',hashlib.file_digest(f,'sha256').hexdigest(),flush=True)
        index=PBFIndex(a.pbf,a.pbf.with_suffix('.sqlite'));index.build()
    from paired_random_worker import paired
    cases=[];failures=[];stats=Counter()
    choices=list(mode_cases(a.people,rng))
    if a.overpass_poly:
        # One walking, one Car, one mixed/Taxi case; keep live request volume low.
        choices=[choices[0],choices[1],choices[5]]
    for i,(modes,zone) in enumerate(choices[:a.cases]):
        near=not a.overpass_poly and (i+a.seed)%2==0
        points,attempts,minimum,span=sample(index,rng,a.people,a.min_km,a.max_km,modes,near)
        fixed='stationary' in modes
        j=rng.choice([j for j,m in enumerate(modes) if m!='stationary'])
        shift=rng.uniform(8,30)
        moved=list(points)
        for _ in range(100):
            moved[j]=destination(points[j],rng.uniform(0,360),shift)
            if index.covers(tile_bbox(point_tile(moved[j]))) and max(distance(p,q) for p,q in combinations(moved,2))<=a.max_km*1000:break
        else:raise RuntimeError('moved sample outside allowed region or span')
        accuracy=[0. if m=='stationary' else rng.choice([None,5.,12.,25.,50.]) for m in modes]
        speeds=[round(rng.uniform(3.,6.),1) for _ in modes]
        traffic_seed=rng.getrandbits(63)
        traffic_flags=random_flags(modes,rng,i,a.seed)
        if a.overpass_poly:traffic_flags=[i==2 and m in ('car','taxi') for m in modes]
        case=dict(seed=a.seed,case=i,people=a.people,modes=modes,zone_index=zone,points=points,traffic_seed=traffic_seed,traffic_flags=traffic_flags,
                  moved=moved,move_index=j,shift_m=shift,accuracy_m=accuracy,walking_kmh=speeds,
                  minimum_km=minimum,span_km=span,sampling='road_near' if near else 'geographic',attempts=attempts)
        print('RANDOM_CASE',json.dumps(case),flush=True)
        data=dict(raw=None,key=point_tile(points[0]),feature=points[:2],starts=points,
                  cold_pbf=str(a.pbf) if a.pbf else None,live_overpass=bool(a.overpass_poly),overpass_budget=str(a.output.parent/'overpass-budget.json'),
                  traffic_seed=traffic_seed,traffic_flags=traffic_flags,flight_directory=str(a.output.parent/'flight'/f'{a.seed}-{i}'),
                  audit_routes=True,walking_speeds=speeds,
                  zone_indices=() if zone is None else (zone,),
                  position_phases=dict(cold=points,unchanged=points,moved=moved,restored=points),
                  region=dict(tiles=[],area=600.,goal='fixed' if fixed else 'free',accuracy=accuracy))
        pair=paired(a.baseline,data,modes,traffic_flags,a.output.parent,i,a.seed)
        for comparison in pair['comparison']:
            b,n=comparison['base_eta'],comparison['new_eta']
            if b is not None and n is not None:
                stats['paired_eta']+=1
                if n>b+1e-6:
                    stats['raw_eta_increases']+=1
                    failures.append(dict(case=i,phase=comparison['phase'],reason='raw_eta_increase_requires_model_audit',base_eta=b,new_eta=n,same_map=comparison['same_map'],same_traffic=comparison['same_traffic']))
                elif n<b-1e-6:stats['eta_improvements']+=1
                else:stats['eta_equal']+=1
            elif comparison['base_route'] and not comparison['new_route']:
                stats['lost_routes']+=1
                failures.append(dict(case=i,phase=comparison['phase'],reason='route_lost_vs_main'))
        rows=pair['new']
        for r in rows:
            stats['calculations']+=1
            if r.get('route_available'):stats['available']+=1
            if r.get('certified'):stats['certified']+=1
            if r.get('position_assumption_uncertain'):stats['uncertain']+=1
            r['map_failure_accepted']=not a.overpass_poly and bench.offline_map_failure(r)
            if r['map_failure_accepted']:stats['offline_map_unavailable']+=1
            if r.get('error') or (not r.get('route_available') and not r['map_failure_accepted']) or r.get('audit_errors'):
                failures.append(dict(case=i,phase=r.get('phase'),reason=r.get('error',r.get('map_reason')),
                                     status=r.get('status'),audit=r.get('audit_errors'),sampling=case['sampling']))
            print('RANDOM_RESULT',json.dumps(dict(case=case,result=r)),flush=True)
        cases.append(dict(case=case,rows=rows,base_rows=pair['base'],order=pair['order'],comparison=pair['comparison']))
        a.output.write_text(json.dumps(dict(cases=cases,failures=failures,stats=stats)))
    print('RANDOM_SUMMARY',json.dumps(dict(stats=stats,failures=failures)),flush=True)
    if failures:raise SystemExit('Random real OSM route availability/correctness gate failed')


if __name__=='__main__':main()
