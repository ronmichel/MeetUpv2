"""Paired, test-only solver cleanup ablations against the unchanged v0.8.0.

Keep an optimization if it has a reproducible benefit, even 1%, or improves
result quality. Never remove production code automatically on timing noise.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import statistics
import sys
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
import ablation
import compare_legacy as bench
from custom_components.meetup import solver,uncertainty
from custom_components.meetup.csr_graph import compile_network,STOP
from custom_components.meetup.connector import ConnectorGuard,intersects
from custom_components.meetup.snapping import safe_walk,safe_stops
from custom_components.meetup.tile_grid import interpolate
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.tile_grid import Coverage,point_tile,tile_bbox,tile_area,destination,distance
from custom_components.meetup.zone_approach import TargetSnap
from math import inf


def guided_taxi(network,sources,target,view=None,cancel=None):
    """Candidate: retain the existing shared-overlay guided fallback only."""
    if not sources:return ()
    speed=sources[0].walking_mps
    if any(s.mode!='taxi' or s.walking_mps!=speed for s in sources):
        raise ValueError('incompatible Taxi batch')
    overlay=solver.make_overlay(network,sources,target,(view,)*len(sources))
    field=TargetSnap(overlay,target,cancel)
    warm=(len(network.car.arc_edge)>=20000 and
          (target,speed) in getattr(network,'_potentials',{}) and
          (view is None or not view.faster))
    return tuple(r.seconds if r else inf for src in sources
                 for r in (solver.solve(network,(src,),target,cost_views=(view,),
                            cancel=cancel,use_potential=True if warm else None,
                            _prepared=(overlay,field)),))


def diagnose_snap(network,raw,p):
    guard=ConnectorGuard(network)
    walk=safe_walk(network,guard,p,100.);stops=safe_stops(network,guard,p,100.)
    print('SNAP_DIAGNOSIS',json.dumps(dict(point=p,guarded_walk=len(walk),guarded_stops=len(stops))),flush=True)
    if walk or stops:return
    nodes={i:(e['lat'],e['lon']) for (kind,i),e in raw.items() if kind=='node'}
    for kind,find in (('walk',safe_walk),('stop',safe_stops)):
        for a in find(network,None,p,100.)[:3]:
            segments=[guard.segments[e] for e in guard.index.candidates(interpolate(p,a.point,.5),a.meters/2+1e-4)
                      if intersects(p,a.point,*guard.segments[e])]
            for x,y in segments:
                ids={i for i,q in nodes.items() if q==x or q==y}
                origins=[(k,i,e.get('tags',{})) for (k,i),e in raw.items()
                         if k=='node' and x==y and i in ids or k=='way' and x!=y and
                         any(u in ids and v in ids and {nodes[u],nodes[v]}=={x,y}
                             for u,v in zip(e.get('nodes',()),e.get('nodes',())[1:]))]
                print('SNAP_BLOCKER',json.dumps(dict(kind=kind,meters=a.meters,point=p,snap=a.point,
                    segment=(x,y),zero_length=x==y,origins=origins)),flush=True)


def real_fixture(pbf,scale,goal,people):
    index=PBFIndex(pbf,pbf.with_suffix('.sqlite'))
    index.build()
    center={'local':(48.10,11.32),'city':(48.137,11.575),'regional':(48.09,12.20)}[scale]
    y,x=point_tile(center)
    radius=4 if scale=='regional' else 1 if scale=='city' else 0
    keys=sorted((i,j) for i in range(y-radius,y+radius+1)
                for j in range(x-radius,x+radius+1) if index.covers(tile_bbox((i,j))))
    if not keys:raise RuntimeError('No fully covered real OSM tiles')
    coverage=Coverage(frozenset(keys))
    tiles=[];raw={}
    for key in keys:
        part=tuple(index.tile(tile_bbox(key),build=False))
        tiles.append((key,part))
        raw.update(((e['type'],e['id']),e) for e in part)
    n=compile_network(raw.values())
    car=n.car
    # Snap reproducible geographic samples onto actual shared, stoppable roads.
    # Do not strip restrictions, motorway flags or pedestrian-only geometry.
    s,w,north,east=tile_bbox((y,x))
    center=((s+north)/2,(w+east)/2)
    span=11000. if scale=='regional' else 650. if scale=='local' else 1800.
    bearings=(0.,180.,90.,270.)
    def anchor(p,margin):
        def accept(edge,q):
            u,v=car.endpoints(edge)
            return (n.car_to_walk_edge[edge]>=0 and
                    car.gps_components[u]==car.main_component_id and
                    car.gps_components[v]==car.main_component_id and
                    any(car.arc_flags[a]&STOP for a in car.arcs(edge)) and
                    coverage.clearance(q)>margin)
        hit=n.car_index.nearest(p,12000.,accept)
        if hit is None:raise RuntimeError(f'No safe road sample near {p}')
        return hit[2]
    starts=[anchor(destination(center,b,span),700.) for b in bearings[:people]]
    if goal=='fixed':starts[-1]=anchor(center,700.)
    if len(set(starts))!=people:raise RuntimeError('Duplicate real benchmark starts')
    moved=[destination(starts[0],65.,12.),*starts[1:]]
    if scale=='regional':diagnose_snap(n,raw,moved[0])
    features=[]
    for p in starts:
        for edge,_,_,_ in n.car_index.radius(p,300.):
            a,b=car.endpoints(edge)
            way=raw.get(('way',car.edge_way[edge]),{})
            road=way.get('tags',{}).get('highway','residential')
            features.append((car.point(a),car.point(b),road,12.))
            if len(features)>300:break
    print('REAL_GRAPH',json.dumps(dict(scale=scale,tiles=len(keys),car_arcs=len(car.arc_edge),
        walk_edges=len(n.walk.edge_len),nonstoppable=sum(not (f&STOP) for f in car.arc_flags),
        restricted_arrivals=sum(car.turn_offsets[a+1]-car.turn_offsets[a]!=car.node_out_offsets[v+1]-car.node_out_offsets[v]
                                for a,v in enumerate(car.arc_v)),
        shared_graph=n.walk.osm_id==car.osm_id and n.walk.edge_u==car.edge_u and n.walk.edge_v==car.edge_v,
        span_m=max(distance(a,b) for a in starts for b in starts),points=starts)),flush=True)
    return dict(raw=None,key=keys[0],feature=starts[:2],starts=starts,moved=moved,
                region=dict(tiles=tiles,area=sum(map(tile_area,keys)),features=features,goal=goal,
                            accuracy=[12.]*(people-1)+[0. if goal=='fixed' else 12.]))


def synthetic_fixture(scale,goal,people):
    data=ablation.fixture({'local':11,'city':41,'regional':81}[scale],goal)
    if people!=3:
        # Keep the same grid/tiles but sample a fourth or second participant.
        p=data['starts']
        if people==2:data['starts']=[p[0],p[-1]]
        else:data['starts']=[*p,(p[2][0],p[0][1])]
        data['moved']=[destination(data['starts'][0],65.,12.),*data['starts'][1:]]
    data['region']['accuracy']=[12.]*(people-1)+[0. if goal=='fixed' else 12.]
    return data


def run(data,modes,traffic,variant,enabled):
    stats=Counter()
    original_eligible=solver._simple_free_eligible
    original_batch=solver.fixed_taxi_batch
    def eligible(network,sources,views):
        has_car=any(s.mode=='car' for s in sources)
        if has_car:
            stats['car_eligibility_checks']+=1
            if not enabled and variant=='dense-car':
                return False
        answer=original_eligible(network,sources,views)
        if has_car:stats['car_eligible']+=int(answer)
        return answer
    def taxi(network,sources,target,view=None,cancel=None):
        stats['taxi_batches']+=1
        stats['taxi_queries']+=len(sources)
        stats['taxi_arcs_max']=max(stats['taxi_arcs_max'],len(network.car.arc_edge))
        guided=(len(network.car.arc_edge)>=20000 and
                (target,sources[0].walking_mps) in getattr(network,'_potentials',{}) and
                (view is None or not view.faster)) if sources else False
        stats['taxi_existing_guided']+=int(guided)
        return (original_batch if enabled or variant!='taxi-batch' else guided_taxi)(
            network,sources,target,view,cancel)
    with patch.object(solver,'_simple_free_eligible',eligible),patch.object(uncertainty,'_simple_free_eligible',eligible), \
         patch.object(solver,'fixed_taxi_batch',taxi),patch.object(uncertainty,'fixed_taxi_batch',taxi), \
         patch.object(bench,'cases',lambda *a,**kw:iter(((modes,traffic),))):
        rows=bench.modern(data,len(modes))
    return dict(rows=rows,stats=dict(stats))


def quality(r):
    return {k:r.get(k) for k in ('eta','individual_seconds','route_geometry_present','certified','scope',
           'pending','status','traffic_status','uncertainty_status','uncertainty_seconds','uncertainty_scenarios',
           'optimal_uncertainty_seconds','meeting_accuracy_m')}


def report(case,trials):
    for phase in ('cold','moved'):
        a=[next(r for r in t['on']['rows'] if r['phase']==phase) for t in trials]
        b=[next(r for r in t['off']['rows'] if r['phase']==phase) for t in trials]
        if any('error' in r for r in a+b):
            print('CLEANUP_ERROR',json.dumps(dict(case=case,phase=phase,on=a,off=b)),flush=True)
            continue
        ratios={}
        for name in ('seconds','routing_seconds','sensitivity_seconds'):
            pairs=[y[name]/x[name] for x,y in zip(a,b) if x[name]>0 and y[name]>0]
            if pairs:ratios[name]=dict(median=statistics.median(pairs),pairs=pairs,
                                      on_median=statistics.median(x[name] for x in a),
                                      off_median=statistics.median(x[name] for x in b))
        print('CLEANUP_RESULT',json.dumps(dict(case=case,phase=phase,ratios=ratios,
             quality_on=list(map(quality,a)),quality_off=list(map(quality,b)),
             stats_on=[t['on']['stats'] for t in trials],stats_off=[t['off']['stats'] for t in trials])),flush=True)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('variant',choices=('dense-car','taxi-batch'))
    p.add_argument('scale',choices=('local','city','regional'))
    p.add_argument('--pbf',type=Path)
    p.add_argument('--repeat',type=int,default=7)
    p.add_argument('--people',type=int,choices=(2,3,4),default=3)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.repeat<3:raise ValueError('At least three paired trials required')
    if a.pbf:print('PBF_SHA256',hashlib.file_digest(a.pbf.open('rb'),'sha256').hexdigest(),flush=True)
    results=[]
    goals=('free',) if a.variant=='dense-car' else ('fixed','free')
    for goal in goals:
        data=real_fixture(a.pbf,a.scale,goal,a.people) if a.pbf else synthetic_fixture(a.scale,goal,a.people)
        modes=[('car',)*a.people,('walking',)+('car',)*(a.people-1)] if a.variant=='dense-car' else [('taxi',)*a.people,('walking',)+('taxi',)*(a.people-1)]
        if goal=='fixed':modes=[m[:-1]+('stationary',) for m in modes]
        for mode in dict.fromkeys(modes):
            for traffic in (False,True) if any(m in ('car','taxi') for m in mode) else (False,):
                case=dict(variant=a.variant,scale=a.scale,real=bool(a.pbf),modes=mode,traffic=traffic)
                trials=[]
                for i in range(a.repeat):
                    pair={}
                    for enabled in ((True,False) if i%2==0 else (False,True)):
                        pair['on' if enabled else 'off']=run(data,mode,traffic,a.variant,enabled)
                    trials.append(pair)
                report(case,trials)
                results.append(dict(case=case,trials=trials))
                a.output.write_text(json.dumps(results))
    if any('error' in r for entry in results for pair in entry['trials'] for trial in pair.values() for r in trial['rows']):
        raise SystemExit('Benchmark scenario error; do not infer no benefit')
    if a.pbf and a.scale=='regional':
        for entry in results:
            if not any(m=='taxi' for m in entry['case']['modes']):continue
            for pair in entry['trials']:
                for trial in pair.values():
                    rows={r['phase']:r for r in trial['rows']}
                    if rows['cold']['route_geometry_present'] and not rows['moved']['route_geometry_present']:
                        raise SystemExit('Regional GPS shift lost previously available route')


if __name__=='__main__':main()
