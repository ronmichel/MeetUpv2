"""Real PBF coordinator stress tests, independent of the solver ablation.
All GPS/traffic inputs are deterministic; no live TomTom/Overpass requests.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from unittest.mock import patch
from math import atan2,cos,sin,radians,degrees
from cleanup_ablation import real_fixture,bench,compile_network,STOP,ConnectorGuard,safe_walk,safe_stops
from custom_components.meetup.tile_grid import (Coverage,point_tile,tile_bbox,tile_area,
    destination,distance,interpolate,corridor)
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.csr_graph import BARRIERS,blocked_node
from custom_components.meetup.connector import intersects
from custom_components.meetup.snapping import make_source
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.solver import solve


def commute_fixture(pbf,people):
    # Public reference points: Berg, Starnberg district, to northeast Munich.
    a,b=(47.967,11.354),(48.155,11.635)
    points=[a,b,interpolate(a,b,.5),destination(interpolate(a,b,.65),90.,2500.)][:people]
    if people>2:points=[*points[0:1],*points[2:],b]
    index=PBFIndex(pbf,pbf.with_suffix('.sqlite'));index.build()
    seed=frozenset(corridor(points,limit=40))
    keys=sorted(k for k in seed|Coverage(seed).frontier() if index.covers(tile_bbox(k)))
    tiles=[];raw={}
    for k in keys:
        part=tuple(index.tile(tile_bbox(k),build=False));tiles.append((k,part))
        raw.update(((e['type'],e['id']),e) for e in part)
    n=compile_network(raw.values());c=n.car;coverage=Coverage(frozenset(keys))
    def accept(e,q):
        return (n.car_to_walk_edge[e]>=0 and c.gps_components[c.edge_u[e]]==c.main_component_id
                and any(c.arc_flags[x]&STOP for x in c.arcs(e)) and coverage.clearance(q)>700.)
    hits=[hit for p in points if (hit:=n.car_index.nearest(p,4000.,accept)) is not None]
    if len(hits)!=people:raise RuntimeError('No connected commute anchor in PBF corridor')
    starts=[h[2] for h in hits]
    span=max(distance(a,b) for a in starts for b in starts)
    if span<25000:raise RuntimeError('Commute fixture unexpectedly short')
    car=n.car
    features=[]
    for p in starts:
        for e,_,_,_ in n.car_index.radius(p,300.):
            a,b=car.endpoints(e);road=raw['way',car.edge_way[e]]['tags'].get('highway','residential')
            features.append((car.point(a),car.point(b),road,12.))
            if len(features)>300:break
    print('REAL_COMMUTE_GRAPH',json.dumps(dict(tiles=len(keys),car_arcs=len(car.arc_edge),
          walk_edges=len(n.walk.edge_len),span_m=span,points=starts)),flush=True)
    return dict(raw=None,key=keys[0],feature=starts[:2],starts=starts,
                region=dict(tiles=tiles,area=sum(map(tile_area,keys)),features=features,accuracy=[12.]*people))


def bearing(a,b):
    lat1,lat2=radians(a[0]),radians(b[0]);lon=radians(b[1]-a[1])
    return degrees(atan2(sin(lon)*cos(lat2),cos(lat1)*sin(lat2)-sin(lat1)*cos(lat2)*cos(lon)))


def barrier_tests(data):
    """Find real, reproducible blocked snaps, not synthetic obstacles."""
    raw={(e['type'],e['id']):e for _,part in data['region']['tiles'] for e in part}
    n=compile_network(raw.values());g=ConnectorGuard(n);car=n.car
    groups={};nodes={i:(e['lat'],e['lon']) for (kind,i),e in raw.items() if kind=='node'}
    for (kind,i),e in sorted(raw.items()):
        t=e.get('tags',{})
        if kind=='node' and blocked_node(t,'walk'):
            groups.setdefault('blocked_node',[]).append((i,nodes[i],nodes[i]))
        elif kind=='way':
            tag=t.get('barrier')
            if tag not in BARRIERS:continue
            for u,v in zip(e['nodes'],e['nodes'][1:]):
                if u in nodes and v in nodes:groups.setdefault(tag,[]).append((i,nodes[u],nodes[v]))
    findings=[];errors=[]
    for tag,segments in sorted(groups.items()):
        # Deterministic spread through the extract; at most 80 samples per type.
        selected=segments[::max(1,len(segments)//80)][:80]
        found=None
        for ident,a,b in selected:
            mid=interpolate(a,b,.5)
            hit=n.car_index.nearest(mid,25.,lambda e,q:n.car_to_walk_edge[e]>=0 and
                car.edge_len[e]>25. and any(car.arc_flags[x]&STOP for x in car.arcs(e)))
            if hit is None:continue
            edge,_,q,d=hit
            if d<.01:continue
            shift=min(40.,max(6.,d+3.))
            p=destination(q,bearing(q,mid),shift)
            if not intersects(q,p,a,b) or safe_walk(n,g,p,100.) or safe_stops(n,g,p,100.):continue
            if not safe_walk(n,None,p,shift+1e-5):continue
            target=max((car.point(v) for v in car.endpoints(edge)),key=lambda t:distance(q,t))
            if distance(target,q)<15.:continue
            found=dict(tag=tag,osm_id=ident,shift_m=shift,point=p,target=target,results=[])
            for mode in ('walking','taxi'):
                try:
                    src=make_source(n,g,p,mode,5/3.6,100.,accuracy=shift+1e-5,walk_recovery=500.)
                    r=solve(n,(src,),prepare_target(n,g,target,100.,taxi=mode=='taxi'))
                    valid=bool(r and src.position_assumption_uncertain and not src.free_radius and
                               all(a.meters<=shift+1e-4 and a.seconds+1e-7>=a.meters/src.walking_mps for a in src.roots))
                    found['results'].append(dict(mode=mode,valid=valid,eta=r.seconds if r else None))
                    if not valid:errors.append(f'{tag}:{ident}:{mode}')
                except Exception as exc:errors.append(f'{tag}:{ident}:{mode}:{exc!r}')
            break
        if found:findings.append(found);print('REAL_BARRIER',json.dumps(found),flush=True)
    print('REAL_BARRIER_COVERAGE',json.dumps(dict(available={k:len(v) for k,v in groups.items()},
          exercised=[f['tag'] for f in findings],errors=errors)),flush=True)
    return findings,errors


def phases(data,goal):
    starts=data['starts'];p=starts[0];people=len(starts)
    sequence=[('cold',0.,65.,12.),('unchanged',0.,65.,12.),
              ('shift_12',12.,65.,12.),('shift_25',25.,245.,25.),
              ('shift_40_unknown',40.,65.,None),('restored',0.,65.,12.)]
    data['position_phases']={name:[destination(p,az,d) if d else p,*starts[1:]]
                             for name,d,az,_ in sequence}
    data['phase_accuracy']={name:[acc]+[12.]*(people-2)+[0. if goal=='fixed' else 12.]
                            for name,_,_,acc in sequence}
    data['region']['goal']=goal;data['audit_routes']=True


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--pbf',type=Path,required=True)
    p.add_argument('--scale',choices=('local','city','regional','commute'),required=True)
    p.add_argument('--people',type=int,choices=(2,3,4),required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    with a.pbf.open('rb') as f:print('PBF_SHA256',hashlib.file_digest(f,'sha256').hexdigest(),flush=True)
    rows=[];errors=[];findings=[]
    def run_case(data,mode,traffic,goal,acquisition='preloaded'):
        case=dict(goal=goal,modes=mode,traffic=traffic,people=a.people,scale=a.scale,acquisition=acquisition)
        with patch.object(bench,'cases',lambda *args,**kw:iter(((mode,traffic),))):
            result=bench.modern(data,a.people)
        rows.extend(dict(case=case,result=r) for r in result)
        for r in result:
            if 'error' in r or not r.get('route_available') or r.get('audit_errors'):
                errors.append(dict(case=case,phase=r.get('phase'),reason=r.get('error',r.get('map_reason')),
                                   audit=r.get('audit_errors')))
            print('REAL_STRESS',json.dumps(dict(case=case,result=r)),flush=True)
        a.output.write_text(json.dumps(dict(rows=rows,barriers=findings,errors=errors)))
    for goal in ('fixed','free'):
        data=commute_fixture(a.pbf,a.people) if a.scale=='commute' else real_fixture(a.pbf,a.scale,goal,a.people)
        if goal=='fixed' and a.people==2:
            findings,failures=barrier_tests(data);errors.extend(failures)
        phases(data,goal)
        modes=[('walking',)*a.people,('car',)*a.people,('taxi',)*a.people,
               ('walking','taxi','car','taxi')[:a.people]]
        if goal=='fixed':modes=[m[:-1]+('stationary',) for m in modes]
        for mode in dict.fromkeys(modes):
            for traffic in (False,True) if any(m in ('car','taxi') for m in mode) else (False,):
                run_case(data,mode,traffic,goal)
        if goal=='fixed' and a.people==2:
            cold={**data,'cold_pbf':str(a.pbf),'position_phases':{k:v for k,v in data['position_phases'].items()
                  if k in ('cold','shift_12','restored')}}
            run_case(cold,('taxi','stationary'),False,goal,'cold_tile_cache')
    stats=Counter(r['result'].get('status','exception') for r in rows)
    print('REAL_STRESS_SUMMARY',json.dumps(dict(cases=len(rows),available=sum(bool(r['result'].get('route_available')) for r in rows),
          uncertain=sum(bool(r['result'].get('position_assumption_uncertain')) for r in rows),
          certified=sum(bool(r['result'].get('certified')) for r in rows),status=stats,
          barriers=len(findings),failures=errors)),flush=True)
    if errors:raise SystemExit('Real OSM availability or correctness gate failed')


if __name__=='__main__':main()
