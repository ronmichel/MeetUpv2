"""Replay the exact GPS inputs of failed Oberbayern scenarios on the same PBF."""
import argparse
from collections import Counter
import json
from pathlib import Path
from time import monotonic
from unittest.mock import patch
from cleanup_ablation import bench,compile_network
from custom_components.meetup import search
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.csr_graph import GPS,BARRIERS
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.snapping import safe_walk,safe_stops
from custom_components.meetup.tile_grid import Coverage,point_tile,tile_bbox


def local_snap_evidence(index,p,mode):
    keys=frozenset((point_tile(p),));keys|=Coverage(keys).frontier()
    raw={};missing=[]
    for k in sorted(keys):
        box=tile_bbox(k)
        if not index.covers(box):
            missing.append((k,'polygon'));continue
        try:part=index.tile(box,build=False)
        except (OSError,ValueError) as e:
            missing.append((k,str(e)));continue
        raw.update(((e['type'],e['id']),e) for e in part)
    n=compile_network(raw.values());g=ConnectorGuard(n);c=n.car
    def describe(h,graph):
        return dict(meters=h[3],way=graph.edge_way[h[0]],point=h[2],fraction=h[1]) if h else None
    h=n.car_index.nearest(p,3000.,lambda e,q:any(c.arc_flags[x]&GPS for x in c.arcs(e)))
    w=n.walk_index.nearest(p,3000.,lambda e,q:True)
    clearance=Coverage(keys-{tuple(k) for k,_ in missing}).clearance(p)
    conditional=sum(any(k.endswith(':conditional') for k in e.get('tags',{})) for e in raw.values())
    return dict(mode=mode,point=p,clearance=clearance,missing=missing,nearest_public_car=describe(h,c),
                nearest_walk=describe(w,n.walk),safe_walk_100=len(safe_walk(n,g,p,100.)),
                safe_walk_500=len(safe_walk(n,g,p,500.)),safe_stops_100=len(safe_stops(n,g,p,100.)),
                car_radius_600_sealed=clearance>602 and (h is None or h[3]>600),
                conditional_elements=conditional,map_issues=n.issues)


def replay(index,fixture,area):
    c=fixture['case'];points=c['points'];moved=c['moved'];modes=tuple(c['modes']);zone=c['zone_index']
    evidence=[];moved_evidence=None
    print('REPLAY_INPUT',json.dumps(dict(case=c,baseline=fixture['baseline'],snap=evidence,moved_snap=moved_evidence)),flush=True)
    data=dict(raw=None,key=point_tile(points[0]),feature=points[:2],starts=points,
              cold_pbf=str(index.pbf),audit_routes=True,walking_speeds=c['walking_kmh'],
              zone_indices=() if zone is None else (zone,),
              position_phases=dict(cold=points),
              region=dict(tiles=[],area=area,goal='fixed' if 'stationary' in modes else 'free',accuracy=c['accuracy_m']))
    from custom_components.meetup import solver as solver_module
    acq=search.SearchEngine._acquire;static=search.SearchEngine._static;solver=solver_module.solve
    attempts=[];batches=[]
    def traced_acquire(self,keys,**kw):
        keys=tuple(keys);loaded,reason=acq(self,keys,**kw)
        missing=[dict(key=k,pbf_covered=self.provider.pbf_covers(k)) for k in keys if k not in self.records]
        if keys:
            row=dict(keys=keys,loaded=loaded,reason=reason,missing=missing,tiles=len(self.records))
            batches.append(row);print('REPLAY_BATCH',json.dumps(row),flush=True)
        return loaded,reason
    def traced_static(self,*args,**kw):
        try:src,target,result=static(self,*args,**kw)
        except search.SnapError as e:
            row=dict(error=str(e),slot=getattr(e,'slot',None),tiles=len(self.records))
            attempts.append(row);print('REPLAY_SNAP_ERROR',json.dumps(row),flush=True);raise
        row=dict(tiles=len(self.records),eta=result.seconds if result else None,
                 sources=[dict(mode=s.mode,point=s.point,roots=[dict(graph=a.graph,
                   way=self.network.car.edge_way[a.edge] if a.graph=='car' else self.network.walk.edge_way[a.edge],
                   point=a.point,meters=a.meters,fraction=a.fraction) for a in s.roots],
                   recovered=s.recovered,uncertain=s.position_assumption_uncertain) for s in src],
                 target=target.point if target else None,issues=self.network.issues)
        attempts.append(row);print('REPLAY_STATIC',json.dumps(row),flush=True)
        return src,target,result
    def traced_solve(network,sources,target=None,**kw):
        start=monotonic()
        traced=kw.get('_failed_car') is not None or not target or len(sources)==1
        if traced:print('REPLAY_SOLVE_START',json.dumps(dict(modes=[s.mode for s in sources],roots=[len(s.roots) for s in sources],fixed=target is not None)),flush=True)
        result=solver(network,sources,target,**kw)
        failed=kw.get('_failed_car') or {}
        if traced:
            print('REPLAY_SOLVE',json.dumps(dict(seconds=monotonic()-start,eta=result.seconds if result else None,
                  roots=[dict(mode=s.mode,count=len(s.roots),roots=[dict(graph=a.graph,point=a.point,meters=a.meters) for a in s.roots[:12]]) for s in sources],
                  failed_car={i:len(v) for i,v in failed.items()})),flush=True)
        return result
    from contextlib import ExitStack
    from custom_components.meetup import zone_approach
    from functools import wraps
    def trace(fn,name):
        @wraps(fn)
        def run(*args,**kwargs):
            start=monotonic();print('STAGE_START',name,('radius',args[3],kwargs) if name in ('safe_walk','safe_stops') else '',flush=True)
            try:return fn(*args,**kwargs)
            finally:print('STAGE_END',name,monotonic()-start,flush=True)
        return run
    with ExitStack() as stack:
        for obj,name in ((search.SearchEngine,'activate'),(search,'compile_network'),(search,'make_source'),(search,'prepare_target')):
            stack.enter_context(patch.object(obj,name,trace(getattr(obj,name),name)))
        for name in ('safe_walk','safe_stops'):
            stack.enter_context(patch.object(zone_approach,name,trace(getattr(zone_approach,name),name)))
        stack.enter_context(patch.object(search.SearchEngine,'_acquire',traced_acquire))
        stack.enter_context(patch.object(search.SearchEngine,'_static',traced_static))
        stack.enter_context(patch.object(search,'solve',traced_solve))
        stack.enter_context(patch.object(solver_module,'solve',traced_solve))
        stack.enter_context(patch.object(bench,'cases',lambda *args,**kw:iter(((modes,False),))))
        rows=bench.modern(data,c['people'])
    out=dict(case=c,baseline=fixture['baseline'],snap=evidence,moved_snap=moved_evidence,rows=rows,batches=batches,static=attempts)
    print('REPLAY_RESULT',json.dumps(dict(case=c,baseline=fixture['baseline'],rows=rows)),flush=True)
    return out


def diagnose(index,cases):
    from custom_components.meetup.connector import intersects
    from custom_components.meetup.snapping import make_source
    from custom_components.meetup.zone_approach import prepare_target
    from custom_components.meetup.solver import solve
    from custom_components.meetup.tile_grid import corridor
    for fixture in cases:
        c=fixture['case']
        if (c['seed'],c['case']) not in ((2023,3),(1014,6)):continue
        points=tuple(map(tuple,c['moved'] if c['seed']==2023 else c['points']))
        modes=c['modes'];keys=frozenset(corridor(points,limit=40));keys|=Coverage(keys).frontier()
        raw={}
        for k in sorted(keys):
            if index.covers(tile_bbox(k)):
                raw.update(((e['type'],e['id']),e) for e in index.tile(tile_bbox(k),build=False))
        n=compile_network(raw.values());g=ConnectorGuard(n)
        if c['seed']==2023:
            p=points[c['move_index']];a=safe_walk(n,None,p,50.,nearest_only=True)[0]
            obstacles=[]
            for e in raw.values():
                t=e.get('tags',{})
                if e['type']=='node':
                    from custom_components.meetup.csr_graph import blocked_node
                    q=(e['lat'],e['lon'])
                    if blocked_node(t,'walk') and intersects(p,a.point,q,q):obstacles.append(e)
                elif e['type']=='way' and (t.get('barrier') in BARRIERS or t.get('highway') in ('motorway','motorway_link') or t.get('motorroad')=='yes'):
                    for u,v in zip(e['nodes'],e['nodes'][1:]):
                        x,y=raw.get(('node',u)),raw.get(('node',v))
                        if x and y and intersects(p,a.point,(x['lat'],x['lon']),(y['lat'],y['lon'])):obstacles.append(dict(id=e['id'],tags=t,nodes=[u,v]))
            print('CONNECTOR_BLOCKER',json.dumps(dict(point=p,snap=a.point,meters=a.meters,permitted=g.permits(p,a.point),obstacles=obstacles)),flush=True)
        else:
            anchor=modes.index('stationary');coverage=Coverage(keys)
            def trial(raw):
                n=compile_network(raw);g=ConnectorGuard(n);target=prepare_target(n,g,points[anchor],100.,taxi=True)
                rows=[]
                for i,m in enumerate(modes):
                    if m=='stationary':continue
                    src=make_source(n,g,points[i],m,c['walking_kmh'][i]/3.6,100.,500.,accuracy=c['accuracy_m'][i],walk_recovery=500.)
                    r=solve(n,(src,),target,coverage=coverage)
                    rows.append(dict(mode=m,eta=r.seconds if r else None,roots=[dict(graph=a.graph,way=(n.car if a.graph=='car' else n.walk).edge_way[a.edge],meters=a.meters) for a in src.roots]))
                return rows
            normal=trial(raw.values())
            # Test only: remove the track exclusion while retaining explicit access prohibitions.
            track=[e for e in raw.values() if e['type']=='way' and e.get('tags',{}).get('highway')=='track']
            changed=[{**e,'tags':{**e['tags'],'highway':'service'}} if e['type']=='way' and e.get('tags',{}).get('highway')=='track' else e for e in raw.values()]
            print('SHORT_GRAPH',json.dumps(dict(case=c,normal=normal,track_counterfactual=trial(changed),tracks=len(track))),flush=True)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--pbf',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--shard',type=int,required=True);p.add_argument('--shards',type=int,default=5)
    p.add_argument('--area',type=float,default=600.)
    p.add_argument('--diagnose-only',action='store_true')
    a=p.parse_args()
    print('PBF_INDEX_START',flush=True)
    index=PBFIndex(a.pbf,a.pbf.with_suffix('.sqlite'));index.build()
    print('PBF_INDEX_READY',flush=True)
    cases=json.loads(Path(__file__).with_name('oberbayern_failures.json').read_text())
    if a.diagnose_only:
        diagnose(index,cases);a.output.write_text('{}');return
    out=[];stats=Counter()
    import faulthandler,signal
    def stop(signum,frame):
        print('DIAGNOSIS_TIMEOUT',flush=True)
        faulthandler.dump_traceback()
        raise SystemExit(124)
    signal.signal(signal.SIGALRM,stop)
    signal.alarm(90)
    faulthandler.dump_traceback_later(10,repeat=True)
    for fixture in [next(x for x in cases if (x['case']['seed'],x['case']['case'])==(4044,9))]:
        row=replay(index,fixture,a.area);out.append(row)
        for r in row['rows']:
            stats['calculations']+=1;stats['available']+=bool(r.get('route_available'))
            stats['audit_errors']+=bool(r.get('audit_errors'))
        a.output.write_text(json.dumps(dict(results=out,stats=stats)))
    signal.alarm(0)
    faulthandler.cancel_dump_traceback_later()
    print('REPLAY_SUMMARY',json.dumps(stats),flush=True)
    if stats['audit_errors'] or stats['available']!=stats['calculations']:raise SystemExit('Replay has unresolved routes')


if __name__=='__main__':main()
