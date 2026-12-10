"""Diagnostic comparison only; production sources remain unmodified."""
import argparse,hashlib,inspect,json,math,sys,tempfile,time
from pathlib import Path
from dataclasses import replace
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
from cleanup_ablation import bench
from replay_oberbayern import replay
from custom_components.meetup import search
from custom_components.meetup.proximity import Position
from custom_components.meetup.tiles import TileDisk,TileProvider
from custom_components.meetup.prepared import PreparedDisk
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.snapping import relax_source,Attachment
from custom_components.meetup.csr_graph import GPS
from custom_components.meetup.tile_grid import distance
from custom_components.meetup.traffic.matching import Evidence,Matcher,TrafficCostView
from simulated_traffic import SimulatedTraffic

def dump(p,d):
    p.write_text(json.dumps(d,indent=2,default=str))

def load_case(shard,seed,case):
    fixture=next(x for x in json.loads((shard/'fixtures.json').read_text())['cases'] if x['case']['case']==case)
    assert fixture['case']['seed']==seed
    tiles=set();original={}
    for v in ('main','pr54'):
        logs=sorted((shard/v/'flight').glob(f'{seed}-{case}-*/meetup-*.json'))
        assert logs,(seed,case,v)
        ts=set();ks=set()
        for p in logs:
            d=json.loads(p.read_text())
            for e in d['timeline']:
                if e['kind']=='tile_provider':
                    ks.update(tuple(x['key']) for x in e['tiles'] if x.get('source') and not x.get('error'))
                if e['kind']=='simulated_traffic_request':ts.add(tuple(e['tile']))
        tiles.update(ks);original[v]=dict(tiles=sorted(ks),traffic=sorted(ts),logs=len(logs))
    return fixture,tuple(sorted(tiles)),original

def attachment(a,s,n,guard):
    g=n.car if a.graph=='car' else n.walk
    return dict(graph=a.graph,edge=a.edge,way=g.edge_way[a.edge],fraction=a.fraction,point=a.point,meters=a.meters,seconds=a.seconds,
                guard_permits=guard.permits(s.point,a.point) if s is not None else None)

def describe(ss,tt,r,e):
    n=e.network
    out=dict(roots=[[attachment(a,s,n,e.guard) for a in s.roots] for s in ss],
             modes=[s.mode for s in ss],uncertain=[s.position_assumption_uncertain for s in ss],
             target_roots=[attachment(a,None,n,e.guard) for a in tt.attachments] if tt else [],
             target_uncertain=tt.air_fallback if tt else None,found=r is not None)
    if r is not None:
        out.update(eta=r.seconds,meeting=r.point,individual=r.individual_seconds,paths=[x.meters for x in r.routes],
                   selected=[dict(first_steps=x.steps[:3],last_steps=x.steps[-3:],
                       roots=[attachment(a,s,n,e.guard) for a in s.roots if not x.steps or any(distance(a.point,p)<1e-4 for p in x.steps[0][1:3])])
                       for s,x in zip(ss,r.routes)],settled=r.settled_phase1+r.settled_phase2)
    return out

def fixed(pbf,fixture,tiles,out,phases=('cold','unchanged','moved','restored')):
    c=fixture['case'];flags=tuple(c['traffic_flags']);pbf=PBFIndex(pbf,pbf.with_suffix('.sqlite'));pbf.build()
    with tempfile.TemporaryDirectory() as td:
        e=search.SearchEngine(TileProvider(TileDisk(td),pbf=pbf),PreparedDisk(td),None)
        for k,r,err in e.provider.get_many(tiles):
            assert r is not None and not err,(k,err)
            e.records[k]=r
        e.activate(profile='both')
        coverage=search.Coverage(frozenset(e.records));n=e.network
        if any(flags):
            client=e.client=SimulatedTraffic(e,c['traffic_seed']);run=client.begin()
            for y,x in tiles:client.fetch(run,'vector',(13,x,y))
            matcher=Matcher.shared(n,client);observations=Evidence()
            for a in range(len(n.car.arc_edge)):observations[a]=matcher.observe(a,run)
            view=TrafficCostView(n.car,observations,'nominal')
            # Full evidence hash independent of matching order.
            traffic_hash=hashlib.sha256(repr([(a,observations[a]) for a in range(len(n.car.arc_edge))]).encode()).hexdigest()
            blocked=frozenset(a for a in observations if not math.isfinite(view.cost(a)))
        else:view=None;traffic_hash=None;blocked=frozenset()
        report=dict(graph=e.key.hex(),tiles=list(tiles),car_arcs=len(n.car.arc_edge),walk_edges=len(n.walk.edge_len),
                    traffic_hash=traffic_hash,traffic_tiles=len(tiles) if view is not None else 0,closed=len(blocked),phases={})
        for phase in phases:
            points=c['moved'] if phase=='moved' else c['points']
            positions=tuple(Position(tuple(p),m,s/3.6,a,i==c['zone_index']) for i,(p,m,s,a) in enumerate(zip(points,c['modes'],c['walking_kmh'],c['accuracy_m'])))
            state,mobile,anchor=search.classify(positions,False)
            e.near_groups=search.nearby_groups(positions,flags,())
            e.source_memo.clear();e.static_memo=e.target_memo=e.resort_memo=e.traffic_resort_memo=None
            views=tuple(view if flags[i] else None for i in mobile)
            deadline=time.monotonic()+240
            def cancel():
                if time.monotonic()>=deadline:raise TimeoutError('fixed-domain diagnostic limit')
            def solve(ss,tt,traffic=True):
                return search.solve(n,ss,tt,coverage=coverage,cost_views=views if traffic else None,cancel=cancel)
            d={}
            try:
                ss,tt,static=e._static(positions,mobile,anchor,100.,500.,500.,coverage,cancel,tolerance=0.,last_loaded=True,can_expand=False)
                normal=tuple(replace(e.source_memo[i][1],group=None) for i in mobile)
                initial=e.target_memo[1] if anchor is not None else None
                ss=tuple(replace(s,group=None) for s in ss)
                d['normal']=describe(normal,initial,solve(normal,initial),e)
                d['static_recovered']=describe(ss,tt,static,e)
                r=solve(ss,tt)
                d['fixed_before_traffic_recovery']=describe(ss,tt,r,e)
                if r is None:
                    kw=dict(deadline=deadline,cost_views=views if any(flags) else None,blocked=blocked,seed_point=static.point if static else None)
                    if 'after_failure' in inspect.signature(e._last_resort).parameters:kw['after_failure']=True
                    ss,tt,r=e._last_resort(ss,tt,coverage,cancel,100.,**kw)
                d['fixed_final']=describe(ss,tt,r,e)
                if r is not None:
                    # Remove unnecessary recovery independently for every participant.
                    tests=[]
                    for i,s in enumerate(ss):
                        if s.roots!=normal[i].roots:
                            trial=ss[:i]+(normal[i],)+ss[i+1:]
                            rr=solve(trial,tt)
                            tests.append(dict(slot=mobile[i],kind='restore_normal',found=rr is not None,eta=rr.seconds if rr else None))
                        if s.mode=='car':
                            h=n.car_index.nearest(s.point,math.pi*6371008.8,lambda edge,q:any(n.car.arc_flags[a]&GPS for a in n.car.arcs(edge)),cancel)
                            tests.append(dict(slot=mobile[i],kind='geometric_nearest',meters=h[3] if h else None,edge=h[0] if h else None))
                            # Compare the selected start against all closer projected
                            # road candidates while holding other participants' roots fixed.
                            route=r.routes[i]
                            chosen=next((a for a in s.roots if route.steps and distance(a.point,route.steps[0][2])<1e-4),None)
                            if chosen is None and len(s.roots)==1:chosen=s.roots[0]
                            if chosen is not None and h is not None and chosen.meters>h[3]+1e-5:
                                candidates=sorted((x for x in n.car_index.radius(s.point,chosen.meters+1e-4,cancel)
                                                   if any(n.car.arc_flags[a]&GPS for a in n.car.arcs(x[0]))),key=lambda x:(x[3],x[0],x[1]))
                                probes=[]
                                for hit in candidates[:32]:
                                    root=Attachment('car',*hit,0.)
                                    trial=ss[:i]+(replace(s,roots=(root,),free_radius=max(100.,root.meters)),)+ss[i+1:]
                                    rr=solve(trial,tt)
                                    probes.append(dict(meters=hit[3],edge=hit[0],found=rr is not None,eta=rr.seconds if rr else None))
                                    if rr is not None:break
                                tests.append(dict(slot=mobile[i],kind='nearest_feasible_projection',selected_meters=chosen.meters,total_candidates=len(candidates),
                                                  probes=probes,exhaustive=bool(probes and (probes[-1]['found'] or len(probes)==len(candidates)))))

                        elif s.mode in ('walking','taxi'):
                            expanded=relax_source(n,e.guard,s,100.,500.,positions[mobile[i]].accuracy,'guarded',cancel)
                            if expanded.roots!=s.roots:
                                trial=ss[:i]+(expanded,)+ss[i+1:];rr=solve(trial,tt)
                                tests.append(dict(slot=mobile[i],kind='guarded_extra',found=rr is not None,eta=rr.seconds if rr else None,
                                                  chosen=describe(trial,tt,rr,e).get('selected',[None]*len(ss))[i] if rr else None))
                    d['ablation']=tests
                    if anchor is not None and tt!=initial:
                        rr=solve(ss,initial);d['original_target']=dict(found=rr is not None,eta=rr.seconds if rr else None)
                if r is not None and not any(flags):
                    # Compare exact finite graph and report the bound independently.
                    proof=search.proof(n,e.open_index,ss,tt,r,coverage,tuple(max(s.free_radius,max(a.meters for a in s.roots),100.) for s in ss),10.,cancel)
                    d['proof']={k:v for k,v in proof.items() if k not in ('frontier_scores','frontier_hints')}
            except Exception as exc:
                d['diagnostic_error']=repr(exc)
            report['phases'][phase]=d
            dump(out/'fixed.json',report)
            print('FIXED_PHASE',json.dumps(dict(phase=phase,eta=d.get('fixed_final',{}).get('eta'),error=d.get('diagnostic_error'),ablation=d.get('ablation')),default=str),flush=True)

def main():
    p=argparse.ArgumentParser();p.add_argument('pbf',type=Path);p.add_argument('shard',type=Path);p.add_argument('seed',type=int);p.add_argument('case',type=int);p.add_argument('out',type=Path);p.add_argument('mode',choices=('replay','fixed'))
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    fixture,tiles,original=load_case(a.shard,a.seed,a.case)
    dump(a.out/'fixture.json',dict(fixture=fixture,original=original,union=tiles))
    if a.mode=='replay':
        PBFIndex(a.pbf,a.pbf.with_suffix('.sqlite')).build()
        r=replay(a.pbf,fixture,a.out,fixture['case']['traffic_seed'],availability_only=True);dump(a.out/'replay.json',r)
    else:
        fixed(a.pbf,fixture,tiles,a.out)
        if (a.seed,a.case)==(202612102530,6):
            # Reconstruct the exact smaller first PR54 graph to compare its
            # conditional proof against the common expanded graph.
            first=min((a.shard/'pr54'/'flight').glob(f'{a.seed}-{a.case}-*/meetup-*.json'))
            log=json.loads(first.read_text())
            small=sorted({tuple(x['key']) for ev in log['timeline'] if ev['kind']=='tile_provider'
                          for x in ev['tiles'] if x.get('source') and not x.get('error')})
            assert len(small)==36,(len(small),str(first))
            dst=a.out/'cold36';dst.mkdir(exist_ok=True)
            fixed(a.pbf,fixture,small,dst,phases=('cold',))
if __name__=='__main__':main()
