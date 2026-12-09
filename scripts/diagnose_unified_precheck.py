"""Diagnostic only: inspect the very first nominal precheck, then stop."""
import sys,json,time
from pathlib import Path
from unittest.mock import patch
import compare_legacy as bench
sys.path[:0]=[str(bench.ROOT),str(bench.ROOT/'tests')]
from custom_components.meetup import search
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.tile_grid import point_tile
from math import isfinite

class Done(BaseException):pass

def main(pbf,fixture,out):
    PBFIndex(pbf,pbf.with_suffix('.sqlite')).build()
    c=json.loads(fixture.read_text())['results'][0]['case']
    assert (c['seed'],c['case'],c['traffic_seed'])==(4832081269412540,2,6731936424760193808)
    original=search.SearchEngine._isolated_walk
    reach=search.SearchEngine._directed_reach
    logs=[]
    def traced(self,o,src,coverage,radius,**kwargs):
        # Trace the actual return/break line and locals of the existing implementation.
        last={}
        def trace(frame,event,arg):
            if frame.f_code is reach.__code__:
                if event=='return':
                    local=frame.f_locals
                    last.update(line=frame.f_lineno,seen=len(local.get('seen',())),pending=len(local.get('stack',())),
                                kind=local.get('kind'),node=local.get('v'),nodes=len(local.get('nodes',())),
                                terminals=len(local.get('terminals',())))
                return trace
        sys.settrace(trace)
        try:result=reach(self,o,src,coverage,radius,**kwargs)
        finally:sys.settrace(None)
        logs.append(dict(slot=source_indices[id(src)],reverse=kwargs.get('reverse') is not None,success=result is not None,**last))
        return result
    def isolated(self,sources,target,coverage,cancel,radius,*args,**kwargs):
        if kwargs.get('cost_views') is None or kwargs.get('overlay') is None:
            return original(self,sources,target,coverage,cancel,radius,*args,**kwargs)
        source_indices.clear();source_indices.update((id(s),i) for i,s in enumerate(sources))
        o=kwargs['overlay'];views=kwargs['cost_views']
        with patch.object(search.SearchEngine,'_directed_reach',traced):
            result=original(self,sources,target,coverage,cancel,radius,*args,**kwargs)
        print('PRECHECK_DETAIL',json.dumps(dict(result=None if result is None else result[0],probes=logs)),flush=True)
        for i,s in enumerate(sources):
            if i!=1:continue
            f=reach(self,o,s,coverage,radius,view=views[i],target=target,limit=2048)
            if f is None:continue
            nodes,term=f
            # Exact phase-aware reverse: RIDE predecessors retain turn restrictions.
            # Seed terminal carriers, relax only zero-distance junction incidence.
            for j,other in enumerate(sources):
                if j==i:continue
                v=views[j];seen=set();todo=[]
                def add(k,x):
                    if (k,x) not in seen:seen.add((k,x));todo.append((k,x))
                def stop(n):
                    add('root',n)
                    for a in o.car_in(n):
                        if o.stop(a) and isfinite(o.arc_cost(a,v)):add('ride',a)
                    # A stop at an outgoing arc start is allowed after a legal turn.
                    for a in o.car_out(n):
                        if o.stop(a) and isfinite(o.arc_cost(a,v)):
                            for b in o.reverse_turns(a):
                                if isfinite(o.arc_cost(b,v)):add('ride',b)
                for k,n in term:
                    if k=='walk':
                        add('access',n);add('egress',n)
                        cn=o.other(k,n)
                        if cn>=0:stop(cn)
                    else:stop(n)
                for k,n in todo:
                    if len(seen)>2048:break
                    if k in ('access','egress'):
                        for a,*_ in o.walk_edges(n,reverse=True):add(k,a)
                        if k=='egress':
                            cn=o.other('walk',n)
                            if cn>=0:stop(cn)
                    elif k=='ride':
                        if not isfinite(o.arc_cost(n,v)):continue
                        _,u,_,*_=o.arc(n)
                        for a in o.reverse_turns(n):
                            if isfinite(o.arc_cost(a,v)):add('ride',a)
                        if o.stop(n):
                            add('root',u)
                            wn=o.other('car',u)
                            if wn>=0:add('access',wn)
                hits=[(a.graph,a.edge) for a in other.roots if ('access' if a.graph=='walk' else 'root',o.node(a)) in seen]
                print('REVERSE_PHASE_PROBE',json.dumps(dict(slot=j,seen=len(seen),root_hits=hits)),flush=True)
        (out/'precheck.json').write_text(json.dumps(logs))
        raise Done
    source_indices={}
    points=c['points']
    config=dict(raw=None,key=point_tile(points[0]),feature=points[:2],starts=points,cold_pbf=str(pbf),
                audit_routes=True,walking_speeds=c['walking_kmh'],traffic_seed=c['traffic_seed'],
                traffic_flags=c['traffic_flags'],flight_directory=str(out/'flight'),zone_indices=(),
                position_phases=dict(cold=points),
                region=dict(tiles=[],area=600.,goal='free',accuracy=c['accuracy_m']))
    with patch.object(search.SearchEngine,'_isolated_walk',isolated),patch.object(bench,'cases',lambda *a,**kw:iter(((tuple(c['modes']),True),))):
        try:bench.modern(config,4)
        except Done:pass
    assert logs

if __name__=='__main__':main(*map(Path,sys.argv[1:]))
