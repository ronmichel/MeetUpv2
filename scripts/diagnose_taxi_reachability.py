"""Diagnostic only: independent finite-topology reachability of failed four-taxi solves."""
import json,sys,time
from pathlib import Path
from unittest.mock import patch
from math import isfinite
import compare_legacy as bench
sys.path[:0]=[str(bench.ROOT),str(bench.ROOT/'tests')]
from custom_components.meetup import solver
from custom_components.meetup.csr_graph import STOP
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.tile_grid import point_tile

def reach(o,src,view):
    access=set();rides=set();egress=set();term=set()
    aq=[];rq=[];eq=[]
    def add(s,q,n):
        if n not in s:s.add(n);q.append(n)
    def ride(a):
        if isfinite(o.arc_cost(a,view)):add(rides,rq,a)
    def stop(n):
        term.add(o.terminal('car',n))
        w=o.other('car',n)
        if w>=0:add(egress,eq,w)
    for root in src.roots:
        n=o.node(root)
        if root.graph=='walk':add(access,aq,n)
        else:
            if any(o.network.car.arc_flags[a]&STOP for a in o.network.car.arcs(root.edge)):stop(n)
            for a in o.car_out(n):
                if o.stop(a):ride(a)
    for n in aq:
        term.add(('walk',n))
        for v,*_ in o.walk_edges(n):add(access,aq,v)
        c=o.other('walk',n)
        if c>=0:
            for a in o.car_out(c):
                if o.stop(a):ride(a)
    for a in rq:
        n=o.arc_end(a)
        if o.stop(a):stop(n)
        for b in o.turns(a):
            if isfinite(o.arc_cost(b,view)):
                if o.stop(b):stop(o.arc(b)[1])
                ride(b)
    for n in eq:
        term.add(('walk',n))
        for v,*_ in o.walk_edges(n):add(egress,eq,v)
    return access,rides,egress,term

def counts(sets):
    return [len(x) for x in sets]

def intersections(sets):
    return dict(all=len(set.intersection(*sets)),without=[len(set.intersection(*(s for j,s in enumerate(sets) if j!=i))) for i in range(len(sets))])

def main(pbf,fixture,out):
    PBFIndex(pbf,pbf.with_suffix('.sqlite')).build()
    data=json.loads(fixture.read_text())
    c=data['results'][0]['case']
    assert (c['seed'],c['case'],tuple(c['modes']))==(4832081269412540,2,('taxi',)*4)
    orig=solver.solve
    original_labels=solver.Labels
    diagnostics=[]
    def solve(network,sources,target=None,**kwargs):
        views=kwargs.get('cost_views')
        eligible=target is None and len(sources)==4 and all(s.mode=='taxi' for s in sources) and views and all(v is not None and v.kind=='nominal' for v in views)
        if not eligible:return orig(network,sources,target,**kwargs)
        labs=[]
        def labels(*args,**kw):
            lab=original_labels(*args,**kw);labs.append(lab);return lab
        with patch.object(solver,'Labels',labels):
            result=orig(network,sources,target,**kwargs)
        if result is not None or len(labs)!=4:return result
        started=time.monotonic()
        o=solver.make_overlay(network,sources,target,views)
        actual=[reach(o,s,v) for s,v in zip(sources,views)]
        access=[a[0] for a in actual];term=[a[3] for a in actual]
        observed=[set(l.terminal) for l in labs]
        delta=[dict(missing=len(t-l),extra=len(l-t)) for t,l in zip(term,observed)]
        evidence=dict(walk_nodes=o.node_count('walk'),car_arcs=o.arc_count,root_counts=[len(s.roots) for s in sources],
                      access=counts(access),access_intersection=intersections(access),
                      ride=counts([a[1] for a in actual]),egress=counts([a[2] for a in actual]),
                      terminal=counts(term),terminal_intersection=intersections(term),
                      solver_terminal=counts(observed),solver_intersection=intersections(observed),delta=delta,
                      solver_access=counts([l.access_settled for l in labs]),seconds=time.monotonic()-started)
        diagnostics.append(evidence)
        print('TAXI_REACHABILITY',json.dumps(evidence),flush=True)
        (out/'reachability.json').write_text(json.dumps(diagnostics,indent=2))
        return result
    points=c['points']
    config=dict(raw=None,key=point_tile(points[0]),feature=points[:2],starts=points,cold_pbf=str(pbf),
                audit_routes=True,walking_speeds=c['walking_kmh'],traffic_seed=c['traffic_seed'],
                traffic_flags=c['traffic_flags'],flight_directory=str(out/'flight'),zone_indices=(),
                position_phases=dict(cold=points,unchanged=points),
                region=dict(tiles=[],area=600.,goal='free',accuracy=c['accuracy_m']))
    with patch.object(solver,'solve',solve),patch.object(bench,'cases',lambda *a,**kw:iter(((tuple(c['modes']),True),))):
        rows=bench.modern(config,4)
    (out/'rows.json').write_text(json.dumps(rows,indent=2))
    print('TAXI_DIAGNOSIS',json.dumps(dict(probes=len(diagnostics),rows=[dict(phase=r.get('phase'),route=r.get('route_available'),status=r.get('status'),error=r.get('error')) for r in rows])),flush=True)
    assert diagnostics, 'No failed nominal solve reproduced'

if __name__=='__main__':main(*map(Path,sys.argv[1:]))
