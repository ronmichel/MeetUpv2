"""Ported behaviour and independent oracles from MeetUp v0.6.1.

Origins: test_routing.py, test_travel_time.py, test_stationary.py,
test_car_profile.py. The oracle uses raw fixture links, never CSR labels.
Snap fractions are supplied by the production snap; the analytic tests
separately check paid connectors, directions and interior positions.
"""
from collections import defaultdict
from heapq import heappop, heappush
from itertools import combinations, permutations
from math import inf, isfinite
import random

import pytest

from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.snapping import make_source, SnapError
from custom_components.meetup.solver import solve
from custom_components.meetup.tile_grid import destination, distance, interpolate
from custom_components.meetup.zone_approach import prepare_target
from test_core import BASE, osm, xy


def graph(nodes, links):
    ways=[((a+1,b+1),{'highway':'footway','oneway:foot':
           'no' if f and bwd else 'yes' if f else '-1'})
          for a,b,*flags in links for f,bwd in [flags or (True,True)]]
    return compile_network(osm(nodes,ways))


def walk(n,points,speeds):
    guard=ConnectorGuard(n)
    return tuple(make_source(n,guard,p,'walking',v,100.) for p,v in zip(points,speeds))


def reference(n, nodes, links, sources, target=None):
    """Complete Dijkstra and continuous interval feasibility; no V2 search."""
    roots=[s.roots[0] for s in sources]
    attachments=roots+([target.walk[0]] if target else [])
    cuts=defaultdict(list)
    for i,a in enumerate(attachments):
        way=n.walk.edge_way[a.edge]-100
        u,v,*_=links[way]
        # Map actual CSR orientation to the original fixture orientation.
        f=a.fraction if n.walk.osm_id[n.walk.edge_u[a.edge]]==u+1 else 1-a.fraction
        cuts[way].append((f,len(nodes)+i))
    adj=defaultdict(list);edges=[]
    for j,(u,v,*flags) in enumerate(links):
        forward,backward=flags or (True,True)
        rows=[(0.,u),*sorted(cuts[j]),(1.,v)]
        for (f,a),(g,b) in zip(rows,rows[1:]):
            length=distance(nodes[u],nodes[v])*(g-f)
            edges.append((a,b,length,forward,backward))
            if forward:adj[a].append((b,length))
            if backward:adj[b].append((a,length))
            # Identical positions are identical graph vertices, including
            # zero-length split pieces at an endpoint of a directed edge.
            if f==g:
                adj[a].append((b,0.));adj[b].append((a,0.))
    times=[]
    for i,s in enumerate(sources):
        start=len(nodes)+i;d={start:roots[i].seconds};heap=[(d[start],start)]
        while heap:
            t,u=heappop(heap)
            if t!=d[u]:continue
            for v,w in adj[u]:
                cost=t+w/s.walking_mps
                if cost<d.get(v,inf):d[v]=cost;heappush(heap,(cost,v))
        times.append(d)
    if target:
        return tuple(d.get(len(nodes)+len(sources),inf)+target.walk[0].meters/s.walking_mps
                     for d,s in zip(times,sources))
    vertices=set(adj)|{v for a,b,*_ in edges for v in (a,b)}
    upper=min((max(d.get(v,inf) for d in times) for v in vertices),default=inf)
    if not isfinite(upper):return inf
    def feasible(t):
        if any(all(d.get(v,inf)<=t for d in times) for v in vertices):return True
        for u,v,length,forward,backward in edges:
            common=[(0.,length)]
            for d,s in zip(times,sources):
                intervals=[]
                if forward and d.get(u,inf)<=t:intervals.append((0.,min(length,(t-d[u])*s.walking_mps)))
                if backward and d.get(v,inf)<=t:intervals.append((max(0.,length-(t-d[v])*s.walking_mps),length))
                common=[(max(a,c),min(b,e)) for a,b in common for c,e in intervals if max(a,c)<=min(b,e)]
                if not common:break
            if common:return True
        return False
    lower=0.
    for _ in range(55):
        mid=(upper+lower)/2
        if feasible(mid):upper=mid
        else:lower=mid
    return upper


@pytest.mark.parametrize('points,speeds,expected',[
    ((0,1000),(1.,2.),1000/3),
    ((0,1000,100),(1.,2.,1.),1000/3),
    ((250,250,250),(1.,1.,1.),0.),
    ((0,250,1000),(1.,1.,1.),500.),
])
def test_legacy_analytic_weighted_and_mid_edge(points,speeds,expected):
    n=graph([BASE,xy(1000)],[(0,1)])
    r=solve(n,walk(n,[xy(x) for x in points],speeds))
    assert r.seconds==pytest.approx(expected,abs=1e-5)
    assert max(r.individual_seconds)==r.seconds


def test_legacy_weighted_permutations_and_connector():
    n=graph([BASE,xy(1000)],[(0,1)])
    points=[BASE,xy(1000),xy(150)];speeds=(.8,2.4,1.1)
    expected=solve(n,walk(n,points,speeds))
    for order in permutations(range(3)):
        got=solve(n,walk(n,[points[i] for i in order],[speeds[i] for i in order]))
        assert got.seconds==pytest.approx(expected.seconds,abs=1e-6)
        assert got.individual_seconds==pytest.approx([expected.individual_seconds[i] for i in order],abs=1e-6)
    r=solve(n,walk(n,[destination(BASE,0,40),xy(1000)],(1.,2.)))
    assert r.seconds==pytest.approx(1040/3,abs=.002)


def test_legacy_directed_disconnected_and_snap_limit():
    pts=[BASE,xy(1000)]
    n=graph(pts,[(0,1,True,False)])
    r=solve(n,walk(n,pts,(1.,3.)))
    assert r.seconds==pytest.approx(1000,abs=1e-5)
    assert distance(r.point,pts[1])<1e-5
    with pytest.raises(SnapError):walk(n,[xy(0,1000)],(1.,))
    pts+= [xy(0,1000),xy(1000,1000)]
    n=graph(pts,[(0,1),(2,3)])
    assert solve(n,walk(n,pts[:3],(1.,2.,3.))) is None


def test_legacy_off_shortest_pair_path():
    pts=[(0.,0.),(0.,.002),(.002,.001),(.001,.001)]
    n=graph(pts,[(0,1),(0,3),(1,3),(2,3)])
    r=solve(n,walk(n,pts[:3],(1.,)*3))
    assert r.point[0]>0
    assert r.seconds<distance(pts[0],pts[1])+distance(pts[2],pts[3])


@pytest.mark.parametrize('seed,count,cases',[(2026,3,45),(1771,2,80),(1771,3,80),(85,3,100)])
def test_legacy_independent_directed_graph_oracle(seed,count,cases):
    rng=random.Random(seed)
    fixed=seed==85
    for case in range(cases):
        side=3 if seed==2026 else 4
        nodes=[(i//side*.001,i%side*.001) for i in range(side*side)]
        links=[(i,j,*rng.choice([(True,True),(True,False),(False,True)]))
               for i,j in combinations(range(len(nodes)),2)
               if (j-i==side or j-i==1 and i//side==j//side) and rng.random()<.78]
        available=sorted({i for a,b,*_ in links for i in (a,b)})
        if len(available)<count:continue
        n=graph(nodes,links)
        points=[nodes[i] for i in rng.sample(available,count)]
        if rng.random()<.5:
            a,b,*_=rng.choice(links);points[0]=destination(interpolate(nodes[a],nodes[b],.37),25,8)
        speeds=[rng.uniform(.3,3.3) for _ in points]
        sources=walk(n,points[:-1] if fixed else points,speeds)
        goal=prepare_target(n,ConnectorGuard(n),points[-1],100.) if fixed else None
        expected=reference(n,nodes,links,sources,goal)
        r=solve(n,sources,goal)
        upper=max(expected) if fixed else expected
        if not isfinite(upper):assert r is None
        else:
            assert r is not None, (case,points,links)
            assert r.seconds==pytest.approx(upper,abs=1e-6)
            if fixed:assert r.individual_seconds==pytest.approx(expected,abs=1e-6)


def test_legacy_fixed_offroad_target_and_direction():
    pts=[BASE,xy(1000)]
    n=graph(pts,[(0,1)])
    goal=prepare_target(n,ConnectorGuard(n),destination(xy(400),0,12),100.)
    r=solve(n,walk(n,pts,(1.,2.)),goal)
    assert r.point==goal.point
    assert r.individual_seconds==pytest.approx((412,306),abs=.002)
    n=graph(pts,[(0,1,True,False)])
    assert solve(n,walk(n,pts[1:],(1.,)),prepare_target(n,ConnectorGuard(n),BASE,100.)) is None
    r=solve(n,walk(n,pts[:1],(1.,)),prepare_target(n,ConnectorGuard(n),pts[1],100.))
    assert r.seconds==pytest.approx(1000,abs=1e-5)


def test_legacy_asymmetric_car_and_mixed_interior():
    pts=[BASE,xy(1000)];n=compile_network(osm(pts,[((1,2),{'maxspeed:forward':'60','maxspeed:backward':'30'})]))
    g=ConnectorGuard(n)
    r=solve(n,tuple(make_source(n,g,p,'car',1.,100.) for p in pts))
    assert r.seconds==pytest.approx(40.,abs=1e-6)
    assert distance(BASE,r.point)==pytest.approx(2000/3,abs=1e-5)
    assert r.routes[0].meters==pytest.approx(2000/3,abs=1e-5)
    n=compile_network(osm(pts,[((1,2),{'maxspeed':'36'})]));g=ConnectorGuard(n)
    sources=(make_source(n,g,xy(100),'car',1.,100.),make_source(n,g,xy(900),'walking',1.,100.))
    r=solve(n,sources)
    assert r.seconds==pytest.approx(800/11,abs=1e-6)
    assert sum(x.meters for x in r.routes)==pytest.approx(800,abs=1e-5)


def test_legacy_car_partial_fixed_and_mixed_profiles():
    pts=[BASE,xy(1000)];n=compile_network(osm(pts,[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    g=ConnectorGuard(n)
    r=solve(n,(make_source(n,g,xy(200),'car',1.,100.),),prepare_target(n,g,xy(700),100.))
    assert r.seconds==pytest.approx(50.,abs=1e-5)
    assert r.routes[0].meters==pytest.approx(500.,abs=1e-5)
    r=solve(n,(make_source(n,g,BASE,'car',1.,100.),make_source(n,g,xy(500),'walking',1.,100.)),prepare_target(n,g,pts[1],100.))
    assert r.individual_seconds==pytest.approx((100.,500.),abs=1e-5)


def test_legacy_exact_node_on_incoming_reverse_only_edge():
    # An incoming projection used to create fraction 1-2ulp at an exact
    # GPS node, preventing transfer onto its other legal outgoing road.
    from custom_components.meetup.tile_grid import project
    a,b,c=(0.,.002),(0.,.003),(.001,.003)
    assert project(b,a,b)==(1.,b,0.)
    n=graph([a,b,c],[(0,1,False,True),(1,2,True,False)])
    result=solve(n,walk(n,[b],(1.,)),prepare_target(n,ConnectorGuard(n),c,100.))
    assert result and result.seconds==pytest.approx(distance(b,c),abs=1e-6)
