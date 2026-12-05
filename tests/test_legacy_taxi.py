"""Legacy layered-routing contracts adapted to actual spherical OSM geometry.

The Bellman-Ford oracle from test_multimodal_050.py is retained independently
of V2's CSR search. V2 has zero boarding delay and explicit paid GPS access.
"""
from math import inf
import random

import pytest

from custom_components.meetup.csr_graph import compile_network, FWD
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.snapping import make_source
from custom_components.meetup.solver import solve, fixed_taxi_batch
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.traffic.matching import TrafficCostView, Observation
from custom_components.meetup.tile_grid import distance, interpolate
from test_core import xy, osm


def taxi(n,p,speed=1.,radius=1.):
    return make_source(n,ConnectorGuard(n),p,'taxi',speed,radius)


def fixed(n,s,p,view=None):
    target=prepare_target(n,ConnectorGuard(n),p,1.,taxi=True)
    return solve(n,(s,),target,cost_views=(view,))


def mode_runs(route):
    modes=[]
    for mode,*_ in route.steps:
        if not modes or mode!=modes[-1]:modes.append(mode)
    return modes


def test_legacy_long_walk_access_and_egress_beat_nearest_car():
    points=[xy(0),xy(100),xy(2100),xy(2150)]
    n=compile_network(osm(points,[((1,2),{'highway':'footway'}),((2,3),{'maxspeed':'36'}),((3,4),{'highway':'footway'})]))
    result=fixed(n,taxi(n,points[0]),points[-1])
    assert result.seconds==pytest.approx(350.,abs=1e-5)
    assert mode_runs(result.routes[0])==['walk','car','walk']
    assert sum(x[3] for x in result.routes[0].steps if x[0]=='walk')==pytest.approx(150.,abs=1e-5)


def test_legacy_pure_walk_when_all_driving_is_closed():
    pts=[xy(0),xy(100),xy(200)]
    n=compile_network(osm(pts,[((1,2,3),{'maxspeed':'36'})]))
    view=TrafficCostView(n.car,{i:Observation('closed',inf,inf,inf) for i in range(len(n.car.arc_edge))})
    result=fixed(n,taxi(n,pts[0]),pts[-1],view)
    assert result.seconds==pytest.approx(200.,abs=1e-5)
    assert mode_runs(result.routes[0])==['walk']


def test_legacy_partial_closure_blocks_crossing_not_walking():
    pts=[xy(0),xy(100),xy(200)]
    n=compile_network(osm(pts,[((1,2,3),{'maxspeed':'36'})]))
    a=next(a for a in n.car.arcs(0) if n.car.arc_flags[a]&FWD)
    # Continuous transfer improves on the old node-only 110s solution:
    # walk 60m to the end of the closure, then drive the remaining 140m.
    view=TrafficCostView(n.car,{a:Observation('vector',1.,1.,1.,((.4,.6,inf,inf,inf),))})
    s=taxi(n,pts[0]);result=fixed(n,s,pts[-1],view)
    assert result.seconds==pytest.approx(74.,abs=1e-5)
    assert mode_runs(result.routes[0])==['walk','car']
    assert sum(x[3] for x in result.routes[0].steps if x[0]=='walk')==pytest.approx(60.,abs=1e-5)


def test_legacy_taxi_turn_restriction_can_walk_to_next_road():
    pts=[xy(i*100) for i in range(4)]
    rel={'type':'relation','id':1,'tags':{'type':'restriction','restriction':'no_straight_on'},
         'members':[{'type':'way','role':'from','ref':100},{'type':'node','role':'via','ref':2},{'type':'way','role':'to','ref':101}]}
    n=compile_network(osm(pts,[((1,2),{'oneway':'yes','maxspeed':'36'}),((2,3),{'oneway':'yes','maxspeed':'36'}),((3,4),{'oneway':'yes','maxspeed':'36'})],[rel]))
    assert fixed(n,taxi(n,pts[0]),pts[-1]).seconds==pytest.approx(120.,abs=1e-5)
    assert fixed(n,taxi(n,pts[-1]),pts[0]).seconds==pytest.approx(300.,abs=1e-5)


def oracle(points,links,start,speed):
    # Three-layer, fully independent Bellman-Ford (old exhaustive fixture).
    labels={(layer,i):inf for layer in range(3) for i in range(len(points))}
    labels[0,start]=0.;edges=[];car_nodes=set()
    for u,v,car,forward,backward in links:
        length=distance(points[u],points[v])
        for layer in (0,2):
            edges.extend((((layer,u),(layer,v),length/speed),((layer,v),(layer,u),length/speed)))
        if car:
            car_nodes.update((u,v))
            if forward:edges.append(((1,u),(1,v),length/10))
            if backward:edges.append(((1,v),(1,u),length/10))
    for node in car_nodes:edges.extend((((0,node),(1,node),0.),((1,node),(2,node),0.)))
    for _ in range(len(labels)-1):
        changed=False
        for u,v,cost in edges:
            if labels[u]+cost<labels[v]:labels[v]=labels[u]+cost;changed=True
        if not changed:break
    return tuple(min(labels[0,i],labels[2,i]) for i in range(len(points)))


@pytest.mark.parametrize('seed',range(5))
def test_legacy_random_fixed_taxi_against_independent_expanded_graph(seed):
    rng=random.Random(501+seed)
    for _ in range(10):
        pts=[xy(0)]
        for i in range(6):pts.append(xy(distance(pts[0],pts[-1])+rng.randint(20,100)))
        links=[(i,i+1,rng.random()<.8,True,rng.choice((True,False))) for i in range(6)]
        n=compile_network(osm(pts,[((u+1,v+1),{'highway':'residential' if car else 'footway',
             'maxspeed':'36','oneway':'no' if back else 'yes'}) for u,v,car,forward,back in links]))
        start=rng.randrange(7);speed=rng.choice((1.,1.5,2.));s=taxi(n,pts[start],speed)
        expected=oracle(pts,links,start,speed)
        for i,seconds in enumerate(expected):
            target=prepare_target(n,ConnectorGuard(n),pts[i],1.,taxi=True)
            result=solve(n,(s,),target)
            assert result and result.seconds==pytest.approx(seconds,abs=1e-5)
            assert mode_runs(result.routes[0]).count('car')<=1
            assert fixed_taxi_batch(n,(s,),target)==pytest.approx((seconds,),abs=1e-5)


def test_legacy_traffic_speed_ceiling_on_splits():
    pts=[xy(0),xy(120),xy(240)]
    n=compile_network(osm(pts,[((1,2),{}),((2,3),{'maxspeed:forward':'40','maxspeed:backward':'20'})]))
    from custom_components.meetup.traffic.matching import Matcher
    from custom_components.meetup.traffic.mvt import Feature
    from test_traffic import FakeClient
    a,b,c=pts;h=interpolate(a,b,.5)
    client=FakeClient((Feature((a,h),'residential',1.,60.,False),Feature((h,b),'residential',1.,20.,False),
                       Feature((b,c),'residential',1.,90.,False),Feature((c,b),'residential',1.,90.,False)))
    matcher=Matcher.shared(n,client);run=client.begin()
    observations={}
    for arc in range(len(n.car.arc_edge)):
        for key in matcher.tiles(arc):client.fetch(run,'vector',key)
        observations[arc]=matcher.observe(arc,run)
    view=TrafficCostView(n.car,observations)
    a=next(a for a in n.car.arcs(0) if n.car.arc_flags[a]&FWD)
    assert view.cost(a)==pytest.approx(n.car.arc_base_time[a]*1.25,abs=1e-5)
    for a in n.car.arcs(1):assert view.cost(a)==pytest.approx(n.car.arc_base_time[a],abs=1e-5)
