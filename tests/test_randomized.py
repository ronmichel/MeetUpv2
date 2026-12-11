import random
import pytest
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.snapping import make_source
from custom_components.meetup.solver import solve
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.tile_grid import distance
from test_core import xy,osm


@pytest.mark.parametrize('seed',range(24))
def test_pruned_and_unpruned_two_phase_equal(seed):
    rng=random.Random(seed);size=5;points=[xy((j-2)*80,(i-2)*80) for i in range(size) for j in range(size)];ways=[]
    for i in range(size):
        for j in range(size):
            k=i*size+j+1
            for target in ([k+1] if j+1<size else [])+([k+size] if i+1<size else []):
                tags={'maxspeed':str(rng.choice((15,30,60)))}
                if rng.random()<.25:tags['highway']='footway'
                elif rng.random()<.2:tags['oneway']=rng.choice(('yes','-1'))
                ways.append(((k,target),tags))
    n=compile_network(osm(points,ways));g=ConnectorGuard(n)
    starts=rng.sample(points,rng.choice((2,3,4)));modes=[rng.choice(('walking','taxi','car')) for _ in starts];modes[0]='taxi'
    sources=[make_source(n,g,p,m,rng.uniform(1.,2.),.1,100.) for p,m in zip(starts,modes)]
    a=solve(n,sources);b=solve(n,sources,use_grid=False,geometric=False)
    assert (a is None)==(b is None)
    if a is None:return
    assert a.seconds==pytest.approx(b.seconds,abs=1e-6)
    for route in a.routes:
        modes=[s[0] for s in route.steps if s[0]!='gps'];ride_seen=False;after=False
        for m in modes:
            if m=='car':assert not after;ride_seen=True
            elif ride_seen:after=True
        if route.steps:assert distance(route.steps[-1][2],a.point)<1e-4
    # Fixed target on an actual safe road; compare full and heuristic runs.
    t=prepare_target(n,g,points[12],1.)
    x=solve(n,sources,t);y=solve(n,sources,t,geometric=False,use_grid=False)
    assert (x is None)==(y is None)
    if x:assert x.seconds==pytest.approx(y.seconds,abs=1e-6) and x.point==t.point


@pytest.mark.parametrize('seed',range(20))
def test_dense_independent_source_fields_match_arc_solver(seed):
    from custom_components.meetup.solver import _simple_free
    from custom_components.meetup.tile_grid import interpolate
    rng=random.Random(seed+8100);side=5;points=[xy(j*100,i*100) for i in range(side) for j in range(side)]
    ways=[]
    for i in range(side):
        for j in range(side):
            a=i*side+j+1
            for b in ([a+1] if j+1<side else [])+([a+side] if i+1<side else []):
                ways.append(((a,b),{'oneway':rng.choice(('yes','-1','no')),'oneway:foot':rng.choice(('yes','-1','no')),'maxspeed':str(rng.choice((15,30,60)))}))
    data=osm(points,ways);n=compile_network(data);g=ConnectorGuard(n)
    count=rng.choice((2,3,4));modes=[rng.choice(('walking','car')) for _ in range(count)]
    sources=tuple(make_source(n,g,interpolate(points[a-1],points[b-1],rng.random()),mode,1.4,1.,0.)
                  for mode,(a,b) in zip(modes,[rng.choice(ways)[0] for _ in range(count)]))
    assert n.walk.osm_id==n.car.osm_id and n.walk.edge_u==n.car.edge_u and n.walk.edge_v==n.car.edge_v
    for _ in range(2):
        got=_simple_free(n,sources,(None,)*count,None,None,True)
        expected=solve(n,sources,geometric=False,use_grid=False,reuse=False)
        assert (got is None)==(expected is None)
        if got:
            assert got.seconds==pytest.approx(expected.seconds,abs=1e-6)
            for route in got.routes:
                if route.steps:assert distance(route.steps[-1][2],got.point)<1e-5
                assert all(distance(a[2],b[1])<1e-5 for a,b in zip(route.steps,route.steps[1:]))
        a,b=rng.choice(ways)[0]
        sources=(make_source(n,g,interpolate(points[a-1],points[b-1],.37),modes[0],1.4,1.,0.),*sources[1:])


def test_regional_dense_fields_are_reused_only_for_unchanged_sources():
    from custom_components.meetup.solver import _simple_free_eligible
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    from custom_components.meetup.tile_grid import interpolate
    side=53;points=[xy(j*100,i*100) for i in range(side) for j in range(side)]
    ways=[((i*side+j+1,b),{'maxspeed':'36'}) for i in range(side) for j in range(side)
          for b in ([i*side+j+2] if j+1<side else [])+([i*side+j+side+1] if i+1<side else [])]
    n=compile_network(osm(points,ways));g=ConnectorGuard(n)
    sources=tuple(make_source(n,g,points[i],'car',1.,1.,0.) for i in (0,side-1,side*(side-1),side*side-1))
    assert _simple_free_eligible(n,sources,(None,)*4)
    first=solve(n,sources);assert first and first.settled_phase1>=len(n.car.osm_id)*4
    moved=(make_source(n,g,interpolate(points[0],points[1],.35),'car',1.,1.,0.),*sources[1:])
    second=solve(n,moved)
    assert second and second.settled_phase1<=len(n.car.osm_id)
    reference=solve(n,moved,use_grid=False,geometric=False,reuse=False)
    assert reference and second.seconds==pytest.approx(reference.seconds,abs=1e-6)
    # A true partial interval must fall back to directed arc-state search.
    view=TrafficCostView(n.car,{0:Observation('vector',1.,1.,1.,((.2,.7,2.,2.,2.),))})
    assert _simple_free_eligible(n,moved,(view,)*4)
    from math import inf
    closed=TrafficCostView(n.car,{0:Observation('vector',1.,1.,1.,((.2,.7,inf,inf,inf),))})
    assert not _simple_free_eligible(n,moved,(closed,)*4)


@pytest.mark.parametrize('seed',range(20))
def test_dense_finite_piecewise_traffic_and_preferred_point(seed):
    from custom_components.meetup.solver import _simple_free
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    from custom_components.meetup.uncertainty import exact_target
    from custom_components.meetup.tile_grid import interpolate
    rng=random.Random(seed+8500);points=[xy(j*100,i*100) for i in range(4) for j in range(4)]
    ways=[((i*4+j+1,b),{'maxspeed':str(rng.choice((30,60)))}) for i in range(4) for j in range(4)
          for b in ([i*4+j+2] if j<3 else [])+([i*4+j+5] if i<3 else [])]
    n=compile_network(osm(points,ways));g=ConnectorGuard(n)
    sources=tuple(make_source(n,g,interpolate(points[a-1],points[b-1],.37),mode,1.4,1.,0.)
                  for mode,(a,b) in zip(('car','car','walking'),[rng.choice(ways)[0] for _ in range(3)]))
    view=TrafficCostView(n.car,{a:Observation('vector',1.,1.,1.,((.13,.56,2.,2.,2.),(.56,.91,1.5,1.5,1.5))) for a in rng.sample(range(len(n.car.arc_edge)),8)})
    views=(view,view,None)
    expected=solve(n,sources,cost_views=views,geometric=False,use_grid=False,reuse=False)
    actual=_simple_free(n,sources,views,None,None,True)
    assert actual and expected and actual.seconds==pytest.approx(expected.seconds,abs=1e-6)
    for route in actual.routes:
        if route.steps:assert distance(route.steps[-1][2],actual.point)<1e-5
    goal=exact_target(n,g,actual.point)
    wanted=solve(n,sources,goal,cost_views=views,geometric=False,use_grid=False,reuse=False)
    held=solve(n,sources,goal,cost_views=views,max_seconds=actual.seconds+1e-4,use_potential=False)
    assert held and wanted and held.seconds==pytest.approx(wanted.seconds,abs=2e-5)
    assert held.seconds==pytest.approx(actual.seconds,abs=2e-5)
    assert solve(n,sources,goal,cost_views=views,max_seconds=max(0.,wanted.seconds-1e-3),use_potential=False) is None


@pytest.mark.parametrize('seed',range(20))
def test_dense_verified_subgraph_agrees_with_general_upper_solver(seed):
    from custom_components.meetup.solver import _simple_free
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    from custom_components.meetup.tile_grid import interpolate
    rng=random.Random(seed+9410);side=5;points=[xy(j*100,i*100) for i in range(side) for j in range(side)]
    ways=[((i*side+j+1,b),{'maxspeed':'36'}) for i in range(side) for j in range(side)
          for b in ([i*side+j+2] if j+1<side else [])+([i*side+j+side+1] if i+1<side else [])]
    n=compile_network(osm(points,ways));g=ConnectorGuard(n)
    sources=tuple(make_source(n,g,interpolate(points[a-1],points[b-1],rng.choice((0.,.37,1.))),mode,1.4,1.,0.)
                  for mode,(a,b) in zip(('car','car','walking'),[rng.choice(ways)[0] for _ in range(3)]))
    obs={a:Observation('unmonitored',1.,1.,1.) for a in range(len(n.car.arc_edge)) if rng.random()<.65}
    view=TrafficCostView(n.car,obs,'upper');views=(view,view,None)
    expected=solve(n,sources,cost_views=views,geometric=False,use_grid=False,reuse=False)
    actual=_simple_free(n,sources,views,None,None,False)
    assert (actual is None)==(expected is None)
    if actual:
        assert actual.seconds==pytest.approx(expected.seconds,abs=1e-6)
        assert all(view.complete(r.arcs) for r in actual.routes[:2])


@pytest.mark.parametrize('seed',range(30))
def test_dense_traffic_field_repairs_increases_decreases_and_root_costs(seed):
    from custom_components.meetup.solver import _simple_free
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    from custom_components.meetup.tile_grid import interpolate
    rng=random.Random(seed+11950);side=6;points=[xy(j*100,i*100) for i in range(side) for j in range(side)]
    ways=[((i*side+j+1,b),{'maxspeed':str(rng.choice((30,60)))}) for i in range(side) for j in range(side)
          for b in ([i*side+j+2] if j+1<side else [])+([i*side+j+side+1] if i+1<side else [])]
    n=compile_network(osm(points,ways));g=ConnectorGuard(n)
    sources=tuple(make_source(n,g,interpolate(points[a-1],points[b-1],.37),'car',1.4,1.,0.)
                  for a,b in (ways[0][0],ways[-1][0],rng.choice(ways)[0]))
    changes=set(n.car.arcs(sources[0].roots[0].edge))|set(rng.sample(range(len(n.car.arc_edge)),8))
    for phase in range(4):
        view=TrafficCostView(n.car,{a:Observation('vector',1.,1.,1.,((.13,.91,r,r,r),)) for a in changes
                                  if (r:=rng.choice((1.,1.5,2.,4.)))!=1.})
        cached=_simple_free(n,sources,(view,)*3,None,None,True)
        warm=n._free_fields;n._free_fields=[]
        try:
            fresh=_simple_free(n,sources,(view,)*3,None,None,True)
            scratch=n._free_fields
        finally:n._free_fields=warm
        reference=solve(n,sources,cost_views=(view,)*3,geometric=False,use_grid=False,reuse=False)
        assert cached and fresh and reference
        assert cached.seconds==pytest.approx(fresh.seconds,abs=1e-6)
        assert cached.seconds==pytest.approx(reference.seconds,abs=1e-6)
        for expected in scratch:
            # Duplicate starts may share one entry; compare by source and
            # current traffic profile, not by position in the LRU cache.
            field=next(x for x in n._free_fields if x[0]==expected[0] and x[1]==expected[1] and x[6]==expected[6])
            assert list(field[2])==pytest.approx(list(expected[2]),abs=1e-7)
        for route in cached.routes:
            if route.steps:assert distance(route.steps[-1][2],cached.point)<1e-5
            assert all(distance(a[2],b[1])<1e-5 for a,b in zip(route.steps,route.steps[1:]))
