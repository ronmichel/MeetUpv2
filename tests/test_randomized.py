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
