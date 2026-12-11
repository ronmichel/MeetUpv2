"""Checked-only routing: deterministic evidence reveals a better alternative."""
import pytest
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.solver import solve
from custom_components.meetup.traffic.matching import Evidence,Matcher,Observation,TrafficCostView
from custom_components.meetup.traffic.scheduler import evaluate
from test_core import xy,osm,src
from test_traffic import FakeClient


@pytest.mark.parametrize('budget,expected,requests',[(0,None,0),(1,30.,1),(20,14.1421356,2)])
def test_checked_detour_never_publishes_optimistic_candidate(monkeypatch,budget,expected,requests):
    a,b,c=xy(0),xy(100),xy(50,50)
    net=compile_network(osm([a,b,c],[((1,2),{'maxspeed':'36'}),((1,3,2),{'maxspeed':'36'})]))
    starts=(src(net,a,'car'),);target=prepare_target(net,ConnectorGuard(net),b,1.)
    base=solve(net,starts,target)
    assert base.seconds==pytest.approx(10.)
    direct,detour=(13,1,1),(13,2,1)
    def key(arc):return direct if net.car.edge_way[net.car.arc_edge[arc]]==100 else detour
    monkeypatch.setattr(Matcher,'tiles',lambda self,a:{key(a)})
    def observation(self,a,run):
        if run.get('vector',key(a)) is None:return Observation('unknown')
        return Observation('vector',3.,3.,3.) if key(a)==direct else Observation('unmonitored',1.,1.,1.)
    monkeypatch.setattr(Matcher,'observe',observation)
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:Evidence((a,observation(self,a,run)) for a in range(len(net.car.arc_edge))))
    client=FakeClient();previews=[]
    def publish(tr):
        assert tr.nominal and not tr.incomplete
        for arc in tr.nominal.routes[0].arcs:
            assert client.run.get('vector',key(arc)) is not None
            assert tr.nominal_views[0].complete([arc])
        previews.append(tr.nominal.seconds)
    tr=evaluate(net,starts,target,(True,),client,static=base,tolerance=0.,max_requests=budget,on_validated=publish)
    assert client.run.requests==requests
    if expected is None:
        assert tr.nominal is None and tr.candidate is not None and not previews
    else:
        assert tr.nominal.seconds==pytest.approx(expected,abs=.01)
        assert previews[0]==pytest.approx(30.)
        if budget>1:
            assert tr.reason=='local_within_tolerance'
            assert previews[-1]<previews[0]
            oracle=solve(net,starts,target,cost_views=(TrafficCostView(net.car,tr.observations,'checked'),))
            assert tr.nominal.seconds==pytest.approx(oracle.seconds)
        else:assert tr.reason=='refresh_limit'


@pytest.mark.parametrize('client_available',[False,True])
def test_missing_traffic_never_relocates_car_or_publishes_static(tmp_path,monkeypatch,client_available):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,500.)
    client=FakeClient(error='request_budget') if client_available else None
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),client)
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    monkeypatch.setattr(search,'traffic_entry_domain',lambda *args,**kw:pytest.fail('missing evidence is not a GPS blockage'))
    previews=[]
    out=engine.calculate((Position(a,'car',1.4,25.),Position(b,'stationary',1.4,0.)),(True,False),radius=10.,max_extensions=0,on_progress=previews.append)
    assert not out['route_available'] and not previews
    assert out['traffic_reason']==('request_budget' if client_available else 'no_api_key')
    assert out['search_pending']


@pytest.mark.parametrize('seed',range(8))
@pytest.mark.parametrize('modes,fixed,flags',[
    (('car','car'),False,(True,True)),
    (('taxi','walking'),False,(True,False)),
    (('car','taxi','walking'),False,(True,True,False)),
    (('car','taxi'),True,(True,True)),
    (('car','car'),True,(True,False)),
])
def test_lazy_checked_optimum_matches_full_traffic_oracle(monkeypatch,seed,modes,fixed,flags):
    import random
    rng=random.Random(seed)
    points=[xy(0),xy(100),xy(200),xy(0,100),xy(100,100),xy(200,100)]
    edges=[(1,2),(2,3),(1,4),(2,5),(3,6),(4,5),(5,6),(1,5),(2,6)]
    net=compile_network(osm(points,[(edge,{'maxspeed':'36'}) for edge in edges]))
    starts=tuple(src(net,p,mode) for p,mode in zip((points[0],points[5],points[2]),modes))
    target=prepare_target(net,ConnectorGuard(net),points[4],1.,taxi='taxi' in modes) if fixed else None
    keys={(13,i+1,1) for i in range(len(edges))}
    def key(a):return (13,net.car.edge_way[net.car.arc_edge[a]]-99,1)
    rates={k:rng.choice((1.,1.,1.5,2.,4.)) for k in sorted(keys)}
    closed=rng.choice(sorted(keys)) if seed%3==0 else None
    observations={a:Observation('closed') if key(a)==closed else Observation('vector',rates[key(a)],rates[key(a)],rates[key(a)]) for a in range(len(net.car.arc_edge))}
    full=TrafficCostView(net.car,observations,'checked')
    oracle=solve(net,starts,target,cost_views=tuple(full if f else None for f in flags),reuse=False)
    assert oracle is not None
    monkeypatch.setattr(Matcher,'tiles',lambda self,a:{key(a)})
    def observe(self,a,run):return observations[a] if run.get('vector',key(a)) is not None else Observation('unknown')
    monkeypatch.setattr(Matcher,'observe',observe)
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:Evidence((a,observe(self,a,run)) for a in observations))
    client=FakeClient();previews=[]
    def validate(tr):
        assert tr.nominal and not tr.incomplete
        for f,r in zip(flags,tr.nominal.routes):
            if f:
                assert all(client.run.get('vector',key(a)) is not None for a in r.arcs)
                assert all(a not in r.arcs for a,o in observations.items() if o.state=='closed')
        previews.append(tr.nominal.seconds)
    out=evaluate(net,starts,target,flags,client,tolerance=0.,max_requests=20,on_validated=validate)
    validate(out)
    assert out.nominal.seconds==pytest.approx(oracle.seconds,abs=1e-6)
    assert client.run.requests<=len(keys)
    # Exact repeated inputs with identical pinned evidence need no new HTTP requests.
    requests=client.run.requests
    again=evaluate(net,starts,target,flags,client,tolerance=0.,max_requests=20)
    assert again.nominal.seconds==pytest.approx(oracle.seconds,abs=1e-6)
    assert client.run.requests==requests
