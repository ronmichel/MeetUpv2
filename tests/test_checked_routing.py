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
        # Prefer acquiring missing evidence on the optimistic detour;
        # a checked-only solve is needed when acquisition is exhausted.
        assert previews[0]==pytest.approx(expected,abs=.01)
        if budget>1:
            assert tr.reason=='local_within_tolerance'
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


def test_transfer_overlay_reuses_only_identical_split_topology():
    from custom_components.meetup.solver import make_overlay
    a,b=xy(0),xy(100)
    net=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    starts=(src(net,a,'taxi'),src(net,b,'walking'))
    def view(left,rate):
        return TrafficCostView(net.car,{0:Observation('vector',1.,1.,1.,((left,.8,rate,rate,rate),))},'checked')
    one=make_overlay(net,starts,None,(view(.2,2.),None))
    assert make_overlay(net,starts,None,(view(.2,3.),None)) is one
    two=make_overlay(net,starts,None,(view(.3,3.),None))
    assert two is not one
    moved=(src(net,xy(40),'taxi'),starts[1])
    assert make_overlay(net,moved,None,(view(.3,3.),None)) is not two


def test_checked_view_reuse_respects_coverage_mask(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    net=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    starts=(src(net,a,'car'),);target=prepare_target(net,ConnectorGuard(net),b,1.)
    base=solve(net,starts,target)
    covered=bytes([1])*len(net.car.arc_edge)
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:Evidence(covered=covered))
    created=[]
    def count(*args,**kwargs):
        created.append(args[2])
        return TrafficCostView(*args,**kwargs)
    monkeypatch.setattr(scheduler,'TrafficCostView',count)
    client=FakeClient()
    def run():
        return evaluate(net,starts,target,(True,),client,static=base,tolerance=0.,max_requests=0,cache_only=True)
    first=run()
    assert first.nominal is not None
    assert first.reason=='local_within_tolerance'
    assert created.count('checked')==1 and 'lower' not in created
    second=run()
    assert second.nominal.seconds==pytest.approx(first.nominal.seconds)
    assert created.count('checked')==1
    # Same sparse observation dictionary, different checked arc coverage.
    covered=bytes(len(net.car.arc_edge))
    third=run()
    assert created.count('checked')==2
    assert third.nominal is None and third.candidate is not None


@pytest.mark.parametrize('modes',[('car','car'),('walking','taxi'),('taxi','taxi')])
@pytest.mark.parametrize('rate',[2.,float('inf')])
def test_unchanged_continuous_optimum_needs_no_second_solve(monkeypatch,modes,rate):
    from custom_components.meetup.traffic import scheduler
    a,b,c,d=xy(0),xy(100),xy(200),xy(100,300)
    net=compile_network(osm([a,b,c,d],[((1,2,3),{'maxspeed':'36'}),((2,4),{'maxspeed':'36'})]))
    starts=tuple(src(net,p,mode) for p,mode in zip((a,c),modes))
    flags=tuple(mode!='walking' for mode in modes)
    base=solve(net,starts)
    rows=Evidence((arc,Observation('vector',1.,1.,1.,((.2,.7,rate,rate,rate),))
                       if net.car.edge_way[net.car.arc_edge[arc]]==101 else Observation('unmonitored',1.,1.,1.))
                  for arc in range(len(net.car.arc_edge)))
    view=TrafficCostView(net.car,rows,'checked')
    oracle=solve(net,starts,cost_views=tuple(view if f else None for f in flags),reuse=False)
    assert oracle.seconds==pytest.approx(base.seconds,abs=1e-7)
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:rows.copy())
    monkeypatch.setattr(scheduler,'solve',lambda *a,**kw:pytest.fail('unchanged continuous optimum solved again'))
    out=evaluate(net,starts,None,flags,FakeClient(),static=base,tolerance=0.,max_requests=0)
    assert out.reason=='local_within_tolerance'
    assert out.nominal.seconds==pytest.approx(oracle.seconds,abs=1e-7)
    assert all(not f or out.nominal_views[i].complete(r.arcs) for i,(f,r) in enumerate(zip(flags,out.nominal.routes)))


@pytest.mark.parametrize('modes',[('car','car'),('walking','car'),('car','car','car')])
def test_gps_perturbations_have_checked_source_edges(tmp_path,monkeypatch,modes):
    """The city benchmark's exact GPS positions, traffic tiles and grid."""
    import time
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import point_tile
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from custom_components.meetup.traffic.mvt import Feature
    side=41
    points=[xy(j*125,i*125) for i in range(side) for j in range(side)]
    ways=[((i*side+j+1,b),{'maxspeed':str(50 if (i+j)%7==0 else 30)})
          for i in range(side) for j in range(side)
          for b in ([i*side+j+2] if j+1<side else [])+([i*side+j+side+1] if i+1<side else [])]
    raw=osm(points,ways);tiles={};features={}
    for way in raw[len(points):]:
        a,b=way['nodes'];y,x=point_tile(points[a-1]);v,u=point_tile(points[b-1])
        for iy in range(min(y,v),max(y,v)+1):
            for ix in range(min(x,u),max(x,u)+1):
                bucket=tiles.setdefault((iy,ix),{})
                for item in (raw[a-1],raw[b-1],way):bucket[item['type'],item['id']]=item
        if a%97==0:
            p,q=points[a-1],points[b-1]
            for iy,ix in {(y,x),(v,u)}:
                features.setdefault((13,ix,iy),[]).extend((Feature((p,q),'residential',.5,15.,False),Feature((q,p),'residential',.5,15.,False)))
    client=FakeClient()
    def fetch(run,kind,k,**kwargs):
        if (kind,k) not in run.snapshot:
            run.requests+=1;run.snapshot[kind,k]=tuple(features.get(k,()))
        return run.snapshot[kind,k]
    client.fetch=fetch
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),client)
    engine.records={k:TileRecord(k,tuple(v.values()),time.time(),'test') for k,v in tiles.items()}
    coords=[points[i*side+j] for i,j in ((8,8),(8,32),(32,32))]
    if len(modes)==2:coords=[coords[0],coords[2]]
    # Avoid conflating a correctness test with CI machine timing variance.
    original=search.estimate
    monkeypatch.setattr(search,'estimate',lambda *a,**kw:original(*a,**kw,time_budget=5.))
    out=engine.calculate(tuple(Position(p,m,1.4,12.) for p,m in zip(coords,modes)),
                         tuple(m=='car' for m in modes),radius=100.,max_area=600.,max_extensions=0)
    assert out['route_available'] and not out['traffic_data_incomplete']
    assert out['uncertainty_status']=='estimated',out
    assert out['optimal_time_uncertainty_seconds'] is not None
    assert out['uncertainty_scenarios']>=33


@pytest.mark.parametrize('point',[100.,170.])
def test_fixed_car_reuses_unchanged_physical_parking(monkeypatch,point):
    from custom_components.meetup.traffic import scheduler
    a,b,c,d=xy(0),xy(100),xy(200),xy(100,300)
    net=compile_network(osm([a,b,c,d],[((1,2,3),{'maxspeed':'36'}),((2,4),{'maxspeed':'36'})]))
    starts=(src(net,a,'car'),)
    target=prepare_target(net,ConnectorGuard(net),xy(point),1.)
    base=solve(net,starts,target)
    rows=Evidence((arc,Observation('vector',1.,1.,1.,((.2,.7,2.,2.,2.),))
                   if net.car.edge_way[net.car.arc_edge[arc]]==101 else Observation('unmonitored',1.,1.,1.))
                  for arc in range(len(net.car.arc_edge)))
    view=TrafficCostView(net.car,rows,'checked')
    oracle=solve(net,starts,target,cost_views=(view,),reuse=False)
    assert oracle.seconds==pytest.approx(base.seconds,abs=1e-7)
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:rows.copy())
    monkeypatch.setattr(scheduler,'solve',lambda *a,**kw:pytest.fail('unchanged fixed Car optimum solved again'))
    out=evaluate(net,starts,target,(True,),FakeClient(),static=base,tolerance=0.,max_requests=0)
    assert out.reason=='local_within_tolerance'
    assert out.nominal.seconds==pytest.approx(oracle.seconds,abs=1e-7)
    assert out.nominal.parkings==oracle.parkings
    assert out.nominal.parked_nodes==oracle.parked_nodes


def test_checked_route_not_limited_to_twenty_requests(monkeypatch):
    points=[xy(100*i) for i in range(26)]
    net=compile_network(osm(points,[((i,i+1),{'maxspeed':'36'}) for i in range(1,len(points))]))
    starts=(src(net,points[0],'car'),)
    target=prepare_target(net,ConnectorGuard(net),points[-1],1.)
    def key(a):return (13,net.car.edge_way[net.car.arc_edge[a]],1)
    monkeypatch.setattr(Matcher,'tiles',lambda self,a:{key(a)})
    def observe(self,a,run):
        return Observation('unmonitored',1.,1.,1.) if run.get('vector',key(a)) is not None else Observation('unknown')
    monkeypatch.setattr(Matcher,'observe',observe)
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:Evidence((a,observe(self,a,run)) for a in range(len(net.car.arc_edge))))
    client=FakeClient()
    out=evaluate(net,starts,target,(True,),client,tolerance=0.)
    assert out.reason=='local_within_tolerance'
    assert out.nominal.seconds==pytest.approx(250.,abs=1e-5)
    assert client.run.requests==25
    assert out.nominal_views[0].complete(out.nominal.routes[0].arcs)


def test_simulated_traffic_independent_of_loaded_osm(monkeypatch):
    from types import SimpleNamespace
    from scripts.simulated_traffic import SimulatedTraffic
    from custom_components.meetup.overpass import FetchDeferred
    from custom_components.meetup.tile_grid import point_tile
    a,b=xy(0),xy(100);y,x=point_tile(a)
    k=(y,x);key=(13,x,y)
    row=SimpleNamespace(elements=osm([a,b],[((1,2),{})]))
    reads=[]
    def get_many(keys,**kwargs):
        reads.extend(keys)
        return tuple((q,row if q==k else None,None) for q in keys)
    engine=SimpleNamespace(records={},provider=SimpleNamespace(get_many=get_many))
    client=SimulatedTraffic(engine,1);run=client.begin()
    client.fetch(run,'vector',key)
    assert reads==[k] and not engine.records and run.requests==1
    assert run.get('vector',key) is not None
    with pytest.raises(FetchDeferred,match='no_tile_progress'):
        client.fetch(run,'vector',(13,x+1,y))
    assert run.requests==1


def test_initial_optimistic_witness_avoids_free_flow_and_duplicate_solve(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b,c=xy(0),xy(100),xy(200)
    net=compile_network(osm([a,b,c],[((1,2,3),{'maxspeed':'36'})]))
    starts=(src(net,a,'taxi'),src(net,c,'walking'))
    flags=(True,False)
    rows=Evidence((arc,Observation('vector',2.,2.,2.)) for arc in range(len(net.car.arc_edge)))
    views=(TrafficCostView(net.car,rows,'optimistic'),None)
    candidate=solve(net,starts,cost_views=views)
    oracle=solve(net,starts,cost_views=(TrafficCostView(net.car,rows,'checked'),None),reuse=False)
    assert candidate.seconds==pytest.approx(oracle.seconds,abs=1e-7)
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:rows.copy())
    monkeypatch.setattr(scheduler,'solve',lambda *a,**kw:pytest.fail('initial optimistic witness solved again'))
    out=evaluate(net,starts,None,flags,FakeClient(),initial_optimistic=(candidate,views),tolerance=0.,max_requests=0)
    assert out.reason=='local_within_tolerance'
    assert out.nominal.seconds==pytest.approx(oracle.seconds,abs=1e-7)
    assert out.nominal_views[0].complete(out.nominal.routes[0].arcs)


def test_local_fixed_car_benchmark_witness(monkeypatch):
    """Exact local paired fixture: no duplicate park cut, no redundant solve."""
    from pathlib import Path
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'scripts'))
    import cleanup_ablation as fixtures
    from unittest.mock import patch
    data=fixtures.synthetic_fixture('local','fixed',2)
    data['position_phases']=dict(cold=data['starts'],unchanged=data['starts'],moved=data['moved'],restored=data['starts'])
    with patch.object(fixtures.bench,'cases',lambda *a,**kw:iter(((('car','stationary'),True),))):
        rows=fixtures.bench.modern(data,2)
    assert len(rows)==4 and all(r.get('certified') for r in rows),rows
    assert all(not r.get('solver_work',{}).get('traffic_routing') for r in rows),rows


def test_exact_feature_endpoint_overlap():
    from custom_components.meetup.traffic.matching import _overlap
    from custom_components.meetup.tile_grid import interpolate
    a,b=xy(10,20),xy(135,145)
    assert _overlap(a,b,a,b)==(0.,1.)
    assert _overlap(a,b,b,xy(260,270)) is None
    # True partial intervals are not rounded to endpoints.
    q=interpolate(a,b,.99)
    l,r=_overlap(a,b,a,q)
    assert l==0. and 0.98<r<1.


def test_failed_traffic_entry_defers_to_expandable_map(monkeypatch):
    from dataclasses import replace
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from math import inf
    points=[xy(0),xy(100),xy(0,20),xy(100,20)]
    net=compile_network(osm(points,[((1,2),{}),((3,4),{})]))
    original=(src(net,points[0],'car'),src(net,points[1],'car'))
    alternative=(replace(original[0],roots=src(net,points[2],'car').roots),original[1])
    engine=search.SearchEngine(None,None)
    engine.network=net
    monkeypatch.setattr(engine,'_isolated_walk',lambda *a,**kw:None)
    attempted=[]
    def advance(ss,tt,stage,*args,**kw):
        assert stage=='entry'
        assert not attempted,'repeated local correction before map expansion'
        return alternative,tt
    def query(ss,tt,views):
        attempted.append(ss)
        return None,views,None
    monkeypatch.setattr(engine,'_advance_slots',advance)
    views=(None,None)
    row,_=engine._route_model(original,None,Coverage(frozenset(point_tile(p) for p in points)),
                              None,10.,after_failure=True,deadline=inf,query=query,entries={0:object()},
                              cost_views=views,can_expand=True,loaded=True)
    assert row==(original,None,None)
    assert attempted==[alternative]


def test_recovery_with_pinned_traffic_does_not_resolve_free_flow(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    from custom_components.meetup.traffic.scheduler import TrafficSession
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2,3),{'maxspeed':'36'})]))
    starts=tuple(src(net,p,'car') for p in (points[0],points[-1]))
    rows=Evidence((a,Observation('vector',2.,2.,2.)) for a in range(len(net.car.arc_edge)))
    client=FakeClient();session=TrafficSession(client.begin())
    client.fetch(session.run,'vector',(13,1,1))
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:rows.copy())
    actual=scheduler.solve;calls=[]
    def counted(*a,**kw):
        assert all(v is not None for v in kw['cost_views'])
        calls.append(kw['cost_views'][0].kind)
        return actual(*a,**kw)
    monkeypatch.setattr(scheduler,'solve',counted)
    out=evaluate(net,starts,None,(True,True),client,session=session,tolerance=0.)
    assert out.nominal is not None and not out.incomplete
    assert out.reason=='local_within_tolerance'
    assert calls==['optimistic']


@pytest.mark.parametrize('kind',['optimistic','checked','lower','upper','nominal'])
def test_scoped_cost_model_is_exact_restriction_of_dense_model(kind):
    points=[xy(0),xy(100),xy(200),xy(300)]
    net=compile_network(osm(points,[((1,2,3,4),{'maxspeed':'36'})]))
    count=len(net.car.arc_edge)
    rows=Evidence({0:Observation('vector',1.,2.,3.,((.2,.7,1.,2.,4.),)),
                   1:Observation('closed',float('inf'),float('inf'),float('inf'))},
                  bytes([0,0,1]+[0]*(count-3)))
    dense=TrafficCostView(net.car,rows,kind)
    subset=TrafficCostView(net.car,rows,kind,arcs={0,1,2,3})
    for a in subset.costs:
        for l,r in ((0.,1.),(.1,.5),(.7,.9)):
            assert subset.cost(a,l,r)==dense.cost(a,l,r)
        assert subset.complete((a,))==dense.complete((a,))


def test_loaded_domain_reverse_proof_not_limited_by_forward_probe():
    from custom_components.meetup.solver import make_overlay
    points=[xy(40*i) for i in range(70)]
    # One physical component, two directed branches leaving a junction.
    ways=[(tuple(range(35,0,-1)),{'oneway':'yes'}),
          (tuple(range(35,71)),{'oneway':'yes'})]
    net=compile_network(osm(points,ways))
    sources=(src(net,points[0],'car'),src(net,points[36],'car'))
    overlay=make_overlay(net,sources,None,())
    assert solve(net,sources) is None
    island=overlay.isolated(sources,(None,None),None,limit=16)
    assert island is not None and island[0]==0


def test_static_optimum_reused_as_lower_when_interval_lower_is_free_flow(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    net=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    starts=(src(net,a,'car'),);target=prepare_target(net,ConnectorGuard(net),b,1.)
    static=solve(net,starts,target)
    rows=Evidence((a,Observation('ambiguous',1.,2.,float('inf'),coverage_checked=True))
                  for a in range(len(net.car.arc_edge)))
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:rows.copy())
    actual=scheduler.solve;calls=[]
    def counted(*a,**kw):
        calls.append(kw['cost_views'][0].kind)
        return actual(*a,**kw)
    monkeypatch.setattr(scheduler,'solve',counted)
    out=evaluate(net,starts,target,(True,),FakeClient(),static=static,tolerance=.01)
    assert out.nominal.seconds==pytest.approx(20.)
    assert calls==['optimistic']
    assert out.reason=='optimality_unproven'


def test_completed_model_cache_keeps_failure_and_success_and_never_cancellation():
    from custom_components.meetup.solver import model_memo
    from types import SimpleNamespace
    graph=SimpleNamespace();calls=[]
    def compute(value):
        calls.append(value);return value
    assert model_memo(graph,'_test_models','unreachable',lambda:compute(None)) is None
    assert model_memo(graph,'_test_models','reachable',lambda:compute(42))==42
    assert model_memo(graph,'_test_models','unreachable',lambda:pytest.fail('repeated exhausted model')) is None
    assert model_memo(graph,'_test_models','reachable',lambda:pytest.fail('repeated successful model'))==42
    def cancelled():raise InterruptedError
    with pytest.raises(InterruptedError):model_memo(graph,'_test_models','interrupted',cancelled)
    assert model_memo(graph,'_test_models','interrupted',lambda:compute(7))==7
    assert model_memo(SimpleNamespace(),'_test_models','unreachable',lambda:compute(8))==8
    assert calls==[None,42,7,8]


def test_connection_hypotheses_keep_completed_failure_diagnostics(monkeypatch):
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from custom_components.meetup.bounds import OpenIndex
    points=[xy(0),xy(100),xy(0,30),xy(100,30)]
    net=compile_network(osm(points,[((1,2),{}),((3,4),{})]))
    engine=search.SearchEngine(None,None);engine.network=net;engine.open_index=OpenIndex((),())
    cov=Coverage(frozenset(point_tile(p) for p in points))
    disconnected=(src(net,points[0],'car'),src(net,points[3],'car'))
    connected=(src(net,points[0],'car'),src(net,points[1],'car'))
    original=search.solve;calls=[]
    def counted(*a,**kw):
        calls.append(a[1]);return original(*a,**kw)
    monkeypatch.setattr(search,'solve',counted)
    args=(None,cov,None,0.,None,None)
    failure,diagnosis=engine._solve_connection(disconnected,*args)
    assert failure is None
    original_diagnosis={i:set(a) for i,a in diagnosis.items()}
    for a in diagnosis.values():a.clear()
    result,_=engine._solve_connection(connected,*args)
    assert result is not None
    assert engine._solve_connection(disconnected,*args)==(None,original_diagnosis)
    assert engine._solve_connection(connected,*args)[0] is result
    assert calls==[disconnected,connected]
    # Changes in the graph generation or cost/tolerance inputs invalidate the model.
    assert engine._solve_connection(connected,None,cov,None,1.,None,None)[0] is not None
    assert len(calls)==3
    engine.network=compile_network(osm(points,[((1,2,4,3),{})]))
    assert len(calls)==3
    starts=(src(engine.network,points[0],'car'),src(engine.network,points[3],'car'))
    assert engine._solve_connection(starts,*args)[0] is not None
    assert len(calls)==4


def test_reachability_diagnosis_reused_after_other_hypothesis(monkeypatch):
    from custom_components.meetup import search
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.tile_grid import Coverage,point_tile
    points=[xy(0),xy(100),xy(0,30),xy(100,30)]
    net=compile_network(osm(points,[((1,2),{}),((3,4),{})]))
    engine=search.SearchEngine(None,None);engine.network=net;engine.open_index=OpenIndex((),())
    cov=Coverage(frozenset(point_tile(p) for p in points))
    ss=(src(net,points[0],'car'),src(net,points[3],'car'))
    tt=(src(net,points[0],'car'),src(net,points[1],'car'))
    actual=engine._isolated_walk;calls=[]
    def counted(*a,**kw):calls.append(a[0]);return actual(*a,**kw)
    monkeypatch.setattr(engine,'_isolated_walk',counted)
    assert engine._connection_domain(ss,None,cov,None,10.) is not None
    assert engine._connection_domain(tt,None,cov,None,10.) is None
    assert engine._connection_domain(ss,None,cov,None,10.) is not None
    assert engine._connection_domain(tt,None,cov,None,10.) is None
    assert calls==[ss,tt]


def test_checked_witness_is_saved_before_entry_optimization(monkeypatch):
    from types import SimpleNamespace
    from custom_components.meetup import search
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2,3),{'maxspeed':'36'})]))
    starts=(src(net,points[0],'car'),)
    target=prepare_target(net,ConnectorGuard(net),points[-1],1.)
    base=solve(net,starts,target)
    engine=search.SearchEngine(None,None,FakeClient());engine.network=net;engine.key='graph'
    from custom_components.meetup.proximity import Position
    positions=(Position(points[0],'car',1.,5.),Position(points[-1],'stationary',1.,0.))
    run=search._SearchRun(engine,positions,(True,False),(0,),1,(),10.,500.,500.,600.,10.,False,None,0,40.,False,None)
    run.sources,run.target=starts,target
    run.session=SimpleNamespace(run=engine.client.begin())
    run.enabled=(True,);run.failed_traffic=None;run.blocked=True
    saved=[]
    monkeypatch.setattr(run,'checkpoint',lambda tr,ss,tt,rr:saved.append((tr,ss,tt,rr)))
    monkeypatch.setattr(search,'_distant_car_walk',lambda *a,**kw:True)
    result=SimpleNamespace(nominal=base,candidate=base,nominal_views=(None,),optimistic_views=(),incomplete=False,island=None)
    def evaluate_model(ss,tt,baseline,prove,callback):
        callback(result)
        return result
    monkeypatch.setattr(run,'_evaluate_traffic',evaluate_model)
    run._traffic_model(base,True,())
    assert not saved and not run.connected
    witness=next(iter(run.routes.values()))
    assert witness.result==base and witness.degraded
    assert run.result==base


def test_sealed_entry_domain_excluded_before_next_attachment(monkeypatch):
    from dataclasses import replace
    from types import SimpleNamespace
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import Coverage,point_tile
    points=[xy(0),xy(100),xy(0,20),xy(100,20)]
    net=compile_network(osm(points,[((1,2),{}),((3,4),{})]))
    original=(src(net,points[0],'car'),src(net,points[1],'car'))
    alternative=(replace(original[0],roots=src(net,points[2],'car').roots),original[1])
    engine=search.SearchEngine(None,None);engine.network=net;engine.open_index=None
    edge=original[0].roots[0].edge
    island=(0,{('car',v) for v in net.car.endpoints(edge)},True)
    monkeypatch.setattr(engine,'_isolated_walk',lambda *a,**kw:None)
    monkeypatch.setattr(search,'make_overlay',lambda *a,**kw:SimpleNamespace(isolated=lambda *a,**kw:island))
    def advance(ss,tt,stage,coverage,cancel,radius,failed,pocket,tried,**kw):
        assert stage=='entry'
        assert edge in tried[0]
        return alternative,tt
    monkeypatch.setattr(engine,'_advance_slots',advance)
    witness=object()
    views=(None,None)
    row,_=engine._route_model(original,None,Coverage(frozenset(point_tile(p) for p in points)),
                              None,10.,after_failure=True,query=lambda ss,tt,views:(witness,views,None),
                              entries={0:object()},cost_views=views,loaded=True)
    assert row==(alternative,None,witness)
