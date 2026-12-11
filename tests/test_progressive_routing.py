from types import SimpleNamespace
from custom_components.meetup.search import _witness_rank
from custom_components.meetup.flightlog import error_code
from urllib.error import URLError
from http.client import IncompleteRead


def test_witness_rank_uses_nominal_time_and_valid_snap():
    assert _witness_rank(SimpleNamespace(seconds=674))<_witness_rank(SimpleNamespace(seconds=843))
    assert _witness_rank(None)>_witness_rank(SimpleNamespace(seconds=843))
    uncertain=(SimpleNamespace(position_assumption_uncertain=True),)
    assert _witness_rank(SimpleNamespace(seconds=843))<_witness_rank(SimpleNamespace(seconds=600),uncertain)


def test_network_error_codes_do_not_leak_details():
    assert error_code(URLError('https://secret.example/token'))=='URLError'
    assert error_code(IncompleteRead(b'secret'))=='IncompleteRead'


def test_first_estimate_precedes_map_proof(tmp_path,monkeypatch):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90,100.)
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test'))
    engine=search.SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    previews=[];original=search.proof
    def proof(*args,**kwargs):
        assert previews and previews[0]['route_available'] and previews[0]['status']=='estimate'
        assert previews[0]['search_pending'] and not previews[0]['within_tolerance']
        return original(*args,**kwargs)
    monkeypatch.setattr(search,'proof',proof)
    result=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),
                            radius=5.,cache_only=True,on_progress=previews.append)
    assert previews and result['route_available'] and result['within_tolerance']


def test_matcher_append_keeps_only_unaffected_feature_domains():
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.traffic.matching import Matcher
    from custom_components.meetup.traffic.mvt import Feature
    from test_traffic import FakeRun
    from test_core import xy,osm
    points=[xy(0),xy(100),xy(50000),xy(50100),xy(0,5),xy(100,5)]
    raw=osm(points,[((1,2),{}),((3,4),{}),((5,6),{})])
    n=compile_network(raw[:6]+[raw[6],raw[7]])
    matcher=Matcher(n);run=FakeRun()
    near=next(iter(matcher.tiles(next(iter(n.car.arcs(0))))));far=next(iter(matcher.tiles(next(iter(n.car.arcs(1))))))
    assert near!=far
    near_features=(Feature(tuple(points[:2]),'residential',.5,None,False),)
    far_features=(Feature(tuple(points[2:4]),'residential',.5,None,False),)
    before_near=matcher._index(near,near_features,run)
    before_far=matcher._index(far,far_features,run)
    grown=compile_network([raw[8]],n);after=matcher.for_append(grown)
    assert near not in after.indices
    assert after.indices[far] is before_far
    assert after._index(near,near_features,run) is not before_near
    assert after.size==sum(entry[2] for entry in after.indices.values())


import pytest


@pytest.mark.parametrize('kind',['free','fixed','mixed'])
def test_reverse_recovery_does_not_move_reachable_car(kind):
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.connector import ConnectorGuard
    from custom_components.meetup.zone_approach import prepare_target
    from custom_components.meetup.traffic.matching import TrafficCostView
    from custom_components.meetup.search import SearchEngine
    from test_core import xy,osm,src
    points=[xy(0),xy(1000),xy(2000,2000),xy(2100,2000)]
    n=compile_network(osm(points,[((1,2),{}),((3,4),{})]))
    engine=SearchEngine(None,None);engine.network=n
    healthy=src(n,xy(100),'car');isolated=src(n,xy(2050,2000),'car')
    sources=(healthy,isolated)+( (src(n,xy(700),'walking'),) if kind=='mixed' else () )
    view=TrafficCostView(n.car)
    views=(view,view)+( (None,) if kind=='mixed' else () )
    target=prepare_target(n,ConnectorGuard(n),xy(900),10.) if kind=='fixed' else None
    changed,_=engine._advance_slots(sources,target,'last',None,None,100.,{},None,[set() for _ in sources],cost_views=views,seed_point=xy(500))
    assert changed[0] is healthy
    assert len(changed[1].roots)==1 and changed[1].roots!=isolated.roots
    assert changed[1].roots[0].seconds==0.
    assert changed[1].position_assumption_uncertain
    if kind=='mixed':assert changed[2] is sources[2]


def test_traffic_checkpoint_follows_first_fetch():
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.connector import ConnectorGuard
    from custom_components.meetup.zone_approach import prepare_target
    from custom_components.meetup.solver import solve
    from custom_components.meetup.traffic.scheduler import evaluate
    from test_traffic import FakeClient
    from test_core import xy,osm,src
    n=compile_network(osm([xy(0),xy(100)],[((1,2),{})]))
    sources=(src(n,xy(0),'car'),);target=prepare_target(n,ConnectorGuard(n),xy(100),1.)
    static=solve(n,sources,target);previews=[]
    class Client(FakeClient):
        def fetch(self,*args,**kwargs):
            assert not previews  # no unobserved static-route checkpoint before HTTP
            return super().fetch(*args,**kwargs)
    result=evaluate(n,sources,target,(True,),Client(),static=static,on_validated=previews.append)
    assert previews and result.nominal and not result.incomplete


def test_large_disconnected_components_skip_weighted_solver():
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from test_core import xy,osm,src
    points=[xy(i) for i in range(2100)]+[xy(i,1000) for i in range(2100)]
    n=compile_network(osm(points,[(tuple(range(1,2101)),{}),(tuple(range(2101,4201)),{})]))
    engine=SearchEngine(None,None);engine.network=n
    coverage=Coverage(frozenset(point_tile(p) for p in points))
    engine.open_index=OpenIndex.build(n,coverage)
    sources=(src(n,points[0],'taxi'),src(n,points[-1],'taxi'))
    island=engine._isolated_walk(sources,None,coverage,None,100.)
    assert island is not None and (len(island[1])>2048 if island[2] else not island[1])
    cached=n._meetup_components
    assert engine._isolated_walk(sources,None,coverage,None,100.) is not None
    assert n._meetup_components is cached


def test_fixed_target_can_join_independent_components():
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from custom_components.meetup.zone_approach import Target
    from test_core import xy,osm,src
    points=[xy(0),xy(100),xy(0,100),xy(100,100)]
    n=compile_network(osm(points,[((1,2),{}),((3,4),{})]))
    engine=SearchEngine(None,None);engine.network=n
    coverage=Coverage(frozenset(point_tile(p) for p in points))
    engine.open_index=OpenIndex.build(n,coverage)
    sources=(src(n,points[0],'taxi'),src(n,points[2],'taxi'))
    target=Target(xy(100,50),100.,(src(n,points[1],'walking').roots[0],),(),
                  taxi_walk=(src(n,points[3],'walking').roots[0],))
    assert engine._isolated_walk(sources,target,coverage,None,100.) is None


@pytest.mark.parametrize('repriced,complete,new_complete,expected',[
    (60.,True,True,60.),(80.,True,True,70.),(None,True,True,70.),
    (60.,False,True,70.),(60.,True,False,60.),(60.,False,False,None),
])
def test_checkpoint_reprices_old_witness_before_replacement(tmp_path,monkeypatch,repriced,complete,new_complete,expected):
    import time
    from dataclasses import replace
    from custom_components.meetup import search
    from custom_components.meetup.traffic.scheduler import TrafficResult
    from custom_components.meetup.traffic.matching import TrafficCostView
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_traffic import FakeClient
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),FakeClient())
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    def eta(result,seconds):
        return replace(result,routes=(replace(result.routes[0],seconds=seconds),))
    def evaluate(network,sources,target,flags,client,*,static,session,on_validated,**kw):
        view=TrafficCostView(network.car)
        old=TrafficResult(eta(static,60.),None,None,{},(view,),not complete,'optimality_unproven',0)
        on_validated(old)
        on_validated(old)  # same nominal in a new checkpoint wrapper
        session.run.snapshot['vector',(13,0,0)]=()
        session.on_evidence()
        assert repricings==([60.] if complete else [])  # unchecked witnesses are never retained
        assert all(p['route_available'] for p in previews)  # no transient unavailable publication
        new=replace(old,nominal=eta(static,70.),incomplete=not new_complete)
        on_validated(new)
        raise search._SearchTimeout()
    repricings=[]
    def revalidate(network,sources,target,flags,traffic,session,client,snapshot,cancel=None):
        repricings.append(traffic.nominal.seconds)
        return None if repriced is None else replace(traffic,nominal=eta(traffic.nominal,repriced))
    monkeypatch.setattr(search,'evaluate',evaluate);monkeypatch.setattr(search,'revalidate_witness',revalidate)
    previews=[]
    out=engine.calculate((Position(a,'car',1.4,0.),Position(b,'stationary',1.4,0.)),(True,False),radius=10.,max_extensions=0,traffic_cache_only=True,on_progress=previews.append)
    if expected is None:
        assert not previews and not out['route_available']
    else:
        assert previews[0]['route_available']
        assert out['route_available'] and out['travel_seconds']==pytest.approx(expected)
        assert not out['within_tolerance']


def test_proof_without_traffic_lower_keeps_geographic_frontier(monkeypatch):
    from custom_components.meetup import bounds
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.solver import solve
    from custom_components.meetup.tile_grid import Coverage,point_tile,tile_bbox,destination
    from test_core import xy,osm,src
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,100.)
    network=compile_network(osm([a,b],[((1,2),{})]))
    sources=(src(network,a,'walking'),src(network,b,'walking'))
    coverage=Coverage(frozenset((key,)));index=bounds.OpenIndex.build(network,coverage)
    result=solve(network,sources)
    reference=bounds.proof(network,index,sources,None,result,coverage,(10.,10.),0.)
    data=bounds.proof(network,index,sources,None,result,coverage,(10.,10.),0.,continuous=False)
    assert data['snap_covered'] and data['frontier_scores'] and data['graph_outside_complete']
    assert data['outside_lower_seconds']==reference['outside_lower_seconds']
    assert data['continuous_loaded_lower_seconds'] is None


def test_component_rejection_matches_solver_on_random_mixed_graphs():
    import random
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.connector import ConnectorGuard
    from custom_components.meetup.zone_approach import prepare_target
    from custom_components.meetup.solver import solve
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from test_core import xy,osm,src
    rng=random.Random(901)
    rejected=valid=0
    for _ in range(32):
        points=[xy(0),xy(100),xy(200),xy(0,200),xy(100,200),xy(200,200)]
        ways=[((1,2,3),{'oneway':rng.choice(('yes','no'))}),((4,5,6),{'oneway':rng.choice(('yes','no'))})]
        if rng.randrange(2):ways.append(((2,5),{'highway':rng.choice(('footway','residential'))}))
        n=compile_network(osm(points,ways));engine=SearchEngine(None,None);engine.network=n
        coverage=Coverage(frozenset(point_tile(p) for p in points));engine.open_index=OpenIndex.build(n,coverage)
        modes=tuple(rng.choice(('walking','car','taxi')) for _ in range(rng.randrange(2,5)))
        sources=tuple(src(n,rng.choice(points),mode) for mode in modes)
        for target in (None,prepare_target(n,ConnectorGuard(n),rng.choice(points),10.,taxi='taxi' in modes)):
            island=engine._isolated_walk(sources,target,coverage,None,10.)
            result=solve(n,sources,target)
            rejected+=island is not None
            valid+=result is not None
            assert island is None or result is None,(modes,target,island[0] if island else None)
    assert rejected and valid


def test_static_success_reused_across_recovery_flags(monkeypatch):
    from custom_components.meetup import search
    from custom_components.meetup.proximity import Position
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.connector import ConnectorGuard
    from custom_components.meetup.bounds import OpenIndex
    from test_core import xy,osm
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{})]));engine=search.SearchEngine(None,None)
    engine.network=n;engine.guard=ConnectorGuard(n);engine.near_groups=(None,None)
    coverage=Coverage(frozenset(point_tile(p) for p in (a,b)));engine.open_index=OpenIndex.build(n,coverage)
    positions=(Position(a,'walking',1.4,5.),Position(b,'walking',1.4,5.))
    args=(positions,(0,1),None,10.,500.,500.,coverage,None)
    first=engine._route_positions(*args,can_expand=True)
    assert first[2] is not None
    def forbidden(*args,**kwargs):raise AssertionError('identical prepared sources must reuse static solve')
    monkeypatch.setattr(search,'solve',forbidden)
    second=engine._route_positions(*args,previous=tuple(s.roots[0].point for s in first[0]),can_expand=False)
    assert second[2] is first[2]


@pytest.mark.parametrize('expires_before_hold',[True,False])
def test_hysteresis_respects_optimization_deadline(tmp_path,monkeypatch,expires_before_hold):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,100.)
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test'))
    engine=search.SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    clock=[100.];monkeypatch.setattr(search,'monotonic',lambda:clock[0])
    original=search.proof;calls=[]
    def proof(*args,**kwargs):
        data=original(*args,**kwargs)
        if expires_before_hold:clock[0]=146.
        return data
    def hold(*args):
        calls.append(True)
        clock[0]=146.
        args[-1]()
        raise AssertionError('optional hysteresis must be cancelled')
    monkeypatch.setattr(search,'proof',proof);monkeypatch.setattr(engine,'_hold_previous_point',hold)
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),radius=5.,max_extensions=0)
    assert out['route_available'] and not out['held_previous_point']
    assert bool(calls)!=expires_before_hold


@pytest.mark.parametrize('fixed',[False,True])
def test_isolation_prefers_small_sealed_island_over_open_main_network(fixed):
    from custom_components.meetup import search
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.zone_approach import Target
    from custom_components.meetup.tile_grid import Coverage,point_tile,tile_bbox,destination
    from test_core import osm,src,xy
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=(n-1e-8,center[1]);b=destination(center,0.,100.)
    c=destination(center,90.,500.);d=destination(c,0.,30.)
    net=compile_network(osm([a,b,center,c,d],[((1,2,3),{}),((4,5),{})]))
    engine=search.SearchEngine(None,None);engine.network=net
    coverage=Coverage(frozenset((key,)));engine.open_index=OpenIndex.build(net,coverage)
    # Force the main component to be an open boundary in this fixture.
    from types import SimpleNamespace
    main=src(net,center,'walking');small=src(net,c,'walking')
    engine.open_index=SimpleNamespace(walk={net.walk.edge_u[main.roots[0].edge]},car=set())
    target=Target(c,10.,small.roots,()) if fixed else None
    island=engine._isolated_walk((main,) if fixed else (main,small),target,coverage,None,10.)
    assert island is not None and island[0]==1 and island[2] and len(island[1])==2


def test_local_traffic_isolation_does_not_change_physical_components():
    from custom_components.meetup import search
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.tile_grid import Coverage,point_tile,tile_bbox,destination
    from test_core import xy,osm,src
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    points=[destination(center,90.,i*40.) for i in range(4)]
    net=compile_network(osm(points,[((1,2,3,4),{'oneway':'yes'})]))
    engine=search.SearchEngine(None,None);engine.network=net
    coverage=Coverage(frozenset((key,)));engine.open_index=OpenIndex.build(net,coverage)
    sources=(src(net,points[0],'car'),src(net,points[-1],'car'))
    assert engine._isolated_walk(sources,None,coverage,None,1.) is None
    blocked=set(net.car.arcs(1))
    from custom_components.meetup.traffic.matching import Observation,TrafficCostView
    from custom_components.meetup.solver import solve
    view=TrafficCostView(net.car,{a:Observation('closed') for a in blocked})
    assert solve(net,sources,cost_views=(view,view)) is None
    assert engine._isolated_walk(sources,None,coverage,None,1.) is None


def test_blocked_fixed_car_can_use_legal_walk_egress():
    from custom_components.meetup import search
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.connector import ConnectorGuard
    from custom_components.meetup.zone_approach import prepare_target
    from custom_components.meetup.tile_grid import Coverage,point_tile,tile_bbox,destination
    from test_core import xy,osm,src
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    points=[destination(center,90.,i*40.) for i in range(4)]
    net=compile_network(osm(points,[((1,2,3,4),{'oneway':'yes'})]))
    engine=search.SearchEngine(None,None);engine.network=net
    coverage=Coverage(frozenset((key,)));engine.open_index=OpenIndex.build(net,coverage)
    sources=(src(net,points[0],'car'),)
    target=prepare_target(net,ConnectorGuard(net),points[-1],1.)
    assert engine._isolated_walk(sources,target,coverage,None,1.) is None
    from custom_components.meetup.traffic.matching import Observation,TrafficCostView
    from custom_components.meetup.solver import solve
    view=TrafficCostView(net.car,{a:Observation('closed') for a in net.car.arcs(1)})
    assert solve(net,sources,target,cost_views=(view,)) is not None


def test_directed_recovery_respects_individual_views_and_partial_closure():
    from math import inf
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    from custom_components.meetup.tile_grid import interpolate
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.solver import solve
    from test_core import xy,osm,src
    points=[xy(x) for x in (0,100,200,300)]
    net=compile_network(osm(points,[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((3,4),{'oneway':'yes'})]))
    left=src(net,interpolate(points[1],points[2],.2),'car')
    right=src(net,interpolate(points[1],points[2],.8),'car')
    arc=next(iter(net.car.arcs(left.roots[0].edge)))
    closed=TrafficCostView(net.car,{arc:Observation('vector',1.,1.,1.,((.4,.6,inf,inf,inf),))})
    clear=TrafficCostView(net.car)
    sources=(left,right,left,left);views=(closed,closed,None,clear)
    engine=SearchEngine(None,None);engine.network=net
    changed,_=engine._advance_slots(sources,None,'last',None,None,100.,{},None,[set() for _ in sources],cost_views=views,seed_point=xy(250))
    assert changed[0]!=left and changed[0].position_assumption_uncertain
    assert changed[1] is right and changed[2] is left and changed[3] is left
    assert len(changed[0].roots)==1
    assert solve(net,changed,cost_views=views) is not None



def test_pending_traffic_route_is_published_before_proof(tmp_path,monkeypatch):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.traffic.scheduler import TrafficResult
    from custom_components.meetup.traffic.matching import TrafficCostView
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_traffic import FakeClient
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),FakeClient())
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    previews=[]
    def evaluate(network,sources,target,flags,client,*,static,on_validated,**kw):
        tr=TrafficResult(static,None,None,{},(TrafficCostView(network.car,kind='checked'),),False,'optimality_unproven',0)
        on_validated(tr)
        assert previews and previews[0]['route_available'] and not previews[0]['traffic_data_incomplete']
        assert previews[0]['search_pending'] and not previews[0]['within_tolerance']
        raise search._SearchTimeout()
    monkeypatch.setattr(search,'evaluate',evaluate)
    out=engine.calculate((Position(a,'car',1.4,0.),Position(b,'stationary',1.4,0.)),(True,False),radius=10.,max_extensions=0,on_progress=previews.append)
    assert out['route_available'] and not out['traffic_data_incomplete']


@pytest.mark.parametrize('limit,opened',[(64,False),(1,False),(64,True)])
def test_shared_directed_reach_honors_partial_closure_limit_and_frontier(limit,opened):
    from types import SimpleNamespace
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.solver import make_overlay
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    from custom_components.meetup.tile_grid import interpolate
    from test_core import xy,osm,src
    from math import inf
    points=[xy(0),xy(100),xy(200),xy(300)]
    net=compile_network(osm(points,[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((3,4),{'oneway':'yes'})]))
    left=src(net,interpolate(points[1],points[2],.2),'car')
    right=src(net,interpolate(points[1],points[2],.8),'car')
    a=next(iter(net.car.arcs(left.roots[0].edge)))
    view=TrafficCostView(net.car,{a:Observation('vector',1.,1.,1.,((.4,.6,inf,inf,inf),))})
    o=make_overlay(net,(left,right),None,(view,view))
    u,v=o.node(left.roots[0]),o.node(right.roots[0])
    # The reachable finite segment ends at the closure boundary.
    frontier=SimpleNamespace(car={u} if opened else set(),walk=set())
    seen=o.directed_reach({('root',u)},'car',view,open_index=frontier,limit=limit)
    if opened or limit==1:assert seen is None
    else:
        assert seen is not None and ('stop',v) not in seen
        assert any(k=='ride' for k,n in seen)
        back=o.directed_reach({('stop',v)},'car',view,reverse=True,limit=64)
        assert not any(('ride',a) in back for a in o.car_out(u))
        assert o.directed_reach({('root',v)},'car',view,limit=64) is not None


@pytest.mark.parametrize('open_frontier',[False,True])
def test_directed_isolation_is_conservative_on_split_oneway(open_frontier):
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.solver import make_overlay,solve
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    from custom_components.meetup.bounds import OpenIndex
    from test_core import xy,osm,src
    from math import inf
    net=compile_network(osm([xy(0),xy(100),xy(200)],[((1,2),{'oneway':'yes','foot':'no'}),((2,3),{'oneway':'yes','foot':'no'})]))
    starts=(src(net,xy(0),'car'),src(net,xy(200),'car'))
    arc=next(iter(net.car.arcs(starts[0].roots[0].edge)))
    view=TrafficCostView(net.car,{arc:Observation('closed')})
    views=(view,view);o=make_overlay(net,starts,None,views)
    frontier=OpenIndex((),tuple(range(len(net.car.osm_id))) if open_frontier else ())
    assert solve(net,starts,cost_views=views) is None
    island=o.isolated(starts,views,frontier)
    assert (island is None)==open_frontier
    assert o.isolated(starts,(None,None),OpenIndex((),())) is None


@pytest.mark.parametrize('checked',[True,False])
def test_traffic_quota_keeps_followup_after_map_exhaustion(tmp_path,monkeypatch,checked):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.traffic.scheduler import TrafficResult
    from custom_components.meetup.traffic.matching import TrafficCostView
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_traffic import FakeClient
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),FakeClient())
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    def evaluate(network,sources,target,flags,client,*,static,on_validated,**kw):
        return TrafficResult(static if checked else None,None,None,{},(TrafficCostView(network.car,kind='checked'),),not checked,'refresh_limit',20,candidate=static)
    monkeypatch.setattr(search,'evaluate',evaluate)
    monkeypatch.setattr(engine,'_rank_frontier',lambda *a,**kw:([],False,False))
    out=engine.calculate((Position(a,'car',1.4,0.),Position(b,'stationary',1.4,0.)),(True,False),radius=10.,max_extensions=0)
    assert out['route_available']==checked and out['traffic_reason']=='refresh_limit'
    assert out['search_pending'] and not out['map_deferred']


@pytest.mark.parametrize('mode',['car','taxi'])
def test_connected_traffic_model_starts_with_exact_static_solve(tmp_path,monkeypatch,mode):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_traffic import FakeClient
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,500.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),FakeClient())
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    original=search.solve
    static_calls=[]
    def counted(*args,**kwargs):
        if kwargs.get('cost_views') is None:
            assert kwargs.get('group_tolerance',0.)==0.
            static_calls.append(1)
        return original(*args,**kwargs)
    monkeypatch.setattr(search,'solve',counted)
    fetch=engine.client.fetch
    def checked_fetch(*args,**kwargs):
        assert static_calls==[1]
        return fetch(*args,**kwargs)
    monkeypatch.setattr(engine.client,'fetch',checked_fetch)
    out=engine.calculate((Position(a,mode,1.4,0.),Position(b,mode,1.4,0.)),(True,True),radius=10.,max_extensions=0)
    assert out['route_available'] and out['travel_seconds']==pytest.approx(25.,abs=.1)
    assert static_calls==[1]


@pytest.mark.parametrize('closed',[False,True])
def test_incomplete_faster_route_never_replaces_checked_detour(tmp_path,monkeypatch,closed):
    from custom_components.meetup import search
    from custom_components.meetup.traffic.scheduler import TrafficResult,TrafficSession
    from custom_components.meetup.solver import Result,Route
    from custom_components.meetup.proximity import Position
    from test_traffic import FakeClient
    from test_core import xy
    client=FakeClient();engine=search.SearchEngine(None,None,client)
    engine.network=object();engine._compiled_records={};engine.near_groups=()
    run=search._SearchRun(engine,(Position(xy(0),'taxi',1.4,0.),),(True,),(0,),None,(),10.,100.,100.,600.,0.,True,None,0,160./3.6,True,None)
    run.session=TrafficSession(client.begin());run.enabled=(True,);run.on_progress=None
    run.sources=(SimpleNamespace(mode='taxi',position_assumption_uncertain=False),);run.target=None;run.recovered_traffic=();run.traffic=None;run.result=None
    run.retained=False;run.pending=True;run.optional_stop=False;run.reason=None
    slow=Result(xy(0),(Route(22852.,()),),0,0,None);fast=Result(xy(0),(Route(2225.,()),),0,0,None)
    for result,incomplete in ((slow,False),(fast,True)):
        run.checkpoint(TrafficResult(result,None,None,{},(None,),incomplete,'optimality_unproven',0),run.sources,None,())
    assert min(run.routes.values(),key=run.rank).result is slow
    client.run.snapshot['vector',(13,0,0)]=()
    monkeypatch.setattr(search,'revalidate_witness',lambda n,s,t,f,tr,*args:None if closed else tr)
    assert run.restore_saved() is not closed
    assert run.result is (None if closed else slow)
    if not closed:assert not run.traffic.incomplete


@pytest.mark.parametrize('interrupted',[False,True])
def test_initial_traffic_fetch_precedes_preview_and_optimization(tmp_path,monkeypatch,interrupted):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_traffic import FakeClient
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,500.)
    clock=[100.];monkeypatch.setattr(search,'monotonic',lambda:clock[0])
    checkpoints=[];original=search._SearchRun.checkpoint
    def checked(self,*args):
        original(self,*args);checkpoints.append((len(self.session.run.snapshot),self.expansion_deadline,self.hard_deadline()))
    monkeypatch.setattr(search._SearchRun,'checkpoint',checked)
    class Client(FakeClient):
        def fetch(self,*args,**kwargs):
            assert not checkpoints
            clock[0]=160.
            if interrupted:raise search._SearchTimeout()
            return super().fetch(*args,**kwargs)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),Client())
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    out=engine.calculate((Position(a,'taxi',1.4,0.),Position(b,'stationary',1.4,0.)),(True,False),radius=10.,max_extensions=0)
    if interrupted:
        assert not out['route_available'] and not checkpoints
    else:
        assert out['route_available']
        assert any(count and deadline==205. for count,deadline,_ in checkpoints)


@pytest.mark.parametrize('outside_ok',[False,True])
def test_fixed_target_optional_proof_obeys_outside_bound(tmp_path,monkeypatch,outside_ok):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_traffic import FakeClient
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90.,500.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),FakeClient())
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    actual=search.evaluate;calls=[]
    def evaluate(*args,**kwargs):
        calls.append(kwargs['prove']);return actual(*args,**kwargs)
    monkeypatch.setattr(search,'evaluate',evaluate)
    original=search._SearchRun._certify_traffic
    def certify(self,candidates,mandatory):
        certified,_,mandatory=original(self,candidates,mandatory)
        return certified if calls[-1] else False,outside_ok,False
    monkeypatch.setattr(search._SearchRun,'_certify_traffic',certify)
    out=engine.calculate((Position(a,'taxi',1.4,0.),Position(b,'stationary',1.4,0.)),(True,False),radius=10.,max_extensions=0)
    assert out['route_available'] and calls==([False,True] if outside_ok else [False])
