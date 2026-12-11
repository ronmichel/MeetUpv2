from dataclasses import replace
from math import inf
import time
import pytest
from custom_components.meetup.tile_grid import Coverage,point_tile,tile_bbox,distance
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.solver import solve,fixed_car_batch
from custom_components.meetup.uncertainty import scenarios,estimate
from custom_components.meetup.traffic.matching import TrafficCostView,Observation
from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
from custom_components.meetup.prepared import PreparedDisk
from custom_components.meetup.search import SearchEngine
from custom_components.meetup.proximity import Position,classify
from custom_components.meetup.presentation import schedule
from test_core import xy,osm,src


def test_fixed_car_reverse_batch_matches_forward_with_partial_closure():
    a,b,c,d=xy(0),xy(100),xy(200),xy(100,50)
    n=compile_network(osm([a,b,c,d],[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((2,4,3),{})]))
    target=prepare_target(n,ConnectorGuard(n),c,5.)
    sources=[src(n,xy(x),'car',1) for x in (0,20,60,90)]
    view=TrafficCostView(n.car,{1:Observation('vector',1,1,1,((.2,.3,inf,inf,inf),))},'nominal')
    batch=fixed_car_batch(n,sources,target,view)
    for s,t in zip(sources,batch):assert t==pytest.approx(solve(n,[s],target,cost_views=[view]).seconds,abs=1e-6)


def test_fixed_walk_sensitivity_batch_and_no_partial_timeout():
    a,b=xy(0),xy(200);n=compile_network(osm([a,b],[((1,2),{})]));g=ConnectorGuard(n);sources=[src(n,xy(20),'walking'),src(n,xy(40),'walking')]
    target=prepare_target(n,g,b,5.);result=solve(n,sources,target);coverage=Coverage(frozenset({point_tile(a)}))
    out=estimate(n,g,coverage,sources,[1.,1.],target,result,radius=10,car_recovery=500)
    assert out['uncertainty_status']=='estimated',out
    assert out['uncertainty_solves']==1
    assert out['uncertainty_scenarios']==33
    assert out['time_uncertainty_seconds']>=1
    clock=iter((0.,1.))
    out=estimate(n,g,coverage,sources,[1.,1.],target,result,radius=10,car_recovery=500,clock=lambda:next(clock,1.))
    assert out['uncertainty_status']=='time_limit' and out['time_uncertainty_seconds'] is None
    assert out['meeting_accuracy_m'] is None


def test_scenario_cardinality_and_proximity():
    for n,count in ((2,33),(3,57),(4,89)):
        assert len(set(scenarios(tuple(xy(i*100) for i in range(n)),(5.,)*n)))==count
    a=Position(xy(0),'walking',1.4,5.);b=Position(xy(12),'taxi',1.4,5.)
    assert classify([a,b])[0]=='routing';assert classify([a,b],True)[0]=='co_located'
    assert classify([replace(a,mode='stationary'),replace(b,mode='stationary')])[0]=='stationary_conflict'


def test_offline_map_stop_is_stable_and_proximity_needs_no_map(tmp_path):
    a=xy(0);key=point_tile(a);s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2)
    from custom_components.meetup.tile_grid import destination
    b=destination(a,90,100);raw=osm([a,b],[((1,2),{'maxspeed':'36'})]);disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(raw),time.time(),'test'))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    positions=(Position(a,'taxi',1.4,0.),Position(b,'taxi',1.4,0.))
    first=engine.calculate(positions,[False,False],radius=5.,car_recovery=0,cache_only=True)
    assert first['route_available'] and not first['global_certified']
    assert not first['search_pending'] and first['loaded_tiles']==1
    second=engine.calculate(positions,[False,False],radius=5.,car_recovery=0,cache_only=True)
    assert second['travel_seconds']==first['travel_seconds'] and second['loaded_tiles']==1
    close=engine.calculate([positions[0],replace(positions[1],point=a)],[False,False])
    assert close['status']=='co_located' and close['travel_seconds']==0


def test_departure_threshold():
    data={'status':'estimate','individual_seconds':[200.,80.,0.],'latitude':48.,'longitude':11.}
    d=schedule(data,[False,False,True]);assert d['departure_statuses']==['leave_now','wait','stationary'];assert d['departure_delays_seconds']==[0,120.,None]
    assert d['departure_timestamps'][0] is None and d['departure_timestamps'][1] is not None


def test_conditional_model_certification_is_not_global(tmp_path):
    from custom_components.meetup.bounds import OpenIndex,proof
    from custom_components.meetup.tile_grid import destination
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90,100.)
    network=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]));coverage=Coverage(frozenset({key}));sources=[src(network,a),src(network,b)];r=solve(network,sources)
    p=proof(network,OpenIndex.build(network,coverage),sources,None,r,coverage,(10.,10.),.01)
    assert p['within_tolerance'] and p['proof_scope']=='conditional_stable_snap_full_way'
    assert not p['global_certified']

def test_first_exit_bound_uses_network_travel_time():
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import first_exit_lower
    a,b,c=xy(0),xy(1000),xy(100,50)
    n=compile_network(osm([a,b,c],[((1,2,3),{'maxspeed':'36'})]))
    source=src(n,a,'car',1.)
    idx=OpenIndex((),(2,))
    assert first_exit_lower(n,idx,[source],None,500.)>150.
    assert first_exit_lower(n,idx,[source],None,500.,max_visits=0)==0.

def test_first_exit_fixed_astar_keeps_car_egress_one_way_and_taxi_relaxed():
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import first_exit_lower
    from custom_components.meetup.zone_approach import Target
    from custom_components.meetup.tile_grid import CAR_CAP
    a,b,c,d=(xy(x) for x in (0,100,200,300))
    n=compile_network(osm([a,b,c,d],[((1,2),{'maxspeed':'36'}),((2,3),{'highway':'footway'}),((3,4),{'maxspeed':'36'})]))
    target=Target(xy(1000),0.,(),())
    car=src(n,a,'car');taxi=src(n,a,'taxi')
    walk_exit=OpenIndex((n.walk.osm_id.index(2),),())
    exact=first_exit_lower(n,walk_exit,[car],target,1000.)
    assert exact==pytest.approx(distance(a,b)/10+distance(b,target.point)/car.walking_mps)
    assert first_exit_lower(n,walk_exit,[car],target,1000.,max_visits=0)==pytest.approx(distance(a,target.point)/CAR_CAP)
    assert first_exit_lower(n,walk_exit,[car],target,1000.,max_visits=2)==pytest.approx(exact)
    car_exit=OpenIndex((),(n.car.osm_id.index(4),))
    assert first_exit_lower(n,car_exit,[car],target,1000.)==1000.
    # Taxi may board after walking, so its walking-state heuristic must
    # retain the car speed cap and never overstate this relaxed exit.
    relaxed=distance(a,b)/10+distance(b,c)/taxi.walking_mps+distance(c,d)/10+distance(d,target.point)/CAR_CAP
    assert first_exit_lower(n,car_exit,[taxi],target,1000.)==pytest.approx(relaxed)
    assert first_exit_lower(n,car_exit,[taxi],target,1000.,max_visits=1)<=relaxed


def test_strict_car_target_field_does_not_visit_remote_walk_network():
    from custom_components.meetup.solver import make_overlay
    from custom_components.meetup.zone_approach import TargetSnap
    n=compile_network(osm([xy(i*100) for i in range(50)],[(tuple(range(1,51)),{})]))
    s=src(n,xy(0),'car',1.)
    t=prepare_target(n,ConnectorGuard(n),xy(100),5.)
    o=make_overlay(n,[s],t,[None])
    field=TargetSnap(o,t)
    assert field.select(s).nodes
    assert len(field.done)<10
    assert solve(n,[s],t).seconds==pytest.approx(fixed_car_batch(n,[s],t)[0])


def test_shared_taxi_target_field_matches_single_source():
    from custom_components.meetup.solver import make_overlay
    from custom_components.meetup.zone_approach import TargetSnap
    n=compile_network(osm([xy(0),xy(100),xy(200)],[((1,2,3),{})]))
    sources=[src(n,xy(0)),src(n,xy(100))]
    t=prepare_target(n,ConnectorGuard(n),xy(200),5.)
    o=make_overlay(n,sources,t,[None,None]);field=TargetSnap(o,t)
    for s in sources:
        assert solve(n,[s],t,_prepared=(o,field)).seconds==pytest.approx(solve(n,[s],t).seconds)

def test_fixed_outside_bound_is_per_source():
    from custom_components.meetup.bounds import outside_for_result,via_lower
    from types import SimpleNamespace
    result=SimpleNamespace(individual_seconds=(20.,1500.))
    assert outside_for_result({'outside_source_lower_seconds':(5.,1600.)},result)==1500.
    assert outside_for_result({'outside_source_lower_seconds':(5.,1000.)},result)==1000.
    assert outside_for_result({'outside_source_lower_seconds':(5.,None)},result)==1500.
    a,b=xy(0),xy(1000)
    sources=[SimpleNamespace(point=a),SimpleNamespace(point=b)]
    values=via_lower(sources,(1.,1.),(0.,0.),SimpleNamespace(point=a),b,per_source=True)
    assert values[0]>1999 and values[1]>999


def test_long_fixed_car_drive_certifies_sealed_local_zone():
    from custom_components.meetup.tile_grid import destination
    from custom_components.meetup.bounds import OpenIndex,proof
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    points=[]
    for i in range(12):
        row=destination(center,0,(i-5.5)*75)
        ends=(destination(row,270,700),destination(row,90,700))
        points.extend(ends if i%2==0 else ends[::-1])
    network=compile_network(osm(points,[(tuple(range(1,len(points)+1)),{'maxspeed':'36','oneway':'yes'})]))
    source=src(network,points[0],'car',5.)
    target=prepare_target(network,ConnectorGuard(network),points[-1],5.,zone=True)
    coverage=Coverage(frozenset({key}))
    result=solve(network,[source],target)
    assert result and result.seconds>1500.
    meta=proof(network,OpenIndex.build(network,coverage),[source],target,result,coverage,(5.,),.1)
    assert meta['snap_covered'] and meta['within_tolerance'],meta
    assert not meta['global_certified']


def test_walk_recovery_keeps_normal_root_and_distinct_components(tmp_path):
    from custom_components.meetup.tile_grid import destination
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270,50);b=destination(center,90,50)
    # Two isolated nearest footways plus a shared, slightly farther road.
    a2=destination(a,0,10);b2=destination(b,0,10)
    c=destination(a,180,15);d=destination(b,180,15)
    raw=osm([a,a2,b,b2,c,d],[((1,2),{'highway':'footway'}),((3,4),{'highway':'footway'}),((5,6),{'highway':'footway'})])
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(raw),time.time(),'test'))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    result=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),[False,False],radius=20.,cache_only=True)
    assert result['route_available'] and result['snap_recovered']==[0,1],result
    sources=engine.static_memo[1][0]
    assert all(len(s.roots)==2 for s in sources)


def test_target_reverse_walk_reports_uncovered_adjacent_tile():
    from custom_components.meetup.tile_grid import destination
    from custom_components.meetup.bounds import OpenIndex,proof
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);boundary=((s+n)/2,e)
    a=destination(boundary,270,300);b=destination(boundary,90,30);p=destination(destination(boundary,270,100),0,100)
    network=compile_network(osm([a,b,p],[((1,2),{'foot':'no','maxspeed':'36'}),((2,3),{'highway':'footway'})]))
    source=src(network,a,'car',1.)
    target=prepare_target(network,ConnectorGuard(network),p,1.)
    coverage=Coverage(frozenset({key}))
    r=solve(network,[source],target,coverage=coverage)
    assert r and r.seconds>0
    meta=proof(network,OpenIndex.build(network,coverage),[source],target,r,coverage,(1.,),.1)
    assert not meta['target_snap_sealed']
    assert point_tile(b) in meta['target_frontier_tiles']


def test_normal_taxi_has_no_vehicle_assumption(tmp_path):
    from custom_components.meetup.tile_grid import destination
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2)
    b=destination(a,90,100);p=destination(a,0,9)
    raw=osm([a,b],[((1,2),{'maxspeed':'36'})])
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(raw),time.time(),'test'))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    result=engine.calculate((Position(p,'taxi',1.4,1.),Position(b,'stationary',1.4,0.,True)),[False,False],radius=20.,cache_only=True)
    assert result['route_available'] and not result['position_assumption_uncertain']
    assert result['travel_seconds']==pytest.approx(10+9/1.4,abs=.001)

def test_taxi_does_not_recover_as_occupied_vehicle(tmp_path):
    from custom_components.meetup.tile_grid import destination
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2)
    b=destination(a,90,100);c=destination(b,90,200)
    raw=osm([a,b,c],[((1,2),{'highway':'motorway'}),((2,3),{'maxspeed':'36'})])
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(raw),time.time(),'test'))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    result=engine.calculate((Position(a,'taxi',1.4,1.),Position(c,'stationary',1.4,0.,True)),[False,False],radius=20.,cache_only=True)
    # Recovery can reach the residential road, but never board on the
    # motorway or use a free vehicle GPS correction.
    assert result['route_available'] and result['estimate'] and result['position_assumption_uncertain']
    assert not result.get('within_tolerance')
    assert result['travel_seconds']==pytest.approx(100/1.4+20.,abs=.001)


def test_open_replacement_walk_component_does_not_invalidate_snap():
    from custom_components.meetup.bounds import OpenIndex,snap_covered
    from custom_components.meetup.tile_grid import destination
    from custom_components.meetup.snapping import recovery_walk_roots
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);boundary=((s+n)/2,e)
    a=destination(boundary,270,100);b=destination(a,0,10)
    c=destination(a,180,15);d=destination(boundary,90,30)
    network=compile_network(osm([a,b,c,d],[((1,2),{'highway':'footway'}),((3,4),{'highway':'footway'})]))
    coverage=Coverage(frozenset({key}));guard=ConnectorGuard(network)
    source=src(network,a,'walking',20.)
    alt=recovery_walk_roots(network,guard,source.roots[0],a,20.,coverage)
    assert alt
    recovered=replace(source,roots=source.roots+alt,recovered=True)
    assert snap_covered(network,OpenIndex.build(network,coverage),[recovered],None,coverage,(20.,))


@pytest.mark.parametrize('mode',['walking','car','taxi'])
def test_isolated_target_courtyard_recovers_to_public_road(tmp_path,mode):
    from custom_components.meetup.tile_grid import destination
    from custom_components.meetup.bounds import snap_covered,OpenIndex
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);boundary=((s+n)/2,e)
    p=destination(boundary,270,100);q=destination(p,0,10)
    a=destination(destination(p,180,15),270,250)
    b=destination(destination(p,180,15),90,130)
    raw=osm([p,q,a,b],[((1,2),{'highway':'footway'}),((3,4),{'maxspeed':'36'})])
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(raw),time.time(),'test'))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    result=engine.calculate((Position(a,mode,1.4,0.),Position(p,'stationary',1.4,0.,True)),[False,False],radius=25.,car_recovery=0,cache_only=True,max_extensions=0)
    assert result['route_available'],result
    sources,target,route=engine.static_memo[1]
    assert result['target_recovered'] or mode=='taxi'
    anchors=target.walk+target.taxi_walk
    assert len(anchors)==2 and anchors[-1].meters==pytest.approx(15.,abs=.1)
    assert route.routes[0].steps[-1][0]=='walk'
    assert route.routes[0].steps[-1][3]==pytest.approx(15.,abs=.1)
    coverage=Coverage(frozenset({key}))
    assert snap_covered(engine.network,OpenIndex.build(engine.network,coverage),sources,target,coverage,(25.,))


def test_stationary_target_accuracy_is_sampled():
    a,b=xy(0),xy(200)
    n=compile_network(osm([a,b],[((1,2),{})]));g=ConnectorGuard(n)
    sources=[src(n,xy(20),'walking')]
    target=prepare_target(n,g,b,10.)
    result=solve(n,sources,target)
    coverage=Coverage(frozenset({point_tile(a)}))
    out=estimate(n,g,coverage,sources,[0.],target,result,radius=10,car_recovery=0,target_accuracy=5.)
    assert out['uncertainty_status']=='estimated',out
    assert out['uncertainty_scenarios']==9 and 5<=out['meeting_accuracy_m']<=6
    assert out['time_uncertainty_seconds']>=3
    assert estimate(n,g,coverage,sources,[0.],target,result,radius=10,car_recovery=0,target_accuracy=None)['uncertainty_status']=='accuracy_unknown'


def test_fixed_overlay_cache_reuses_only_identical_split_topology():
    from custom_components.meetup.solver import make_overlay
    a,b=xy(0),xy(200);n=compile_network(osm([a,b],[((1,2),{})]))
    sources=[src(n,a,'car')];target=prepare_target(n,ConnectorGuard(n),b,5.)
    first=make_overlay(n,sources,target,[None])
    assert make_overlay(n,sources,target,[None]) is first
    v=TrafficCostView(n.car,{0:Observation('vector',1,1,1,((.2,.3,inf,inf,inf),))})
    assert make_overlay(n,sources,target,[v]) is not first
    assert solve(n,sources,target).seconds==pytest.approx(solve(n,sources,target,use_potential=False).seconds)


def test_nearby_group_hysteresis_and_exact_route_reuse():
    from custom_components.meetup.proximity import nearby_groups
    a,b,c=xy(0),xy(200),xy(100)
    positions=(Position(xy(-3,1),'car',1.4,5.),Position(xy(-3,-1),'car',1.4,5.),Position(c,'walking',1.4,5.))
    flags=(True,True,False)
    groups=nearby_groups(positions,flags)
    assert groups==(0,0,None)
    moved=(positions[0],replace(positions[1],point=xy(-3,13)),positions[2])
    assert nearby_groups(moved,flags)==(None,None,None)
    assert nearby_groups(moved,flags,groups)==groups
    assert nearby_groups(positions,(True,False,False))==(None,None,None)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    sources=tuple(src(n,p.point,p.mode,10.) for p in positions)
    grouped=tuple(replace(s,group=groups[i]) for i,s in enumerate(sources))
    target=prepare_target(n,ConnectorGuard(n),b,5.)
    baseline=solve(n,sources,target);r=solve(n,grouped,target)
    assert r.individual_seconds==pytest.approx(baseline.individual_seconds)
    assert r.routes[0].steps[0][1]==positions[0].point and r.routes[1].steps[0][1]==positions[1].point
    assert r.settled_phase1<baseline.settled_phase1
    free=solve(n,sources);gfree=solve(n,grouped)
    assert gfree.individual_seconds==pytest.approx(free.individual_seconds)
    assert distance(gfree.point,free.point)<1e-5


@pytest.mark.parametrize('mode',['walking','taxi','car'])
def test_distinct_nearby_snaps_reuse_real_routes_with_bounded_gap(mode):
    a,b=xy(0),xy(200)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    sources=tuple(replace(src(n,xy(x,y),mode if i<2 else 'walking',10.),group=0 if i<2 else None) for i,(x,y) in enumerate(((20,1),(23,-1),(180,0))))
    exact=solve(n,sources);grouped=solve(n,sources,group_tolerance=10.)
    assert grouped and grouped.group_lower is not None
    assert grouped.group_lower<=exact.seconds+1e-7<=grouped.seconds+1e-6
    assert grouped.seconds-grouped.group_lower<=10.
    assert grouped.settled_phase1<exact.settled_phase1
    from custom_components.meetup.bounds import proof,OpenIndex
    coverage=Coverage(frozenset({point_tile(a)}));coverage=Coverage(coverage.keys|coverage.frontier())
    bound=proof(n,OpenIndex.build(n,coverage),sources,None,grouped,coverage,(10.,)*3,10.)
    assert bound['conditional_lower_seconds']<=exact.seconds+1e-6
    assert bound['conditional_gap_seconds']>=grouped.seconds-exact.seconds-1e-6
    for s,r in zip(sources,grouped.routes):
        assert distance(r.steps[0][1],s.point)<1e-5
        assert distance(r.steps[-1][2],grouped.point)<1e-5
        assert all(distance(a[2],b[1])<1e-5 for a,b in zip(r.steps,r.steps[1:]))
        if s.mode!='car':assert r.seconds>=s.roots[0].seconds-1e-6


def test_grouping_does_not_cross_disconnected_walk_components():
    a,b,c,d=xy(0),xy(200),xy(0,3),xy(200,3)
    n=compile_network(osm([a,b,c,d],[((1,2),{'highway':'footway'}),((3,4),{'highway':'footway'})]))
    sources=[replace(src(n,a,'walking',1.),group=0),replace(src(n,c,'walking',1.),group=0),src(n,b,'walking',1.)]
    assert solve(n,sources,group_tolerance=10.) is None


def test_stationary_target_walk_scenarios_share_nine_reverse_fields():
    a,b=xy(0),xy(200);n=compile_network(osm([a,b],[((1,2),{})]));g=ConnectorGuard(n)
    sources=[src(n,xy(20),'walking'),src(n,xy(40),'walking')]
    target=prepare_target(n,g,b,10.);r=solve(n,sources,target)
    out=estimate(n,g,Coverage(frozenset({point_tile(a)})),sources,[2.,2.],target,r,radius=10,car_recovery=0,target_accuracy=5.)
    assert out['uncertainty_status']=='estimated',out
    assert out['uncertainty_solves']==9 and out['uncertainty_scenarios']==57


def test_network_potential_reused_across_source_and_traffic_cuts(monkeypatch):
    from custom_components.meetup import solver
    points=[xy(i*10) for i in range(601)]
    n=compile_network(osm(points,[(tuple(range(1,602)),{'maxspeed':'36'})]))
    target=prepare_target(n,ConnectorGuard(n),points[-1],1.)
    original=solver.fixed_potential;calls=[]
    def traced(*args,**kw):calls.append(1);return original(*args,**kw)
    monkeypatch.setattr(solver,'fixed_potential',traced)
    for x,view in ((5.,None),(7.,TrafficCostView(n.car,{10:Observation('vector',1,1,1,((.2,.3,2,2,2),))}))):
        source=src(n,xy(x),'car',1.)
        r=solve(n,[source],target,cost_views=[view],use_potential=True)
        reference=solve(n,[source],target,cost_views=[view],use_potential=False)
        assert r and reference and r.seconds==pytest.approx(reference.seconds)
    assert len(calls)==1


def test_map_span_reference_survives_gradual_approach(tmp_path):
    from custom_components.meetup.tile_grid import destination
    k=point_tile(xy(0));s,w,n,e=tile_bbox(k);a=((s+n)/2,(w+e)/2)
    disk=TileDisk(tmp_path);engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    # Stub only acquisition, so the actual early window-compaction branch runs.
    keys={(k[0]+y,k[1]+x) for y in range(-2,3) for x in range(-2,3)}
    engine.records={j:TileRecord(j,(),time.time(),'test') for j in keys};engine.map_span=30000.
    engine.activate=lambda *a:(_ for _ in ()).throw(InterruptedError())
    for span in (25000,20000,15000,11000,9000):
        b=destination(a,90,span)
        try:engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),[False,False],cache_only=True,max_area=4000.)
        except InterruptedError:pass
        if span>10000:assert engine.map_span==30000.
    assert engine.map_span<10000. and len(engine.records)<len(keys)


def test_grouped_fixed_car_checks_own_parking_and_uses_actual_start():
    a,b,c=xy(0),xy(200),xy(200,20)
    n=compile_network(osm([a,b,c],[((1,2),{'maxspeed':'36'}),((2,3),{'highway':'footway'})]))
    target=prepare_target(n,ConnectorGuard(n),c,1.)
    sources=[replace(src(n,xy(x,y),'car',5.),group=0) for x,y in ((20,1),(23,-1))]
    exact=solve(n,sources,target);r=solve(n,sources,target,group_tolerance=10.)
    assert r and r.group_lower is not None
    assert r.individual_seconds==pytest.approx(exact.individual_seconds,abs=1e-5)
    assert r.parkings[0].nodes==r.parkings[1].nodes
    assert r.settled_phase1<exact.settled_phase1
    assert r.routes[1].steps[0][1]==sources[1].point
    # Block the interval between the nearby start projections: no grouped
    # route may relocate the upstream vehicle across the closure.
    view=TrafficCostView(n.car,{0:Observation('vector',1,1,1,((.105,.11,inf,inf,inf),))})
    blocked=solve(n,sources,target,cost_views=[view,view],group_tolerance=10.)
    independent=solve(n,sources,target,cost_views=[view,view])
    assert (blocked is None)==(independent is None)
    if blocked:assert blocked.individual_seconds==pytest.approx(independent.individual_seconds)


def test_short_route_does_not_download_speculative_corridor(tmp_path,monkeypatch):
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import destination
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90,100)
    raw=osm([a,b],[((1,2),{'maxspeed':'36'})]);requests=[]
    class Remote:
        parallelism=1
        def fetch_batch(self,keys,**kw):
            requests.append(tuple(keys))
            return {k:raw for k in keys}
    def unexpected(*a,**kw):raise AssertionError('corridor should not run after first valid route')
    monkeypatch.setattr(search,'corridor',unexpected)
    engine=SearchEngine(TileProvider(TileDisk(tmp_path),Remote()),PreparedDisk(tmp_path))
    result=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),[False,False],radius=5.,car_recovery=0)
    assert result['route_available'] and requests==[(key,)]


def test_open_index_matches_exact_tile_margin_at_seams():
    from types import SimpleNamespace
    from random import Random
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.tile_grid import N,strictly_covered
    rng=Random(77);keys=set();points=[]
    for y,x in ((0,0),(N-1,N-1),(2000,4000),(4096,4096),(3000,N-1)):
        keys.update((i,j%N) for i in range(max(0,y-1),min(N,y+2)) for j in (x-1,x,x+1))
        s,w,n,e=tile_bbox((y,x))
        points.extend((a+d,b+f) for a in (s,n) for b in (w,e) for d in (-2.00001e-6,-2e-6,0.,2e-6,2.00001e-6) for f in (-2e-6,0.,2e-6))
        points.extend((rng.uniform(s-.1,n+.1),rng.uniform(w-.1,e+.1)) for _ in range(100))
    coverage=Coverage(frozenset(keys));lat,lon=zip(*points);g=SimpleNamespace(lat=lat,lon=lon)
    expected=tuple(i for i,p in enumerate(points) if not strictly_covered(p,coverage.keys))
    assert OpenIndex.build(SimpleNamespace(walk=g,car=g),coverage)==OpenIndex(expected,expected)


def test_exit_hints_do_not_replace_geographic_lower_bound():
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import first_exit_lower
    from custom_components.meetup.zone_approach import Target
    a,b,c=xy(0),xy(100),xy(200)
    n=compile_network(osm([a,b,c],[((1,2,3),{'maxspeed':'36'})]))
    source=src(n,a,'car',1.)
    target=Target(xy(1000),0.,(),())
    index=OpenIndex((),(n.car.osm_id.index(3),))
    key=point_tile(c);hints={key:[inf],(key[0]+1,key[1]):[inf]}
    exact=first_exit_lower(n,index,[source],target,1000.)
    assert first_exit_lower(n,index,[source],target,1000.,exit_scores=hints)==pytest.approx(exact)
    assert hints[key][0]==pytest.approx(exact)
    assert hints[(key[0]+1,key[1])]==[inf]
    for limit in (0,1,2,3):
        assert first_exit_lower(n,index,[source],target,1000.,max_visits=limit)<=exact+1e-8


def test_car_only_map_defers_walking_and_materializes_on_mode_change(tmp_path):
    a,b,c=xy(0),xy(100),xy(100,50)
    key=point_tile(a)
    raw=osm([a,b,c],[((1,2),{}),((2,3),{'highway':'footway'})])
    disk=TileDisk(tmp_path);record=TileRecord(key,tuple(raw),time.time(),'test');disk.write(record)
    prepared=PreparedDisk(tmp_path);engine=SearchEngine(TileProvider(disk),prepared)
    engine.records={key:record};engine.activate(profile='car')
    partial=engine.network
    assert partial.profile=='car' and not partial.walk.edge_len
    sources=tuple(src(partial,p,'car') for p in (a,b))
    car=solve(partial,sources);assert car
    prepared.save(engine.records,partial)
    restored=prepared.load(engine.records)
    assert restored.profile=='car' and not restored.walk.edge_len
    engine.activate()
    assert engine.network.profile=='both' and len(engine.network.walk.edge_len)==2
    full=solve(engine.network,tuple(src(engine.network,p,'car') for p in (a,b)))
    assert full and full.seconds==pytest.approx(car.seconds)
    assert solve(engine.network,tuple(src(engine.network,p,'walking') for p in (a,c)))
    engine.activate(profile='car')
    assert engine.network.profile=='both'


def test_walk_only_map_promotes_for_car_and_taxi(tmp_path):
    a,b,c=xy(0),xy(100),xy(100,50)
    key=point_tile(a);raw=osm([a,b,c],[((1,2),{}),((2,3),{'highway':'footway'})])
    disk=TileDisk(tmp_path);record=TileRecord(key,tuple(raw),time.time(),'test');disk.write(record)
    prepared=PreparedDisk(tmp_path);engine=SearchEngine(TileProvider(disk),prepared)
    engine.records={key:record};engine.activate(profile='walk')
    partial=engine.network
    assert partial.profile=='walk' and not partial.car.arc_edge
    target=prepare_target(partial,ConnectorGuard(partial),c,5.)
    walk=solve(partial,(src(partial,a,'walking'),),target);assert walk
    prepared.save(engine.records,partial)
    assert prepared.load(engine.records).profile=='walk'
    engine.activate(profile='car')
    full=engine.network
    assert full.profile=='both' and full.car.arc_edge
    target=prepare_target(full,ConnectorGuard(full),c,5.)
    assert solve(full,(src(full,a,'walking'),),target).seconds==pytest.approx(walk.seconds)
    assert solve(full,(src(full,a,'car'),),target)
    engine.activate(profile='walk');assert engine.network is full


def test_fixed_car_reverse_field_reuses_target_cut_after_gps_split_changes():
    from custom_components.meetup.tile_grid import interpolate
    from custom_components.meetup.snapping import make_source
    points=[xy(0),xy(100),xy(200),xy(300)]
    n=compile_network(osm(points,[((1,2,3,4),{'maxspeed':'36'})]))
    g=ConnectorGuard(n);target=prepare_target(n,g,interpolate(points[2],points[3],.65),1.)
    for f in (.2,.7):
        sources=tuple(make_source(n,g,interpolate(points[0],points[1],x),'car',1.,1.,0.) for x in (f,f+.1))
        expected=tuple(solve(n,[s],target,reuse=False).seconds for s in sources)
        assert fixed_car_batch(n,sources,target)==pytest.approx(expected,abs=1e-6)
        field=n._car_reverse_fields[0][-1]
        if f==.2:first=field
        else:assert field is first


def test_free_uncertainty_batches_all_fixed_point_scenarios(monkeypatch):
    from custom_components.meetup import uncertainty
    a,b=xy(0),xy(200)
    n=compile_network(osm([a,b],[((1,2),{})]));g=ConnectorGuard(n)
    sources=[src(n,xy(20),'walking'),src(n,xy(180),'walking')]
    result=solve(n,sources)
    from custom_components.meetup.tile_grid import neighbors
    coverage=Coverage(frozenset({point_tile(a),*neighbors(point_tile(a))}))
    original=uncertainty.solve;calls=[]
    def traced(*args,**kwargs):
        calls.append(args[2] if len(args)>2 else None)
        return original(*args,**kwargs)
    monkeypatch.setattr(uncertainty,'solve',traced)
    out=estimate(n,g,coverage,sources,[3.,3.],None,result,radius=10,car_recovery=0,time_budget=10.)
    assert out['uncertainty_status']=='estimated',out
    assert out['uncertainty_scenarios']==33
    assert all(x is None for x in calls)
    def timeout(*args,**kwargs):raise uncertainty.SensitivityBudgetExceeded
    monkeypatch.setattr(uncertainty,'solve',timeout)
    partial=estimate(n,g,coverage,sources,[3.,3.],None,result,radius=10,car_recovery=0,time_budget=10.)
    assert partial['uncertainty_status']=='fixed_point_estimated'
    assert partial['time_uncertainty_seconds']==out['time_uncertainty_seconds']
    assert partial['optimal_time_uncertainty_seconds'] is None and partial['meeting_accuracy_m'] is None

def test_regional_car_reverse_traffic_reuses_directed_field():
    points=[xy(i*100,j*100) for i in range(24) for j in range(24)]
    ways=[((i+1,i+2),{}) for i in range(576) if i%24<23]+[((i+1,i+25),{}) for i in range(552)]
    n=compile_network(osm(points,ways));goal=prepare_target(n,ConnectorGuard(n),points[-1],20.)
    view=TrafficCostView(n.car,{0:Observation('vector',2,2,2)})
    for k in (0,25):
        starts=tuple(src(n,points[k+i],'car') for i in (0,1,24))
        expected=tuple(solve(n,[s],goal,cost_views=[view],reuse=False).seconds for s in starts)
        assert fixed_car_batch(n,starts,goal,view)==pytest.approx(expected,abs=1e-6)
        field=n._car_reverse_fields[0][-1]
        if k==0:first=field
        else:assert field is first

@pytest.mark.parametrize('mode',['walking','car'])
def test_exact_meeting_projection_on_short_road_preserves_sensitivity(mode):
    from custom_components.meetup.tile_grid import project,interpolate
    from custom_components.meetup.uncertainty import exact_target
    a=(48.004946679632305,11.007655597099586)
    b=(48.00505459807595,11.007655597099586)
    p=(48.00505459446334,11.007655597099586)
    f,q,d=project(p,a,b)
    assert 0.<f<1. and d<1e-8 and distance(q,interpolate(a,b,f))<1e-8
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'30'})]));g=ConnectorGuard(n)
    goal=exact_target(n,g,p)
    assert goal.walk and goal.parking_cuts
    starts=(src(n,a,mode),src(n,b,mode))
    result=solve(n,starts)
    out=estimate(n,g,Coverage(frozenset({point_tile(a)})),starts,[1.,1.],None,result,radius=10.,car_recovery=0.)
    assert out['uncertainty_status']=='estimated',out


def test_configured_cap_used_in_geographic_and_exit_bounds():
    from custom_components.meetup.bounds import OpenIndex,physical_lower,speed_caps
    from custom_components.meetup.solver import first_exit_lower
    from custom_components.meetup.zone_approach import Target
    a,b=xy(0),xy(100)
    cap=200/3.6
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]),max_speed_mps=cap)
    car=src(n,a,'car');target=Target(xy(1000),0.,(),())
    assert speed_caps((car,),cap)==(cap,)
    assert physical_lower((car,),target,(0.,),car_cap=cap)==pytest.approx(distance(a,target.point)/cap)
    idx=OpenIndex((),(n.car.osm_id.index(2),))
    assert first_exit_lower(n,idx,[car],target,1000.,max_visits=0)==pytest.approx(distance(a,target.point)/cap)


def test_open_interior_lower_only_counts_root_edges():
    from custom_components.meetup.bounds import OpenIndex,open_interior_lower
    from custom_components.meetup.csr_graph import compile_network
    from test_core import xy,osm,src
    n=compile_network(osm([xy(i*100.) for i in range(4)], [((1,2,3,4),{})]))
    s=src(n,xy(0),'walking')
    # Non-root overhang cannot be reached without crossing an open node.
    e=next(e for e in range(len(n.walk.edge_u)) if e!=s.roots[0].edge and not set(n.walk.endpoints(e))&set(n.walk.endpoints(s.roots[0].edge)))
    index=OpenIndex(tuple(n.walk.endpoints(e)),())
    assert open_interior_lower(n,index,(s,),None,(0.,),False)==float('inf')
    index=OpenIndex(tuple(n.walk.endpoints(s.roots[0].edge)),())
    assert open_interior_lower(n,index,(s,),None,(0.,),False)<float('inf')


def test_exact_meeting_car_batch_uses_target_only_overlay(monkeypatch):
    from custom_components.meetup import solver
    from custom_components.meetup.uncertainty import exact_target
    n=compile_network(osm([xy(0),xy(100),xy(200)],[((1,2,3),{'maxspeed':'36'})]))
    target=exact_target(n,ConnectorGuard(n),xy(150))
    starts=tuple(src(n,xy(x),'car') for x in (10,30,70,120,190))
    expected=tuple(solve(n,[s],target,reuse=False).seconds for s in starts)
    def unexpected(*args,**kwargs):raise AssertionError('unnecessary GPS split overlay')
    monkeypatch.setattr(solver,'make_overlay',unexpected)
    assert fixed_car_batch(n,starts,target)==pytest.approx(expected,abs=1e-6)
