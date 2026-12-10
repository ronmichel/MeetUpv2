"""Legacy access, connector and grid contracts, expressed on V2's CSR."""
import pytest
from custom_components.meetup.csr_graph import blocked_node, compile_network, directions, speed, FWD, BWD, STOP
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.snapping import make_source, safe_walk, safe_stops, SnapError
from custom_components.meetup.solver import solve
from custom_components.meetup.tile_grid import CAR_CAP, point_tile, tile_bbox, neighbors, distance
from custom_components.meetup.zone_approach import prepare_target
from test_core import xy, osm


@pytest.mark.parametrize('point',[(48.,11.),(-33.,151.),(0.,0.),(84.,170.)])
def test_legacy_xyz_alignment_and_children(point):
    y,x=point_tile(point);s,w,n,e=tile_bbox((y,x))
    assert s<=point[0]<=n and w<=point[1]<=e
    assert point_tile(((s+n)/2,(w+e)/2))==(y,x)
    assert tile_bbox((2*y,2*x),14)[1]==w
    assert tile_bbox((2*y+1,2*x+1),14)[3]==e
    assert tile_bbox((2*y,2*x),14)[2]==n
    assert tile_bbox((2*y+1,2*x+1),14)[0]==s
    assert set(neighbors((y,x)))=={(y+dy,x+dx) for dy in (-1,0,1) for dx in (-1,0,1) if dy or dx}


@pytest.mark.parametrize('tags,forward,backward',[
    ({'highway':'residential'},30,30),
    ({'highway':'living_street'},7,7),
    ({'highway':'service'},20,20),
    ({'highway':'track'},15,15),
    ({'highway':'motorway'},160,160),
    ({'highway':'motorway','maxspeed':'none'},160,160),
    ({'highway':'primary','maxspeed':'50 mph'},80.4672,80.4672),
    ({'highway':'motorway','maxspeed':'200'},CAR_CAP*3.6,CAR_CAP*3.6),
    ({'highway':'residential','maxspeed':'30','maxspeed:backward':'20'},30,20),
    ({'highway':'primary','maxspeed':'de:urban'},50,50),
    ({'highway':'primary','maxspeed':'de:rural'},100,100),
])
def test_legacy_speed_units_and_direction(tags,forward,backward):
    assert speed(tags,True)*3.6==pytest.approx(forward)
    assert speed(tags,False)*3.6==pytest.approx(backward)


@pytest.mark.parametrize('tags,walking,car',[
    ({'highway':'residential','oneway':'yes'},FWD|BWD,FWD),
    ({'highway':'residential','oneway':'-1'},FWD|BWD,BWD),
    ({'highway':'residential','oneway:foot':'-1'},BWD,FWD|BWD),
    ({'highway':'motorway_link','oneway':'no'},0,FWD|BWD),
    ({'highway':'residential','oneway':'yes','oneway:vehicle':'no'},FWD|BWD,FWD|BWD),
    ({'highway':'path','foot:conditional':'no @ (sunset-sunrise)'},FWD|BWD,0),
    ({'highway':'footway','oneway:foot':'reversible'},0,0),
    ({'highway':'path','foot':'no','foot:forward':'yes'},FWD,0),
    ({'highway':'service','access':'private','motorcar':'yes'},0,FWD|BWD),
    ({'highway':'residential','access':'unknown'},0,0),
    ({'highway':'residential','access:conditional':'no @ (Mo-Fr)'},FWD|BWD,FWD|BWD),
    ({'highway':'residential','motor_vehicle:conditional':'no @ (Mo-Fr)'},FWD|BWD,FWD|BWD),
    ({'highway':'residential','vehicle:forward:conditional':'no @ (Mo-Fr)'},FWD|BWD,FWD|BWD),
    ({'highway':'residential','oneway:conditional':'yes @ (Mo-Fr)'},FWD|BWD,FWD|BWD),
    ({'highway':'residential','oneway':'yes','oneway:conditional':'no @ (Su)'},FWD|BWD,FWD),
    ({'highway':'residential','access':'private','access:conditional':'yes @ (Su)'},0,0),
    ({'highway':'residential','motorroad':'yes','foot':'yes'},0,FWD|BWD),
    ({'highway':'motorway','foot':'yes'},0,FWD),
    ({'highway':'motorway_link','foot':'yes'},0,FWD),
    ({'highway':'trunk','foot':'yes'},FWD|BWD,FWD|BWD),
    ({'highway':'service','service':'driveway'},FWD|BWD,0),
    ({'highway':'service','service':'driveway','motorcar':'yes'},FWD|BWD,FWD|BWD),
])
def test_legacy_compiled_access_and_directions(tags,walking,car):
    n=compile_network(osm([xy(0),xy(100)],[((1,2),tags)]))
    assert (n.walk.edge_flags[0] if n.walk.edge_flags else 0)==walking
    actual=0
    for f in n.car.arc_flags:actual|=FWD if f&FWD else BWD
    assert actual==car


def test_legacy_strict_car_ignores_footway_and_private_vehicle_road():
    pts=[(0.,0.),(0.,.002),(.0002,0.),(.0002,.002),(.0001,0.),(.0001,.002)]
    n=compile_network(osm(pts,[((1,2),{'highway':'footway'}),((3,4),{}),((5,6),{'motor_vehicle':'private'})]))
    p=(0.,.001);g=ConnectorGuard(n)
    car=make_source(n,g,p,'car',1.,100.)
    assert n.car.edge_way[car.roots[0].edge]==101
    assert car.roots[0].meters>20 and car.roots[0].seconds==0
    assert safe_walk(n,g,p,100.)[0].meters<.001


def test_legacy_motorway_crossing_rejected_but_bridge_routable():
    pts=[(-.001,0.),(.001,0.),(-.001,.0001),(.001,.0001),(-.001,-.0004),(.001,-.0004)]
    n=compile_network(osm(pts,[((1,2),{'highway':'motorway'}),((3,4),{'highway':'footway'}),((5,6),{'highway':'footway'})]))
    g=ConnectorGuard(n);p=(0.,-.00005)
    roots=safe_walk(n,g,p,100.)
    assert roots and all(n.walk.edge_way[a.edge]==102 for a in roots)
    assert roots[0].meters>30
    assert not safe_walk(n,g,p,20.)
    pts=pts[:2]+[(0.,-.001),(0.,.001)]
    n=compile_network(osm(pts,[((1,2),{'highway':'motorway'}),((3,4),{'highway':'footway','bridge':'yes','layer':'1'})]))
    s=tuple(make_source(n,ConnectorGuard(n),p,'walking',1.,1.) for p in pts[2:])
    r=solve(n,s);assert r and r.seconds>100


def test_legacy_fence_paid_connectors_and_uncertified_target_fallback():
    pts=[(-.001,0.),(.001,0.),(-.001,.0001),(.001,.0001)]
    n=compile_network(osm(pts,[((1,2),{'highway':'','barrier':'fence'}),((3,4),{})]))
    g=ConnectorGuard(n);p=(0.,-.00005)
    assert not safe_walk(n,g,p,100.) and not safe_stops(n,g,p,100.)
    with pytest.raises(SnapError):make_source(n,g,p,'taxi',1.,100.)
    goal=prepare_target(n,g,p,100.)
    # V2 intentionally offers a labelled, paid last-resort estimate.
    assert goal.air_fallback


def test_legacy_locked_gate_blocks_traversal():
    pts=[(0.,-.001),(0.,0.),(0.,.001)]
    data=osm(pts,[((1,2,3),{})]);data[1]['tags']={'barrier':'gate','locked':'yes','foot':'yes','motorcar':'yes'}
    n=compile_network(data)
    # V2 preserves each legal approach but splits the blocked vertex.
    assert len(n.car.component_lengths)==2
    assert len(set(n.car.gps_components))==2
    assert not n.walk.edge_len or solve(n,tuple(make_source(n,ConnectorGuard(n),p,'walking',1.,100.) for p in (pts[0],pts[2]))) is None


def test_legacy_osm_access_and_bridge_topology():
    n=compile_network(osm([(0.,i*.001) for i in range(5)],[
        ((1,2),{'highway':'footway'}),((2,3),{'foot':'no'}),
        ((3,4),{'highway':'service','access':'private','foot':'yes','oneway:foot':'yes'}),
        ((4,5),{'highway':'motorway'})]))
    assert len(n.walk.edge_len)==2
    assert list(n.walk.edge_flags)==[FWD|BWD,FWD]
    for a,f in enumerate(n.car.arc_flags):
        if n.car.edge_way[n.car.arc_edge[a]]==103:assert not f&STOP


def test_legacy_blocked_projection_can_use_guarded_endpoint():
    pts=[(-.0001,0.),(.0001,0.),(-.001,.0001),(.001,.0001)]
    n=compile_network(osm(pts,[((1,2),{'highway':'','barrier':'fence'}),((3,4),{'highway':'footway'})]))
    g=ConnectorGuard(n);p=(0.,-.0001)
    assert not safe_walk(n,g,p,100.)
    candidates=safe_walk(n,g,p,150.)
    assert {a.fraction for a in candidates}=={0.,1.}
    assert all(a.meters>100 and g.permits(p,a.point) for a in candidates)
    assert safe_walk(n,g,p,150.,nearest_only=True)==candidates[:1]
    source=make_source(n,g,p,'walking',1.,150.)
    assert source.roots[0].seconds==pytest.approx(candidates[0].meters)


def test_legacy_disconnected_nearest_start_requires_recovery_before_relocation():
    # Original 0332 fixture: short dead-end and longer parallel road.
    from dataclasses import replace
    from custom_components.meetup.snapping import strict_car
    pts=[(48,11),(48,11.000336003298601),(48.00035972814549,11),(48.00035972814549,11.005376052777608)]
    n=compile_network(osm(pts,[((1,2),{}),((3,4),{'maxspeed':'36'})]))
    g=ConnectorGuard(n);source=make_source(n,g,pts[0],'car',1.,100.,0.)
    assert n.car.edge_way[source.roots[0].edge]==100
    assert source.roots[0].seconds==0 and source.roots[0].meters<1e-5
    target=prepare_target(n,g,pts[3],100.)
    assert solve(n,(source,),target) is None
    recovered=strict_car(n,pts[0],100.,100.,tried={source.roots[0].edge})
    assert n.car.edge_way[recovered.roots[0].edge]==101
    assert recovered.roots[0].seconds==0 and recovered.position_assumption_uncertain
    assert 39<recovered.roots[0].meters<41
    assert distance(recovered.roots[0].point,pts[2])<1e-3
    result=solve(n,(replace(recovered,walking_mps=source.walking_mps),),target)
    assert result and result.seconds==pytest.approx(distance(pts[2],pts[3])/10,abs=1e-4)


@pytest.mark.parametrize('barrier',['gate','lift_gate','swing_gate','sliding_gate','sally_port',
    'chain','block','log','debris','bus_trap','spikes','bollard','cycle_barrier','stile','kissing_gate'])
def test_walk_barrier_blocklist_preserves_car_topology(barrier):
    tags={'barrier':barrier}
    assert not blocked_node(tags,'walk') and blocked_node(tags,'car')
    points=[xy(0),xy(100),xy(200)]
    data=osm(points,[((1,2,3),{})]);data[1]['tags']=tags
    network=compile_network(data)
    assert network.walk.edge_v[0]==network.walk.edge_u[1]
    assert len(set(network.car.gps_components))==2
    sources=tuple(make_source(network,ConnectorGuard(network),p,'walking',1.,1.) for p in (points[0],points[2]))
    route=solve(network,sources)
    assert route is not None and route.seconds==pytest.approx(100.,abs=.001)


@pytest.mark.parametrize('tags',[
    {'locked':'yes'}, {'locked':'yes','foot':'yes'}, {'foot':'no'}, {'access':'private'}, {'access':'no'}])
def test_walk_gate_respects_explicit_restrictions(tags):
    tags={'barrier':'gate',**tags}
    assert blocked_node(tags,'walk')
    points=[xy(0),xy(100),xy(200)]
    data=osm(points,[((1,2,3),{})]);data[1]['tags']=tags
    network=compile_network(data)
    assert network.walk.edge_v[0]!=network.walk.edge_u[1]


@pytest.mark.parametrize('barrier',['wall','fence','hedge','guard_rail','retaining_wall','jersey_barrier','city_wall','ditch'])
def test_hard_barrier_still_blocks_both_modes(barrier):
    assert blocked_node({'barrier':barrier,'foot':'yes','motorcar':'yes'},'walk')
    assert blocked_node({'barrier':barrier,'foot':'yes','motorcar':'yes'},'car')


@pytest.mark.parametrize('tags,blocked',[
    ({},False), ({'locked':'yes'},False),
    ({'barrier':'gate','motorcar':'yes'},False),
    ({'barrier':'gate','motor_vehicle':'yes'},False),
    ({'barrier':'gate','motorcar':'no','access':'yes'},True),
    ({'barrier':'gate','locked':'yes','motorcar':'yes'},True),
    ({'barrier':'chain','motorcar':'yes'},True),
    ({'barrier':'block','motorcar':'yes'},True),
    ({'barrier':'kerb','kerb':'raised'},True),
    ({'barrier':'kerb','kerb':'raised','motorcar':'yes'},False),
    ({'barrier':'entrance','access':'private'},True),
    *[({'barrier':b},False) for b in ('entrance','cattle_grid','kerb','toll_booth','border_control')],
])
def test_car_barrier_allowlist_unchanged(tags,blocked):
    assert blocked_node(tags,'car')==blocked
