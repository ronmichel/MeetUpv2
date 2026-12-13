from math import isclose,inf
import pytest
from custom_components.meetup.tile_grid import destination,distance,interpolate,Coverage,point_tile
from custom_components.meetup.csr_graph import compile_network,STOP
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.snapping import make_source
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.solver import solve
from custom_components.meetup.traffic.matching import Observation,TrafficCostView
from custom_components.meetup.csr_overlay import TransferOverlay

BASE=(48.1,11.3)

def xy(x,y=0):return destination(destination(BASE,90,x),0,y)

def osm(points,ways,rels=()):
    nodes=[{'type':'node','id':i+1,'lat':p[0],'lon':p[1]} for i,p in enumerate(points)]
    return nodes+[{'type':'way','id':100+i,'nodes':list(ns),'tags':{'highway':'residential',**t}} for i,(ns,t) in enumerate(ways)]+list(rels)

def src(n,p,mode='taxi',radius=10):return make_source(n,ConnectorGuard(n),p,mode,1.4,radius,500.)


def test_walking_continuous_interior_and_fixed():
    a,b=xy(0),xy(100);n=compile_network(osm([a,b],[((1,2),{})]));g=ConnectorGuard(n)
    sources=[src(n,a,'walking'),src(n,b,'walking')]
    r=solve(n,sources);assert r is not None
    assert r.seconds==pytest.approx(100/2/1.4,abs=1e-5)
    assert distance(r.point,interpolate(a,b,.5))<1e-5
    t=prepare_target(n,g,xy(60),5.)
    fixed=solve(n,[sources[0]],t);assert fixed.point==t.point
    assert fixed.seconds==pytest.approx(60/1.4,abs=.001)


def test_taxi_paid_direct_road_without_shared_walkway():
    p=xy(0,4);a,b,c,d=xy(0),xy(120),xy(0,9),xy(120,9)
    n=compile_network(osm([a,b,c,d],[((1,2),{'foot':'no','maxspeed':'36'}),((3,4),{'highway':'footway'})]))
    s=src(n,p,radius=8)
    assert {a.graph for a in s.roots}=={'walk','car'}
    assert s.free_radius==0
    direct=next(a for a in s.roots if a.graph=='car')
    assert direct.seconds==pytest.approx(direct.meters/1.4)
    target=prepare_target(n,ConnectorGuard(n),b,1.)
    r=solve(n,[s],target);assert r.seconds==pytest.approx(4/1.4+12,abs=.001)
    assert r.routes[0].steps[0][0]=='walk'
    assert r.routes[0].steps[-1][0]=='car'


def test_guard_rejects_direct_boarding_across_wall():
    a,b,c,d,p,q=xy(0),xy(100),xy(0,10),xy(100,10),xy(-10,5),xy(110,5)
    n=compile_network(osm([a,b,c,d,p,q],[((1,2),{'foot':'no'}),((3,4),{'highway':'footway'}),((5,6),{'highway':'','barrier':'wall'})]))
    s=src(n,xy(20,8),radius=15)
    assert all(a.graph=='walk' for a in s.roots)
    assert s.free_radius==0


def test_taxi_never_assumes_occupied_vehicle():
    a,b=xy(0),xy(100);n=compile_network(osm([a,b],[((1,2),{'highway':'motorway'})]))
    from custom_components.meetup.snapping import SnapError
    with pytest.raises(SnapError):src(n,a)
    with pytest.raises(SnapError):src(n,xy(0,30),radius=10)
    assert src(n,a,'car').roots[0].seconds==0
    n=compile_network(osm([xy(0,40),xy(100,40)],[((1,2),{'foot':'no'})]))
    s=src(n,a,radius=100);assert s.roots[0].seconds==pytest.approx(40/1.4)
    assert s.free_radius==0 and all(r.seconds>0 for r in s.roots)


def test_strict_car_nearest_component_and_uncharged():
    a,b,c,d=xy(0),xy(10),xy(0,40),xy(300,40)
    n=compile_network(osm([a,b,c,d],[((1,2),{}),((3,4),{})]))
    s=src(n,a,'car',10)
    assert n.car.edge_way[s.roots[0].edge]==100
    assert s.roots[0].seconds==0 and not s.recovered
    # Two cars on the same small component can meet without any recovery.
    other=src(n,b,'car',10)
    assert n.car.edge_way[other.roots[0].edge]==100
    result=solve(n,(s,other))
    assert result is not None and distance(result.point,interpolate(a,b,.5))<.001


def test_oneway_and_precompiled_no_turn():
    a,b,c,d=xy(0),xy(100),xy(200),xy(100,100)
    rel={'type':'relation','id':1,'tags':{'type':'restriction','restriction':'no_straight_on'},'members':[{'type':'way','role':'from','ref':100},{'type':'node','role':'via','ref':2},{'type':'way','role':'to','ref':101}]}
    n=compile_network(osm([a,b,c,d],[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((2,4),{})],[rel]))
    assert all(n.car.edge_way[n.car.arc_edge[x]]!=101 for x in n.car.turns(0))
    assert len(tuple(n.car.arcs(0)))==1


def test_egress_two_phase_and_grid_equivalence():
    points=[xy(-600),xy(-100),xy(0),xy(100),xy(600),xy(0,500)]
    n=compile_network(osm(points,[((1,2),{'maxspeed':'36'}),((2,3,4,6),{'highway':'footway'}),((5,4),{'maxspeed':'36'})]))
    sources=[src(n,points[0]),src(n,points[4])]
    a=solve(n,sources);b=solve(n,sources,use_grid=False,geometric=False)
    assert a and b and a.seconds==pytest.approx(b.seconds,abs=1e-7)
    assert a.settled_phase2>0
    assert a.seconds<200
    assert all(any(s[0]=='car' for s in r.steps) for r in a.routes)
    assert all(r.steps[-1][0]=='walk' for r in a.routes)


def test_traffic_views_unknown_unmonitored_and_tiny_closure():
    a,b=xy(0),xy(100);n=compile_network(osm([a,b],[((1,2),{'oneway':'yes'})]));c=n.car
    assert TrafficCostView(c,{},'nominal').cost(0)==c.arc_base_time[0]
    assert TrafficCostView(c,{},'upper').cost(0)==inf
    o=Observation('unmonitored',1,1,1);assert TrafficCostView(c,{0:o},'upper').complete([0])
    o=Observation('vector',1,1,1,((.5,.50000000001,inf,inf,inf),))
    v=TrafficCostView(c,{0:o},'nominal');overlay=TransferOverlay(n,(),v.pieces)
    pieces=overlay.arc_pieces[0]
    assert len(pieces)==3 and overlay.arc_cost(pieces[1],v)==inf
    assert overlay.network.car is c
    target=prepare_target(n,ConnectorGuard(n),b,1.)
    r=solve(n,[src(n,a,'car')],target,cost_views=[v]);assert r is not None
    assert r.seconds==pytest.approx(50/(30/3.6)+50/1.4,abs=.001)
    assert r.routes[0].steps[-1][0]=='walk'

def test_real_osm_kerb_destination_area_motorroad():
    data=osm([xy(0),xy(100),xy(200),xy(100,50)],
             [((1,2,3),{'access':'destination','maxspeed':'50 km/h'}),
              ((2,4),{'motorroad':'yes','maxspeed':'DE:rural'}),
              ((1,2,4,1),{'highway':'pedestrian','area':'yes'})])
    data[1]['tags']={'barrier':'kerb','kerb':'lowered'}
    n=compile_network(data)
    assert n.clean and len(n.walk.edge_len)==5 and len(n.car.edge_len)==3
    assert n.car.arc_base_time[0]==pytest.approx(100/(50/3.6))
    assert all(not n.car.arc_flags[a]&STOP for a in n.car.arcs(2))
    assert any(n.car.arc_edge[b]==1 for b in n.car.turns(0))


def test_motorcar_restriction_and_local_via_way():
    data=osm([xy(0),xy(100),xy(200),xy(300),xy(200,100)],
             [((1,2,3),{}),((3,4),{}),((3,5),{})])
    def relation(via):
        return {'type':'relation','id':1,'tags':{'type':'restriction:motorcar','restriction:motorcar':'no_straight_on'},
                'members':[{'type':'way','role':'from','ref':100},via,{'type':'way','role':'to','ref':101}]}
    n=compile_network(data+[relation({'type':'node','role':'via','ref':3})])
    assert n.clean and any(n.car.arc_edge[b]==1 for b in n.car.turns(0))
    assert all(n.car.edge_way[n.car.arc_edge[b]]!=101 for b in n.car.turns(2))
    n=compile_network(data+[relation({'type':'way','role':'via','ref':101})])
    assert n.clean and 'unsupported_restriction' in n.issues
    assert any(n.car.arc_edge[b]==1 for b in n.car.turns(0))

def test_taxi_connector_is_paid_and_direct_stop_is_within_radius():
    a,b=xy(0),xy(200)
    n=compile_network(osm([a,b,xy(0,40),xy(200,40)],[((1,2),{'foot':'no'}),((3,4),{'highway':'footway'})]))
    p=xy(20,30)
    taxi=src(n,p,'taxi',100)
    assert {a.graph for a in taxi.roots}=={'walk'}
    assert all(a.meters<=100 for a in taxi.roots)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    p=xy(20,9);t=prepare_target(n,ConnectorGuard(n),b,1.)
    taxi=src(n,p,'taxi',100);car=src(n,p,'car',100)
    assert all(r.seconds==pytest.approx(r.meters/1.4) for r in taxi.roots)
    assert taxi.free_radius==0
    tr=solve(n,[taxi],t);cr=solve(n,[car],t)
    assert tr.seconds==pytest.approx(cr.seconds+9/1.4,abs=.001)
    assert tr.routes[0].steps[0][0]=='walk'


def test_no_u_turn_between_distinct_ways():
    rel={'type':'relation','id':1,'tags':{'type':'restriction','restriction':'no_u_turn'},'members':[{'type':'way','role':'from','ref':100},{'type':'node','role':'via','ref':2},{'type':'way','role':'to','ref':101}]}
    n=compile_network(osm([xy(0),xy(100),xy(0,5),xy(200)],[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((2,4),{'oneway':'yes'})],[rel]))
    assert tuple(n.car.turns(0))==(2,)


def test_strict_car_drives_to_closest_stop_even_if_walking_is_faster():
    a,b,c,d=xy(0),xy(0,1000),xy(50,1000),xy(50)
    # The final road is close in walking distance but has a slow detour.
    n=compile_network(osm([a,b,c,d],[((1,2,3,4),{'maxspeed':'10','oneway':'yes'}),((1,4),{'highway':'footway'})]))
    target=prepare_target(n,ConnectorGuard(n),d,100.)
    car=src(n,a,'car',1.)
    r=solve(n,[car],target)
    assert r and r.seconds>500
    assert all(step[0]!='walk' for step in r.routes[0].steps)
    taxi=solve(n,[src(n,a,'taxi',1.)],target)
    assert taxi and taxi.seconds<40


def test_strict_car_upstream_closure_resumes_reverse_walk():
    a,b,c,d=xy(0),xy(100),xy(200),xy(300)
    n=compile_network(osm([a,b,c,d],[((1,2,3,4),{'oneway':'yes','maxspeed':'36'})]))
    target=prepare_target(n,ConnectorGuard(n),d,10.)
    view=TrafficCostView(n.car,{1:Observation('closed',inf,inf,inf)},'nominal')
    r=solve(n,[src(n,a,'car',1.)],target,cost_views=[view])
    assert r and r.seconds==pytest.approx(10+200/1.4,abs=.001)
    assert sum(x[3] for x in r.routes[0].steps if x[0]=='car')==pytest.approx(100.)
    assert sum(x[3] for x in r.routes[0].steps if x[0]=='walk')==pytest.approx(200.)


def test_target_air_fallback_charges_distance_and_does_not_certify():
    a,b,p=xy(0),xy(100),xy(100,800)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    t=prepare_target(n,ConnectorGuard(n),p,10.,zone=True,recovery=50.)
    assert t.air_fallback and t.walk[0].meters==pytest.approx(800.,abs=.01)
    r=solve(n,[src(n,a,'car',1.)],t)
    assert r and r.seconds==pytest.approx(10+800/1.4,abs=.01)
    from custom_components.meetup.bounds import OpenIndex,proof
    coverage=Coverage(frozenset({point_tile(a),point_tile(p)}))
    meta=proof(n,OpenIndex.build(n,coverage),[src(n,a,'car',1.)],t,r,coverage,(1.,),.1)
    assert not meta['target_snap_sealed'] and not meta['within_tolerance']


def test_foot_no_direct_target_connector_is_charged():
    a,b,c,d,p=xy(0),xy(100),xy(0,30),xy(100,30),xy(100,4)
    n=compile_network(osm([a,b,c,d],[((1,2),{'foot':'no','maxspeed':'36'}),((3,4),{'highway':'footway'})]))
    target=prepare_target(n,ConnectorGuard(n),p,40.)
    r=solve(n,[src(n,a,'car',1.)],target)
    assert r and r.seconds==pytest.approx(10+4/1.4,abs=.001)
    assert r.routes[0].steps[-1][0]=='walk'


def test_large_closure_pocket_reuses_failed_forward_labels():
    pts=[xy(i*3) for i in range(525)]
    n=compile_network(osm(pts,[(tuple(range(1,len(pts)+1)),{'oneway':'yes','maxspeed':'36'})]))
    t=prepare_target(n,ConnectorGuard(n),pts[-1],1.)
    view=TrafficCostView(n.car,{1:Observation('closed',inf,inf,inf)},'nominal')
    r=solve(n,[src(n,pts[0],'car',1.)],t,cost_views=[view])
    assert r and r.seconds==pytest.approx(.3+(len(pts)-2)*3/1.4,abs=.01)
    assert sum(step[3] for step in r.routes[0].steps if step[0]=='car')==pytest.approx(3.,abs=.001)

def test_taxi_cannot_snap_through_wall():
    from custom_components.meetup.snapping import SnapError
    a,b,p,q=xy(0),xy(100),xy(-10,5),xy(110,5)
    n=compile_network(osm([a,b,p,q],[((1,2),{'foot':'no'}),((3,4),{'highway':'','barrier':'wall'})]))
    with pytest.raises(SnapError):src(n,xy(20,8),radius=15)


def test_fixed_taxi_does_not_reverse_flood_remote_walk_graph(monkeypatch):
    from custom_components.meetup.zone_approach import TargetSnap
    # Long drive, short mapped walk at the end. Taxi must not request
    # a reverse walking distance at any encountered start/stop.
    points=[xy(i*100) for i in range(101)]+[xy(10000,100)]
    n=compile_network(osm(points,[(tuple(range(1,102)),{'maxspeed':'36'}),((101,102),{'highway':'footway'})]))
    target=prepare_target(n,ConnectorGuard(n),points[-1],1.)
    def forbidden(*args):raise AssertionError('remote reverse walking flood')
    monkeypatch.setattr(TargetSnap,'ensure',forbidden)
    r=solve(n,[src(n,points[0],'taxi',1.)],target,use_potential=False)
    assert r and r.seconds==pytest.approx(1000+100/1.4,abs=.01)
    assert r.routes[0].steps[-1][0]=='walk'


def test_target_direct_radius_near_and_remote_footway():
    # A nearby walk anchor must not admit a 90 m unmapped shortcut.
    p=xy(0);a,b=xy(-100,5),xy(100,5);c,d=xy(-100,90),xy(100,90)
    n=compile_network(osm([a,b,c,d],[((1,2),{'highway':'footway'}),((3,4),{'foot':'no'})]))
    t=prepare_target(n,ConnectorGuard(n),p,100.)
    assert t.walk and not t.parking_cuts
    # If the walk anchor is outside max_snap, a closer guarded stop
    # must remain admissible, even beyond max_snap.
    a,b=xy(-100,250),xy(100,250);c,d=xy(-100,150),xy(100,150)
    n=compile_network(osm([a,b,c,d],[((1,2),{'highway':'footway'}),((3,4),{'foot':'no'})]))
    t=prepare_target(n,ConnectorGuard(n),p,100.,zone=True,recovery=500.)
    assert t.walk[0].meters==pytest.approx(250.,abs=.01)
    assert t.parking_cuts[0].meters==pytest.approx(150.,abs=.01)


def test_connected_parking_aisle_is_valid_strict_car_target():
    a,b,c=xy(0),xy(200),xy(200,40)
    n=compile_network(osm([a,b,c],[((1,2),{'maxspeed':'36'}),((2,3),{'highway':'service','service':'parking_aisle','maxspeed':'10'})]))
    t=prepare_target(n,ConnectorGuard(n),c,1.)
    r=solve(n,[src(n,a,'car',1.)],t)
    assert r and r.seconds==pytest.approx(20+40/(10/3.6),abs=.01)
    assert sum(step[3] for step in r.routes[0].steps if step[0]=='walk')<.001


def test_target_direct_radius_between_25_and_max_snap():
    p=xy(0);a,b=xy(-100,60),xy(100,60);c,d=xy(-100,40),xy(100,40)
    n=compile_network(osm([a,b,c,d],[((1,2),{'highway':'footway'}),((3,4),{'foot':'no'})]))
    t=prepare_target(n,ConnectorGuard(n),p,100.)
    assert t.walk[0].meters==pytest.approx(60.,abs=.01)
    assert t.parking_cuts[0].meters==pytest.approx(40.,abs=.01)
    r=solve(n,[src(n,c,'car',1.)],t)
    assert r and r.seconds==pytest.approx(100/(30/3.6)+40/1.4,abs=.01)


def test_directional_access_and_locked_barrier():
    from custom_components.meetup.csr_graph import FWD,BWD
    points=[xy(0),xy(100),xy(200),xy(300)]
    n=compile_network(osm(points,[((1,2),{'foot:forward':'no','oneway:motorcar':'-1'}),
                                   ((2,3),{'highway':'track'}),((3,4),{'highway':'cycleway','foot':'yes'})]))
    assert n.walk.edge_flags[0]==BWD
    assert len(n.car.arc_edge)==1 and not n.car.arc_flags[0]&FWD
    data=osm(points[:3],[((1,2,3),{})]);data[1]['tags']={'barrier':'gate','locked':'yes','foot':'yes'}
    n=compile_network(data)
    assert n.walk.edge_v[0]!=n.walk.edge_u[1]


def test_incremental_csr_and_walk_routes_match_cold():
    from custom_components.meetup.prepared import encode,decode
    from custom_components.meetup.bounds import OpenIndex
    points=[xy(0),xy(100,100),xy(200),xy(100)]
    raw=osm(points,[((1,2,3),{}),((1,4,3),{})])
    base=raw[:3]+[raw[4]]
    n=compile_network(base)
    starts=[src(n,xy(40,40),'walking',1.),src(n,xy(160,40),'walking',1.)]
    before=solve(n,starts);assert before
    # Stable old identities and a new connection between the old endpoints.
    extended=compile_network([raw[3],raw[5]],n)
    cold=compile_network(raw)
    assert extended.walk.osm_id[:len(n.walk.osm_id)]==n.walk.osm_id
    assert extended.car.arc_base_time[:len(n.car.arc_base_time)]==n.car.arc_base_time
    for p in points:
        assert sorted((e,round(d,6)) for e,_,_,d in extended.walk_index.radius(p,1000))==sorted((e,round(d,6)) for e,_,_,d in cold.walk_index.radius(p,1000))
    resumed=solve(extended,starts);fresh=solve(cold,starts)
    assert resumed.seconds==pytest.approx(fresh.seconds,abs=1e-7)
    restored=decode(encode(extended,b'v'*32),b'v'*32)
    assert solve(restored,starts).seconds==pytest.approx(fresh.seconds,abs=1e-7)
    coverage=Coverage(frozenset({point_tile(points[0])}))
    assert OpenIndex.build(extended,coverage,(n,OpenIndex.build(n,coverage)))==OpenIndex.build(extended,coverage)


def test_taxi_uses_one_geographic_pedestrian_anchor():
    points=[xy(0),xy(100),xy(0,5),xy(100,5)]
    n=compile_network(osm(points,[((1,2),{'highway':'footway'}),((3,4),{'highway':'footway'})]))
    g=ConnectorGuard(n);target=prepare_target(n,g,points[3],10.,taxi=True)
    s=src(n,points[0],'taxi',10.)
    assert len(s.roots)==len(target.walk)==1
    assert target==prepare_target(n,g,points[3],10.)
    assert solve(n,[s],target) is None


def test_two_sided_attachment_bound_uses_suffix_cost():
    from custom_components.meetup.bounds import attachment_pair_lower
    a,b=xy(0),xy(1000)
    assert attachment_pair_lower([(a,20.)],[(b,40.)],10.,500.)==pytest.approx(160.,abs=.01)
    assert attachment_pair_lower([(a,20.)],[],10.,500.)==500.


def test_append_new_turn_rows_and_components_with_later_restriction():
    points=[xy(0),xy(100),xy(200),xy(100,100)]
    raw=osm(points,[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((2,4),{'oneway':'yes'})])
    base=compile_network(raw[:4]+[raw[4],raw[6]])
    grown=compile_network([raw[5]],base)
    cold=compile_network(raw)
    def topology(n):
        c=n.car
        key=lambda a:(c.edge_way[c.arc_edge[a]],c.osm_id[c.arc_u[a]],c.osm_id[c.arc_v[a]])
        return {key(a):{key(b) for b in c.turns(a)} for a in range(len(c.arc_edge))}
    assert topology(grown)==topology(cold)
    assert grown.car.component_lengths==pytest.approx(cold.car.component_lengths)
    rel={'type':'relation','id':7,'tags':{'type':'restriction:vehicle','restriction:vehicle':'no_straight_on'},'members':[{'type':'way','role':'from','ref':100},{'type':'node','role':'via','ref':2},{'type':'way','role':'to','ref':101}]}
    assert topology(compile_network([rel],grown))==topology(compile_network(raw+[rel]))


@pytest.mark.parametrize('meters,boarding',[(0.,True),(9.9,True),(10.1,False),(15.,False)])
def test_taxi_near_road_access_is_paid_and_bounded(meters,boarding):
    a,b=xy(0),xy(100);p=xy(0,meters)
    n=compile_network(osm([a,b,p,xy(100,meters)],[((1,2),{'foot':'no'}),((3,4),{'highway':'footway'})]))
    taxi=src(n,p,'taxi',100.)
    direct=[a for a in taxi.roots if a.graph=='car']
    assert bool(direct)==boarding
    assert all(a.seconds==pytest.approx(a.meters/1.4) for a in direct)
    assert taxi.free_radius==0
    assert all(a.graph=='walk' for a in src(n,p,'walking',100.).roots)


def test_incremental_cross_edges_and_empty_bvh_share_match_cold():
    a,b,c,d=xy(0),xy(100),xy(200),xy(300)
    raw=osm([a,b,c,d],[((1,2),{}),((2,3),{'highway':'footway'}),((3,4),{})])
    base=compile_network(raw[:4]+[raw[4]])
    walk_only=compile_network([raw[5]],base)
    assert walk_only.car_index.lo is base.car_index.lo
    grown=compile_network([raw[6]],walk_only)
    cold=compile_network(raw)
    assert grown.car_to_walk_edge==cold.car_to_walk_edge
    assert grown.car_to_walk_same_dir==cold.car_to_walk_same_dir
    assert grown.walk_to_car_node==cold.walk_to_car_node
    for mode in ('walking','car','taxi'):
        g=ConnectorGuard(grown);target=prepare_target(grown,g,b,1.,taxi=mode=='taxi')
        r=solve(grown,[src(grown,a,mode,1.)],target)
        ref=solve(cold,[src(cold,a,mode,1.)],prepare_target(cold,ConnectorGuard(cold),b,1.,taxi=mode=='taxi'))
        assert r.seconds==pytest.approx(ref.seconds)


def test_reverse_potential_horizon_preserves_all_smaller_costs():
    from custom_components.meetup.solver import fixed_potential
    a,b,c=xy(0),xy(100),xy(200)
    n=compile_network(osm([a,b,c],[((1,2,3),{'maxspeed':'36'})]))
    target=prepare_target(n,ConnectorGuard(n),c,1.)
    overlay=TransferOverlay(n,target.attachments)
    full=fixed_potential(overlay,target,1.4)
    limited=fixed_potential(overlay,target,1.4,horizon=15.)
    for kind in ('walk','car'):
        for i in range(overlay.node_count(kind)):
            assert limited(kind,i)==pytest.approx(min(15.,full(kind,i)))


def test_closed_walk_domain_bounds_continuous_meeting_and_open_fallback():
    from custom_components.meetup.bounds import OpenIndex,closed_walk_lower,physical_lower
    from dataclasses import replace
    points=[xy(0),xy(20),xy(1000)]
    n=compile_network(osm(points,[((1,2),{'highway':'footway'}),((2,3),{'foot':'no'})]))
    starts=(src(n,points[0],'walking',1.),src(n,points[2],'car',1.))
    keys=frozenset(point_tile(p) for p in points)
    # Include adjacent cells to keep the fixture well away from seams.
    coverage=Coverage(frozenset((y+i,x+j) for y,x in keys for i in (-1,0,1) for j in (-1,0,1)))
    index=OpenIndex.build(n,coverage);free=(0.,0.)
    lower=closed_walk_lower(n,index,starts,coverage,free)
    assert lower>physical_lower(starts,free_radii=free)
    result=solve(n,starts)
    assert result is not None and lower<=result.seconds+1e-7
    assert closed_walk_lower(n,replace(index,walk=(0,)),starts,coverage,free)==0.


@pytest.mark.parametrize('mode',['walking','car'])
def test_free_forward_labels_reused_for_map_exit(mode):
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import first_exit_lower
    points=[xy(0),xy(100),xy(200)]
    n=compile_network(osm(points,[((1,2,3),{})]))
    starts=tuple(src(n,p,mode,1.) for p in (xy(40),xy(160)))
    index=OpenIndex((0,2),(0,2))
    result=solve(n,starts,proof_index=index)
    assert result and all(v is not None for v in result.forward[-1])
    cold=first_exit_lower(n,index,starts,None,result.seconds)
    reused=first_exit_lower(n,index,starts,None,result.seconds,max_visits=0,forward=result.forward)
    assert reused==pytest.approx(cold,abs=1e-7)
    # A different graph generation or open set cannot use the snapshot.
    other=OpenIndex((1,),(1,))
    assert first_exit_lower(n,other,starts,None,result.seconds,max_visits=0,forward=result.forward)==first_exit_lower(n,other,starts,None,result.seconds,max_visits=0)


@pytest.mark.parametrize('mode',['car','taxi'])
@pytest.mark.parametrize('fixed',[False,True])
def test_incremental_ride_routes_match_cold_after_shortcut(mode,fixed):
    points=[xy(0),xy(50),xy(100,180),xy(150),xy(200)]
    raw=osm(points,[((1,2,3,4,5),{}),((2,4),{})])
    base=compile_network(raw[:-1]);starts=tuple(src(base,p,mode,1.) for p in (points[:1] if fixed else (points[0],points[-1])))
    goal=prepare_target(base,ConnectorGuard(base),points[-1],1.,taxi=mode=='taxi') if fixed else None
    before=solve(base,starts,goal);assert before
    extended=compile_network(raw[-1:],base);cold=compile_network(raw)
    resumed=solve(extended,starts,goal);fresh=solve(cold,starts,goal)
    assert resumed and fresh
    assert resumed.seconds==pytest.approx(fresh.seconds,abs=1e-7)
    assert resumed.seconds<before.seconds
    assert resumed.individual_seconds==pytest.approx(fresh.individual_seconds,abs=1e-7)
    # A newly imported restriction must change legal routing identically to a full rebuild.
    rel={'type':'relation','id':7,'tags':{'type':'restriction','restriction':'no_left_turn'},'members':[{'type':'way','role':'from','ref':100},{'type':'node','role':'via','ref':2},{'type':'way','role':'to','ref':101}]}
    updated=compile_network([rel],extended);reference=compile_network([*raw,rel])
    a=solve(updated,starts,goal);b=solve(reference,starts,goal)
    assert (a is None)==(b is None)
    if a:assert a.seconds==pytest.approx(b.seconds,abs=1e-7)


def test_continuous_taxi_junction_limit_is_lower_only():
    from custom_components.meetup.solver import continuous_relaxation
    from custom_components.meetup.bounds import OpenIndex,proof
    p=[xy(-100),xy(0),xy(1000),xy(1100)]
    n=compile_network(osm(p,[((1,2),{'oneway':'yes'}),((2,3),{'highway':'motorway','oneway':'yes'}),((3,4),{'oneway':'yes'})]))
    starts=(src(n,p[1],'taxi',1.),);goal=prepare_target(n,ConnectorGuard(n),p[3],1.,taxi=True)
    finite=solve(n,starts,goal);assert finite
    lower=continuous_relaxation(n,starts,goal,finite)
    assert lower and lower.seconds<finite.seconds-10.
    reference=solve(n,starts,goal,_proof_boarding=True,reuse=False)
    assert reference and lower.seconds==pytest.approx(reference.seconds,abs=1e-7)
    assert solve(n,starts,goal).seconds==pytest.approx(finite.seconds)
    keys=frozenset(point_tile(x) for x in p)
    coverage=Coverage(frozenset((y+i,x+j) for y,x in keys for i in (-1,0,1) for j in (-1,0,1)))
    meta=proof(n,OpenIndex.build(n,coverage),starts,goal,finite,coverage,(1.,),1.)
    assert meta['continuous_loaded_lower_seconds']==pytest.approx(lower.seconds)
    assert meta['conditional_lower_seconds']<=lower.seconds+1e-7
    assert not meta['within_tolerance']


def test_continuous_taxi_regular_edges_need_no_second_solve():
    from custom_components.meetup.solver import continuous_relaxation
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{})]))
    starts=(src(n,a,'taxi'),src(n,b,'taxi'));r=solve(n,starts)
    assert r and continuous_relaxation(n,starts,None,r) is r


def test_walk_horizon_seals_open_component_and_bounds_other_first_exit():
    from custom_components.meetup.bounds import OpenIndex,closed_walk_lower,domain_distance
    p=[xy(0),xy(100),xy(1000)]
    n=compile_network(osm(p,[((1,2,3),{})]))
    starts=(src(n,p[0],'walking',1.),src(n,p[2],'car',1.))
    keys=frozenset(point_tile(x) for x in p)
    coverage=Coverage(frozenset((y+i,x+j) for y,x in keys for i in (-1,0,1) for j in (-1,0,1)))
    index=OpenIndex((n.walk.osm_id.index(3),),(n.car.osm_id.index(3),))
    domains=[]
    closed_walk_lower(n,index,starts,coverage,(0.,0.),horizon=200./starts[0].walking_mps,domains=domains)
    assert domains
    assert 790.<domain_distance(p[2],domains)<=800.+1e-6
    domains.clear()
    closed_walk_lower(n,index,starts,coverage,(0.,0.),horizon=1100.,domains=domains)
    assert not domains


def test_fixed_car_forward_prefix_seeds_open_walking_suffix():
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import first_exit_lower
    p=[xy(0),xy(100),xy(200),xy(100,30)]
    n=compile_network(osm(p,[((1,2,3),{}),((2,4),{'highway':'footway'})]))
    starts=(src(n,p[0],'car',1.),)
    target=prepare_target(n,ConnectorGuard(n),p[2],1.)
    index=OpenIndex((n.walk.osm_id.index(4),),(n.car.osm_id.index(2),))
    r=solve(n,starts,target,proof_index=index,use_potential=False)
    assert r and r.forward[-1][0] is not None
    assert r.forward[-2][0][2]
    cold=first_exit_lower(n,index,starts,target,r.seconds,two_sided=True)
    reused=first_exit_lower(n,index,starts,target,r.seconds,two_sided=True,forward=r.forward)
    assert cold<=reused+1e-6 and reused<=r.seconds+1e-6


def test_physical_certificate_skips_all_optional_boundary_work(monkeypatch):
    from custom_components.meetup import bounds
    p=[xy(0),xy(100)]
    n=compile_network(osm(p,[((1,2),{})]))
    starts=tuple(src(n,q,'walking',1.) for q in p);r=solve(n,starts)
    keys=frozenset(point_tile(x) for x in p)
    coverage=Coverage(frozenset((y+i,x+j) for y,x in keys for i in (-1,0,1) for j in (-1,0,1)))
    index=bounds.OpenIndex.build(n,coverage)
    def forbidden(*args,**kw):raise AssertionError('optional proof should not run')
    monkeypatch.setattr(bounds,'geographic_frontier',forbidden)
    monkeypatch.setattr(bounds,'open_interior_lower',forbidden)
    assert bounds.proof(n,index,starts,None,r,coverage,(1.,1.),1.)['within_tolerance']


def test_nearest_projection_matches_exhaustive_radius():
    from custom_components.meetup.snapping import safe_walk,strict_car
    from custom_components.meetup.csr_graph import GPS
    p=[xy(i*12,j*12) for i in range(10) for j in range(10)]
    ways=[((i+1,i+2),{}) for i in range(100) if i%10<9]+[((i+1,i+11),{}) for i in range(90)]
    n=compile_network(osm(p,ways));g=ConnectorGuard(n)
    for q in (xy(7,8),xy(35,51),xy(85,90),xy(-2,-3)):
        assert safe_walk(n,g,q,20.,nearest_only=True)==safe_walk(n,g,q,20.)[:1]
        rows=[x for x in n.car_index.radius(q,520.) if any(n.car.arc_flags[a]&GPS for a in n.car.arcs(x[0]))]
        for prev in (None,p[23]):
            key=lambda x:(round(x[3],2),distance(x[2],prev),x[3],x[0],x[1]) if prev is not None else (x[3],x[0],x[1])
            e,f,r,d=min(rows,key=key);a=strict_car(n,q,20.,520.,previous=prev).roots[0]
            assert (a.edge,a.fraction,a.point,a.meters)==(e,f,r,d)


def test_fixed_clearance_shortcut_keeps_conditional_proof(monkeypatch):
    from custom_components.meetup import bounds
    from custom_components.meetup.tile_grid import tile_bbox
    key=point_tile(BASE);s,w,n,e=tile_bbox(key)
    a=((s+n)/2,(w+e)/2);b=destination(a,90,120.)
    network=compile_network(osm([a,b],[((1,2),{'maxspeed':'30'})]))
    starts=(src(network,a,'car'),);target=prepare_target(network,ConnectorGuard(network),b,10.)
    result=solve(network,starts,target)
    coverage=Coverage(frozenset({key}));index=bounds.OpenIndex.build(network,coverage)
    assert result
    def forbidden(*args,**kwargs):raise AssertionError('unnecessary geographic sampling')
    monkeypatch.setattr(bounds,'geographic_frontier',forbidden)
    meta=bounds.proof(network,index,starts,target,result,coverage,(20.,),1.)
    assert meta['within_tolerance'] and meta['outside_source_lower_seconds'][0]>result.seconds


def test_fixed_walk_target_field_reused_for_directed_fractional_starts():
    from custom_components.meetup.solver import make_overlay
    from custom_components.meetup.zone_approach import TargetSnap
    p=[xy(0),xy(100),xy(200),xy(100,50)]
    n=compile_network(osm(p,[((1,2,3),{'oneway:foot':'yes'}),((3,4,1),{})]))
    goal=prepare_target(n,ConnectorGuard(n),xy(75),2.)
    for q in (xy(20),xy(90),xy(140),p[3]):
        starts=(src(n,q,'walking',2.),)
        result=solve(n,starts,goal)
        overlay=make_overlay(n,starts,goal,(None,))
        reference=solve(n,starts,goal,_prepared=(overlay,TargetSnap(overlay,goal)))
        assert result and reference
        assert result.seconds==pytest.approx(reference.seconds,abs=1e-6)
        assert result.routes[0].meters==pytest.approx(reference.routes[0].meters,abs=1e-6)
        assert n._walking_target_fields[-1].target==goal
        if q==xy(20):field=n._walking_target_fields[-1]
        else:assert n._walking_target_fields[-1] is field


def test_loaded_fixed_car_speed_heuristic_matches_physical_search():
    from custom_components.meetup.bounds import OpenIndex
    p=[xy(i*20,j*20) for i in range(8) for j in range(8)]
    ways=[((i+1,i+2),{'maxspeed':'30'}) for i in range(64) if i%8<7]+[((i+1,i+9),{'maxspeed':'30'}) for i in range(56)]
    n=compile_network(osm(p,ways));starts=(src(n,p[9],'car'),)
    target=prepare_target(n,ConnectorGuard(n),p[54],5.)
    fast=solve(n,starts,target,proof_index=OpenIndex((),()))
    plain=solve(n,starts,target,geometric=False)
    assert fast and plain
    assert fast.seconds==pytest.approx(plain.seconds,abs=1e-6)
    assert fast.settled_phase1<plain.settled_phase1


def test_overlay_arc_fast_paths_keep_split_costs_and_turns():
    n=compile_network(osm([xy(0),xy(100),xy(200)],[((1,2,3),{})]))
    sources=(src(n,xy(40),'car'),);o=TransferOverlay(n,sources[0].roots)
    for a in range(o.arc_count):
        orig,u,v,l,r,lo,hi=o.arc(a)
        assert o.arc_end(a)==v
        assert o.arc_cost(a)==pytest.approx(n.car.arc_base_time[orig]*(hi-lo))
        view=TrafficCostView(n.car,{orig:Observation('vector',2,2,2)},'nominal')
        assert o.arc_cost(a,view)==pytest.approx(view.cost(orig,lo,hi))


def test_fixed_taxi_reverse_batch_matches_forward_with_paid_fractional_roots():
    from custom_components.meetup.solver import fixed_taxi_batch,make_overlay
    from custom_components.meetup.zone_approach import TargetSnap
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    p=[xy(0),xy(100),xy(200),xy(100,50),xy(200,50)]
    n=compile_network(osm(p,[((1,2,3),{'oneway':'yes','maxspeed':'36'}),((2,4,5,3),{})]))
    goal=prepare_target(n,ConnectorGuard(n),xy(190),20.,taxi=True)
    starts=tuple(src(n,xy(x),'taxi',20.) for x in (10,60,130,180))
    for view in (None,TrafficCostView(n.car,{0:Observation('vector',2,2,2)})):
        overlay=make_overlay(n,starts,goal,(view,)*len(starts))
        field=TargetSnap(overlay,goal)
        expected=[solve(n,(s,),goal,cost_views=(view,),_prepared=(overlay,field)).seconds for s in starts]
        assert fixed_taxi_batch(n,starts,goal,view)==pytest.approx(expected,abs=1e-6)


def test_long_fixed_taxi_reuses_target_potential_after_movement():
    p=[xy(i*100,j*100) for i in range(24) for j in range(24)]
    ways=[((i+1,i+2),{}) for i in range(576) if i%24<23]+[((i+1,i+25),{}) for i in range(552)]
    n=compile_network(osm(p,ways));goal=prepare_target(n,ConnectorGuard(n),p[-1],20.,taxi=True)
    for k in (0,1):
        starts=(src(n,p[k],'taxi'),)
        result=solve(n,starts,goal);reference=solve(n,starts,goal,use_potential=False)
        assert result and reference and result.seconds==pytest.approx(reference.seconds,abs=1e-6)
        field=n._potentials[goal,starts[0].walking_mps]
        if k==0:previous=field
        else:assert field is previous


def test_fixed_car_reverse_field_reused_for_fractional_moved_starts():
    from custom_components.meetup.solver import fixed_car_batch
    p=[xy(0),xy(100),xy(200),xy(300)]
    n=compile_network(osm(p,[((1,2,3,4),{'maxspeed':'36'})]))
    goal=prepare_target(n,ConnectorGuard(n),p[-1],20.)
    for x in (10,30,70):
        starts=(src(n,xy(x),'car'),)
        expected=solve(n,starts,goal).seconds
        assert fixed_car_batch(n,starts,goal)==pytest.approx((expected,),abs=1e-6)
        field=n._car_reverse_fields[0][-1]
        if x==10:previous=field
        else:assert field is previous


def test_fixed_taxi_guided_batch_agrees_with_shared_reverse():
    from custom_components.meetup.solver import fixed_taxi_batch
    p=[xy(i*100,j*100) for i in range(24) for j in range(24)]
    ways=[((i+1,i+2),{}) for i in range(576) if i%24<23]+[((i+1,i+25),{}) for i in range(552)]
    n=compile_network(osm(p,ways));goal=prepare_target(n,ConnectorGuard(n),p[-1],20.,taxi=True)
    starts=tuple(src(n,p[k],'taxi') for k in (0,1,24))
    expected=fixed_taxi_batch(n,starts,goal)
    assert solve(n,starts[:1],goal)
    assert fixed_taxi_batch(n,starts,goal)==pytest.approx(expected,abs=1e-6)


@pytest.mark.parametrize('mode',['walking','car','taxi'])
def test_bounded_route_horizon_is_exact_when_feasible(mode):
    a,b=xy(0),xy(1000)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    sources=[src(n,a,mode,1.),src(n,b,mode,1.)]
    for goal in (None,prepare_target(n,ConnectorGuard(n),xy(400),1.)):
        exact=solve(n,sources,goal,geometric=False,use_grid=False)
        assert exact and solve(n,sources,goal,max_seconds=exact.seconds-.01) is None
        bounded=solve(n,sources,goal,max_seconds=exact.seconds+.01)
        assert bounded and bounded.seconds==pytest.approx(exact.seconds,abs=1e-6)


def test_free_car_node_dominance_preserves_restricted_arrival_and_stop():
    # A shorter incoming arc is not equivalent to an arrival with a legal
    # continuation. The road restriction forces a detour via node 4.
    pts=[xy(0),xy(100),xy(200),xy(100,50),xy(300)]
    rel={'type':'relation','id':1,'tags':{'type':'restriction','restriction':'no_straight_on'},
         'members':[{'type':'way','role':'from','ref':100},{'type':'node','role':'via','ref':2},{'type':'way','role':'to','ref':101}]}
    n=compile_network(osm(pts,[((1,2),{'maxspeed':'36','oneway':'yes'}),
        ((2,3),{'maxspeed':'36','oneway':'yes'}),((1,4,2),{'maxspeed':'36','oneway':'yes'}),
        ((3,5),{'maxspeed':'36','oneway':'yes'})],[rel]))
    sources=[src(n,pts[0],'car',1.),src(n,pts[4],'car',1.)]
    result=solve(n,sources)
    assert result and distance(result.point,pts[4])<1e-5
    assert result.seconds==pytest.approx((distance(pts[0],pts[3])+distance(pts[3],pts[1])+distance(pts[1],pts[2])+distance(pts[2],pts[4]))/10,abs=1e-5)


def test_warm_free_witness_after_small_gps_movement_is_only_an_upper():
    points=[xy(0),xy(1000),xy(1000,1000),xy(0,1000)]
    data=osm(points,[((1,2,3,4,1),{'maxspeed':'36'}),((1,3),{'maxspeed':'30'})])
    for mode in ('walking','car','taxi'):
        n=compile_network(data)
        starts=[src(n,points[0],mode,1.),src(n,points[2],mode,1.)]
        assert solve(n,starts)
        moved=[src(n,interpolate(points[0],points[1],.035),mode,1.),starts[1]]
        actual=solve(n,moved)
        fresh=compile_network(data)
        reference=solve(fresh,moved,geometric=False,use_grid=False)
        assert actual and reference and actual.seconds==pytest.approx(reference.seconds,abs=1e-6)


def test_unrestricted_turn_csr_is_exact_direct_node_adjacency():
    pts=[xy(0),xy(100),xy(200),xy(100,50),xy(100,-50)]
    n=compile_network(osm(pts,[((1,2),{}),((2,3),{'oneway':'yes'}),((4,2),{}),((2,5),{'oneway':'-1'})]))
    c=n.car
    from custom_components.meetup.csr_graph import row
    for a in range(len(c.arc_edge)):
        assert tuple(c.turns(a))==tuple(c.outgoing(c.arc_v[a]))
        assert tuple(c.reverse_turns(a))==tuple(row(c.node_in_offsets,c.node_in_arcs,c.arc_u[a]))

@pytest.mark.parametrize('mode',['walking','car'])
def test_dense_moved_root_matches_fresh_directed_fields(mode):
    p=[xy(i*50,j*50) for i in range(14) for j in range(14)]
    ways=[((i+1,i+2),{'oneway':'yes'} if i%7==3 else {}) for i in range(196) if i%14<13]+[((i+1,i+15),{}) for i in range(182)]
    n=compile_network(osm(p,ways))
    from custom_components.meetup.solver import _simple_free
    for k in (0,1,14,0):
        starts=(src(n,interpolate(p[k],p[k+1],.3),mode,2.),src(n,p[-1],mode,2.))
        for view in ((None,) if mode=='walking' else (None,TrafficCostView(n.car,{0:Observation('vector',2,2,2)}))):
            views=(view,view)
            warm=_simple_free(n,starts,views,None,None,True)
            cold=_simple_free(n,starts,views,None,None,False)
            assert warm and cold and warm.individual_seconds==pytest.approx(cold.individual_seconds,abs=1e-6)
            assert distance(warm.point,cold.point)<1e-4

def test_taxi_moved_source_matches_fresh_with_stable_splits():
    points=[xy(0),xy(500),xy(1000)]
    n=compile_network(osm(points,[((1,2,3),{'maxspeed':'36'})]))
    b=src(n,points[-1],'taxi',10.)
    for x in (-4.,-6.,-2.):
        sources=(src(n,xy(x),'taxi',10.),b)
        warm=solve(n,sources)
        cold=solve(n,sources,reuse=False)
        assert warm and cold and warm.individual_seconds==pytest.approx(cold.individual_seconds,abs=1e-6)


@pytest.mark.parametrize('small_mode',['walking','car','taxi'])
@pytest.mark.parametrize('large_mode',['walking','car','taxi'])
def test_isolation_uses_small_domain_when_other_forward_search_is_incomplete(small_mode,large_mode):
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import make_overlay
    points=[xy(0),xy(30)]+[xy(500+40*i) for i in range(24)]
    n=compile_network(osm(points,[((1,2),{}),(tuple(range(3,len(points)+1)),{})]))
    sources=(src(n,points[0],small_mode),src(n,points[2],large_mode))
    views=(None,None);o=make_overlay(n,sources,None,views);opened=OpenIndex((),())
    roots={(k,o.node(a)) for a in sources[1].roots
           for k in (('access',) if a.graph=='walk' else ('root','stop'))}
    assert o.directed_reach(roots,large_mode,limit=16) is None
    island=o.isolated(sources,views,opened,limit=16)
    assert island is not None and island[0]==0 and island[2]
    assert solve(n,sources) is None


@pytest.mark.parametrize('small_mode',['walking','car','taxi'])
@pytest.mark.parametrize('large_mode',['walking','car','taxi'])
def test_small_directed_sink_can_be_a_common_meeting(small_mode,large_mode):
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import make_overlay
    points=[xy(40*i) for i in range(24)]
    n=compile_network(osm(points,[(tuple(range(1,len(points)+1)),{'oneway':'yes','oneway:foot':'yes'})]))
    sources=(src(n,points[-1],small_mode),src(n,points[0],large_mode))
    views=(None,None);o=make_overlay(n,sources,None,views)
    assert solve(n,sources) is not None
    assert o.isolated(sources,views,OpenIndex((),()),limit=16) is None


@pytest.mark.parametrize('mode',['car','taxi'])
@pytest.mark.parametrize('partial',[False,True])
def test_isolation_reverse_uses_other_participants_traffic_view(mode,partial):
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import make_overlay
    points=[xy(40*i) for i in range(26)]
    n=compile_network(osm(points,[((1,2),{'foot':'no'}),((2,3),{'foot':'no'}),
                                  (tuple(range(3,len(points)+1)),{'foot':'no'})]))
    sources=(src(n,points[0],mode),src(n,points[-1],mode))
    closed=Observation('vector',1.,1.,1.,((.4,.6,inf,inf,inf),)) if partial else Observation('closed',inf,inf,inf)
    view=TrafficCostView(n.car,{a:closed for a,e in enumerate(n.car.arc_edge) if n.car.edge_way[e]==101})
    opened=OpenIndex((),())
    views=(view,view);o=make_overlay(n,sources,None,views)
    assert solve(n,sources,cost_views=views) is None
    assert o.isolated(sources,views,opened,limit=16) is not None
    views=(view,None);o=make_overlay(n,sources,None,views)
    assert solve(n,sources,cost_views=views) is not None
    assert o.isolated(sources,views,opened,limit=16) is None


@pytest.mark.parametrize('mode',['walking','car','taxi'])
def test_isolation_reverse_open_frontier_is_inconclusive(mode):
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.solver import make_overlay
    points=[xy(0),xy(40),xy(80)]+[xy(500+40*i) for i in range(24)]
    n=compile_network(osm(points,[((1,2,3),{'oneway':'yes','oneway:foot':'yes'}),
                                  (tuple(range(4,len(points)+1)),{})]))
    sources=(src(n,points[2],mode),src(n,points[3],mode))
    views=(None,None);o=make_overlay(n,sources,None,views)
    assert o.isolated(sources,views,OpenIndex((),()),limit=16) is not None
    opened=OpenIndex((list(n.walk.osm_id).index(1),),(list(n.car.osm_id).index(1),))
    assert o.isolated(sources,views,opened,limit=16) is None


def test_overlay_cancellation_during_construction():
    n=compile_network(osm([xy(10*i) for i in range(260)],[(tuple(range(1,261)),{})]))
    pieces={a:((.2,.8,1.),) for a in range(len(n.car.arc_edge))}
    calls=[]
    def cancel():
        calls.append(None)
        if len(calls)==2:raise TimeoutError('cancel overlay')
    with pytest.raises(TimeoutError,match='cancel overlay'):
        TransferOverlay(n,pieces=pieces,cancel=cancel)
    assert len(calls)==2


def test_taxi_chooses_paid_direct_boarding_or_network_access():
    a,b,c,d,p=xy(0),xy(200),xy(0,5),xy(200,5),xy(0,3)
    net=compile_network(osm([a,b,c,d],[((1,2),{'foot':'no','maxspeed':'36'}),((3,4),{'highway':'footway'})]))
    taxi=src(net,p,'taxi',20.)
    assert len([r for r in taxi.roots if r.graph=='walk'])==1
    assert {r.graph for r in taxi.roots}=={'walk','car'}
    for r in taxi.roots:assert r.seconds==pytest.approx(r.meters/1.4)
    goal=prepare_target(net,ConnectorGuard(net),b,1.)
    result=solve(net,(taxi,),goal)
    assert result and result.seconds==pytest.approx(20+3/1.4,abs=.01)
    far=src(net,xy(0,12),'taxi',20.)
    assert all(r.graph=='walk' for r in far.roots)
