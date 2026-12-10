"""Regression gates for conditional policy, optional expansion and append turns."""
import time
import pytest
from custom_components.meetup import csr_graph,search
from custom_components.meetup.csr_graph import compile_network,STOP
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.snapping import make_source
from custom_components.meetup.solver import solve
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
from custom_components.meetup.prepared import PreparedDisk
from custom_components.meetup.proximity import Position
from custom_components.meetup.diagnostics import safe_result
from test_core import xy,osm


@pytest.mark.parametrize('mode',['walking','car','taxi'])
def test_conditional_node_and_road_do_not_prevent_route(mode):
    p=[xy(0),xy(100),xy(200)]
    raw=osm(p,[((1,2,3),{'maxspeed':'36','access:conditional':'no @ (Mo-Fr)',
                          'parking:left:conditional':'no @ (Mo-Fr)','stopping:conditional':'no @ (Mo-Fr)',
                          'oneway:conditional':'yes @ (Mo-Fr)'})])
    raw[1]['tags']={'access:conditional':'no @ (Mo-Fr)','foot:conditional':'no @ (night)'}
    n=compile_network(raw);guard=ConnectorGuard(n)
    assert all(f&STOP for f in n.car.arc_flags)
    assert 2 in n.walk.osm_id and 2 in n.car.osm_id
    source=make_source(n,guard,p[0],mode,1.4,1.,0.)
    target=prepare_target(n,guard,p[-1],1.,taxi=mode=='taxi')
    r=solve(n,(source,),target)
    assert r and r.seconds==pytest.approx(200/1.4 if mode=='walking' else 20.,abs=.001)


def test_static_parking_and_conditional_only_turn():
    raw=osm([xy(0),xy(100),xy(200)],[((1,2),{'oneway':'yes','parking:left':'no_stopping','parking:left:conditional':'yes @ (Su)'}),((2,3),{'oneway':'yes'})])
    rel={'type':'relation','id':99,'tags':{'type':'restriction','restriction:conditional':'no_straight_on @ (Mo-Fr)'},'members':[
        {'type':'way','role':'from','ref':100},{'type':'node','role':'via','ref':2},{'type':'way','role':'to','ref':101}]}
    n=compile_network(raw+[rel])
    assert not n.car.arc_flags[0]&STOP and 1 in n.car.turns(0)
    assert 'conditional_restriction_ignored' in n.issues
    rel['tags']['restriction']='no_straight_on'
    assert 1 not in compile_network(raw+[rel]).car.turns(0)


def topology(n):
    c=n.car
    def key(a):return c.edge_way[c.arc_edge[a]],c.osm_id[c.arc_u[a]],c.osm_id[c.arc_v[a]]
    return {key(a):{key(b) for b in c.turns(a)} for a in range(len(c.arc_edge))}


@pytest.mark.parametrize('late_member',[False,True])
def test_append_turn_table_with_existing_unsupported_restriction(monkeypatch,late_member):
    raw=osm([xy(0),xy(100),xy(200),xy(100,100),xy(200,100)],[
        ((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((2,4),{'oneway':'yes'}),((4,5),{'oneway':'yes'})])
    rel={'type':'relation','id':99,'tags':{'type':'restriction','restriction':'only_straight_on'},'members':[
        {'type':'way','role':'from','ref':100},{'type':'way','role':'via','ref':102},{'type':'way','role':'to','ref':103}]}
    i=7 if late_member else 8
    n=compile_network(raw[:i]+raw[i+1:]+[rel])
    assert 'unsupported_restriction' in n.issues
    reused=[];original=csr_graph.csr
    def spy(count,rows,reverse=False,base=None):
        reused.append(base is not None and base[0] is n.car.turn_offsets)
        return original(count,rows,reverse,base)
    monkeypatch.setattr(csr_graph,'csr',spy)
    grown=compile_network([raw[i]],n)
    assert topology(grown)==topology(compile_network(raw+[rel]))
    assert any(reused)==(not late_member)


def test_unchanged_frontier_minimum_does_not_stop_expansion(tmp_path,monkeypatch):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270,100);b=destination(center,90,100)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test')
    def acquire(keys,**kwargs):
        loaded=0
        for k in keys:
            if k not in engine.records:
                engine.records[k]=TileRecord(k,(),time.time(),'test');loaded+=1
        return loaded,None
    monkeypatch.setattr(engine,'_acquire',acquire)
    actual=search.proof
    def no_progress(*args,**kwargs):
        meta=actual(*args,**kwargs)
        meta.update(conditional_map_within_tolerance=False,within_tolerance=False,
                    conditional_lower_seconds=0.,conditional_gap_seconds=args[4].seconds,
                    frontier_scores={},frontier_hints={},outside_lower_seconds=0.,outside_infinite=False,proof_scope='physical_lower_only')
        return meta
    monkeypatch.setattr(search,'proof',no_progress)
    positions=(Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.))
    first=engine.calculate(positions,(False,False),radius=10.,cache_only=True,max_area=1500.,max_extensions=4)
    assert first['route_available'] and first['map_reason']!='proof_stalled',first
    assert first['search_pending'] and not first['within_tolerance']
    loaded=len(engine.records);assert loaded>16
    second=engine.calculate(positions,(False,False),radius=10.,cache_only=True,max_area=1500.,max_extensions=4)
    assert second['route_available'] and second['map_reason']!='proof_stalled',second
    assert len(engine.records)>loaded and second['travel_seconds']==pytest.approx(first['travel_seconds'])


def test_diagnostics_preserve_new_statuses_without_private_data():
    for reason in ('proof_stalled','sealed_unreachable_conditional'):
        assert safe_result({'map_reason':reason,'uncertainty_status':'fixed_point_estimated',
                            'optimal_uncertainty_status':'time_limit','traffic_verified_alternative_gap_seconds':1.5,
                            'latitude':48.,'map_issues':['conditional_restriction_ignored']})=={
            'map_reason':reason,'uncertainty_status':'fixed_point_estimated','optimal_uncertainty_status':'time_limit',
            'traffic_verified_alternative_gap_seconds':1.5,'map_issues':['conditional_restriction_ignored']}


@pytest.mark.parametrize('mode',['walking','taxi','car'])
def test_twelve_meter_gps_shift_behind_wall_keeps_route(tmp_path,mode):
    a,b,p,q=xy(0),xy(200),xy(-150,5),xy(350,5)
    raw=osm([a,b,p,q],[((1,2),{'maxspeed':'36'}),((3,4),{'highway':'','barrier':'wall'})])
    n=compile_network(raw);guard=ConnectorGuard(n);moved=destination(a,0.,12.)
    from custom_components.meetup.snapping import safe_walk,safe_stops
    assert not safe_walk(n,guard,moved,100.) and not safe_stops(n,guard,moved,100.)
    source=make_source(n,guard,moved,mode,1.4,100.,accuracy=12.,previous=a,walk_recovery=500.)
    assert source.position_assumption_uncertain==(mode!='car')
    assert all(r.seconds==pytest.approx(r.meters/1.4 if mode!='car' else 0.) for r in source.roots)
    assert source.free_radius==0. if mode!='car' else source.free_radius>=100.
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    key=point_tile(a);engine.records[key]=TileRecord(key,tuple(raw),time.time(),'test')
    from custom_components.meetup.tile_grid import tile_area
    def calculate(start):
        return engine.calculate((Position(start,mode,1.4,12.),Position(b,'stationary',1.4,0.)),
                                (False,False),radius=100.,max_area=tile_area(key),cache_only=True,source_ids=('a','b'))
    initial=calculate(a);assert initial['route_available']
    out=calculate(moved);assert out['route_available'],out
    assert out['position_assumption_uncertain']==(mode!='car')
    if mode!='car':
        assert out['estimate'] and not out['within_tolerance'] and not out['conditional_map_within_tolerance']
        assert out['uncertainty_status']=='position_assumption_uncertain'
        assert out['individual_seconds'][0]>initial['individual_seconds'][0]+8.


@pytest.mark.parametrize('mode',['walking','taxi'])
def test_paid_recovery_is_bounded_and_not_a_free_vehicle(mode):
    a,b=xy(0),xy(200)
    n=compile_network(osm([a,b],[((1,2),{})]));g=ConnectorGuard(n)
    p=destination(a,0.,200.)
    source=make_source(n,g,p,mode,1.4,100.,accuracy=0.,walk_recovery=500.)
    assert source.recovered and source.position_assumption_uncertain and source.free_radius==0.
    assert min(r.seconds for r in source.roots)==pytest.approx(200/1.4,abs=.001)
    from custom_components.meetup.snapping import SnapError
    with pytest.raises(SnapError):make_source(n,g,destination(a,0.,600.),mode,1.4,100.,walk_recovery=500.)


def test_missing_snap_frontier_does_not_load_remote_tiles(tmp_path,monkeypatch):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,(),time.time(),'test')
    requested=[]
    def acquire(keys,**kwargs):
        requested.extend(keys)
        return 0,'osm_unavailable' if keys else None
    monkeypatch.setattr(engine,'_acquire',acquire)
    out=engine.calculate((Position(a,'walking',1.4,12.),Position(b,'stationary',1.4,0.)),(False,False),
                         radius=100.,cache_only=False,max_area=1500.)
    assert not out['route_available'] and out['search_pending']
    assert out['status']=='waiting_for_osm_tiles' and out['map_reason']=='osm_unavailable',out
    assert requested and set(requested)<=search.Coverage(frozenset((key,))).frontier()


def test_map_deadline_preserves_completed_route(tmp_path,monkeypatch):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test')
    actual=search.proof;clock=[0.]
    def proof(*args,**kwargs):
        meta=actual(*args,**kwargs);meta.update(conditional_map_within_tolerance=False,within_tolerance=False)
        clock[0]=46.
        return meta
    monkeypatch.setattr(search,'proof',proof)
    monkeypatch.setattr(search,'monotonic',lambda:clock[0])
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),
                         radius=10.,cache_only=False,max_area=1500.)
    assert out['route_available'] and not out['within_tolerance'] and out['map_reason']=='map_time_limit',out


@pytest.mark.parametrize('mode',['walking','taxi'])
def test_recovery_between_islands_is_only_paid_uncertain_hypothesis(tmp_path,mode):
    from custom_components.meetup.tile_grid import tile_area
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,600.);b=destination(a,0.,50.)
    c=destination(center,90.,600.);d=destination(c,0.,50.)
    raw=osm([a,b,c,d],[((1,2),{}),((3,4),{})])
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(raw),time.time(),'test')
    out=engine.calculate((Position(a,mode,1.4,12.),Position(c,'stationary',1.4,0.)),(False,False),
                         radius=100.,max_area=tile_area(key),cache_only=True)
    assert not out.get('within_tolerance')
    assert out['route_available'] and out['position_assumption_uncertain'] and out['estimate'],out
    assert out['individual_seconds'][0]>700.


@pytest.mark.parametrize('fixed',[False,True])
def test_car_recovers_existing_snap_after_directed_pocket_failure(tmp_path,fixed):
    from custom_components.meetup.tile_grid import tile_area,interpolate
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,200.);b=destination(center,90.,200.)
    c=destination(center,0.,100.);d=destination(c,90.,60.)
    p=interpolate(c,d,.5)
    raw=osm([a,center,b,c,d],[((1,2,3),{}),((2,4),{'oneway':'yes','foot':'no'}),((4,5),{'oneway':'yes'})])
    net=compile_network(raw);guard=ConnectorGuard(net)
    src=make_source(net,guard,p,'car',1.4,100.,500.)
    assert src.roots[0].meters<1e-5 and src.free_radius==100.
    assert net.car.edge_way[src.roots[0].edge]==102
    target=prepare_target(net,guard,a,100.) if fixed else None
    other=make_source(net,guard,a,'walking',1.4,100.)
    assert solve(net,(src,) if fixed else (src,other),target) is None
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(raw),time.time(),'test')
    positions=(Position(p,'car',1.4,12.),Position(a,'stationary' if fixed else 'walking',1.4,0.))
    out=engine.calculate(positions,(False,False),radius=100.,max_area=tile_area(key),cache_only=True,source_ids=('a','b'))
    assert out['route_available'],out
    assert out['position_assumption_uncertain'] and out['estimate'] and not out['within_tolerance']
    assert out['snap_recovered']==[0]
    assert out['uncertainty_status']=='position_assumption_uncertain'
    features=out['paths'][0]['features']
    assert features[0]['properties']['mode']=='gps'
    assert features[1]['properties']['mode']=='car'


def test_car_recovery_across_sealed_islands_is_explicit_uncertain_assumption(tmp_path):
    from custom_components.meetup.tile_grid import tile_area
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,700.);b=destination(a,0.,40.)
    c=destination(center,90.,700.);d=destination(c,0.,40.)
    raw=osm([a,b,c,d],[((1,2),{}),((3,4),{})])
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(raw),time.time(),'test')
    out=engine.calculate((Position(a,'car',1.4,12.),Position(c,'stationary',1.4,0.)),(False,False),
                         radius=100.,max_area=tile_area(key),cache_only=True)
    assert out['route_available'] and out['position_assumption_uncertain'] and out['estimate'],out
    assert not out.get('within_tolerance') and out['snap_recovered']==[0]
    assert out['paths'][0]['features'][0]['properties']['mode']=='gps'
    from custom_components.meetup.tile_grid import distance,project
    _,snap,_=project(a,c,d)
    expected=distance(snap,c)
    features=out['paths'][0]['features']
    driven=sum(distance(tuple(reversed(p)),tuple(reversed(q)))
               for f in features if f['properties']['mode']=='car'
               for p,q in zip(f['geometry']['coordinates'],f['geometry']['coordinates'][1:]))
    assert driven==pytest.approx(expected,abs=1e-5)


def test_missing_snap_only_checks_its_own_frontier(tmp_path,monkeypatch):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    near_boundary=(n-1e-7,(w+e)/2)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,(),time.time(),'test')
    requested=[]
    def acquire(keys,**kwargs):
        requested.extend(keys);return 0,'osm_unavailable' if keys else None
    monkeypatch.setattr(engine,'_acquire',acquire)
    out=engine.calculate((Position(center,'car',1.4,12.),Position(near_boundary,'stationary',1.4,0.)),
                         (False,False),cache_only=False,max_area=1500.)
    assert not out['route_available'] and out['search_pending']
    assert out['status']=='waiting_for_osm_tiles' and out['map_reason']=='osm_unavailable',out
    assert requested and set(requested)<=search.Coverage(frozenset((key,))).frontier()


def test_expansion_budget_counts_batches_not_tiles(tmp_path,monkeypatch):
    from custom_components.meetup.tile_grid import tile_area
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test')
    batches=[]
    def acquire(keys,**kwargs):
        if keys:batches.append(tuple(keys))
        for k in keys:engine.records[k]=TileRecord(k,(),time.time(),'test')
        return len(keys),None
    monkeypatch.setattr(engine,'_acquire',acquire)
    actual=search.proof
    def unresolved(*args,**kw):
        meta=actual(*args,**kw)
        meta.update(conditional_map_within_tolerance=False,within_tolerance=False,snap_covered=False,
                    frontier_scores={},frontier_hints={},target_frontier=(),target_frontier_tiles=())
        return meta
    monkeypatch.setattr(search,'proof',unresolved)
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),
                         radius=10.,cache_only=True,max_area=tile_area(key)*20,max_extensions=1)
    assert out['route_available'] and len(batches)==1 and len(batches[0])>1


@pytest.mark.parametrize('mode',['walking','taxi','car'])
def test_last_resort_missing_local_road_is_paid_or_explicit_car_assumption(mode):
    p,q=xy(0),xy(100)
    n=compile_network(osm([p,q],[((1,2),{})]));g=ConnectorGuard(n)
    far=destination(p,0.,1200.)
    src=make_source(n,g,far,mode,1.4,100.,500.,walk_recovery=500.,last_resort=True)
    assert src.position_assumption_uncertain and src.recovered
    assert all(a.meters>600 and a.seconds==pytest.approx(0. if mode=='car' else a.meters/1.4) for a in src.roots)
    assert src.free_radius==0. if mode!='car' else src.free_radius>=1200.-1e-5


@pytest.mark.parametrize('mode',['walking','taxi'])
def test_gps_relaxation_can_fix_existing_but_unreachable_snap(mode):
    from custom_components.meetup.snapping import relax_source
    a,b=xy(0),xy(200)
    c,d=xy(0,20),xy(20,20)
    p,q=xy(-10,10),xy(30,10)
    n=compile_network(osm([a,b,c,d,p,q],[((1,2),{}),((3,4),{'highway':'footway'}),((5,6),{'highway':'','barrier':'wall'})]))
    g=ConnectorGuard(n);src=make_source(n,g,c,mode,1.4,100.,500.)
    target=prepare_target(n,g,b,1.)
    assert solve(n,(src,),target) is None
    recovered=relax_source(n,g,src,100.,500.,25.,'gps')
    assert recovered.position_assumption_uncertain and solve(n,(recovered,),target)
    assert all(a.seconds==pytest.approx(a.meters/1.4) for a in recovered.roots)


def test_connection_search_can_exceed_optimization_area(tmp_path,monkeypatch):
    from custom_components.meetup.tile_grid import tile_area,neighbors,interpolate
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key)
    a=((s+n)/2,w+.0001);b=((s+n)/2,e-.0001)
    middle=destination(a,270.,150.)
    other=point_tile(middle)
    assert other in neighbors(key)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    # Source road stubs are disconnected until a tile containing a detour arrives.
    raw=osm([a,b,destination(a,90.,30.),destination(b,270.,30.),middle],
            [((1,3),{}),((4,2),{}),((3,5,4),{})])
    engine.records[key]=TileRecord(key,tuple(raw[:-1]),time.time(),'test')
    def acquire(keys,**kwargs):
        loaded=0
        for k in keys:
            if k in engine.records:continue
            if k==other:
                engine.records[k]=TileRecord(k,tuple(raw),time.time(),'test');loaded+=1
        return loaded,None
    monkeypatch.setattr(engine,'_acquire',acquire)
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'stationary',1.4,0.)),(False,False),
                         radius=10.,car_recovery=0.,max_area=tile_area(key),cache_only=True,max_extensions=1)
    assert out['route_available'],out
    assert out['search_area_km2']>tile_area(key)


@pytest.mark.parametrize('exhausted',[False,True])
def test_optional_growth_cannot_discard_valid_current_route(tmp_path,monkeypatch,exhausted):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test')
    original=engine._static
    def static(*args,**kwargs):
        src,target,r=original(*args,**kwargs)
        return src,target,r if len(engine.records)==1 else None
    monkeypatch.setattr(engine,'_static',static)
    # Exercise witness restoration, not the independent sealed-graph recovery.
    monkeypatch.setattr(search,'sealed_unreachable',lambda *args,**kw:False)
    frontier=search.Coverage.frontier
    monkeypatch.setattr(search.Coverage,'frontier',lambda c:set() if exhausted and len(c.keys)>1 else frontier(c))
    actual=search.proof
    def unresolved(*args,**kw):
        meta=actual(*args,**kw);meta.update(conditional_map_within_tolerance=False,within_tolerance=False,snap_covered=False,
                                          frontier_scores={},frontier_hints={},target_frontier=(),target_frontier_tiles=())
        return meta
    monkeypatch.setattr(search,'proof',unresolved)
    def acquire(keys,**kwargs):
        for k in keys:engine.records[k]=TileRecord(k,(),time.time(),'test')
        return len(keys),None
    monkeypatch.setattr(engine,'_acquire',acquire)
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),
                         radius=10.,cache_only=True,max_area=1500.,max_extensions=1)
    assert out['route_available'] and out['estimate'] and not out['within_tolerance']
    assert not out['position_assumption_uncertain'] and out['uncertainty_status']=='map_incomplete'
    assert out['search_pending']==(not exhausted),out
    assert out['map_deferred']==exhausted,out
    assert out['map_reason']==('area_limit_or_no_frontier' if exhausted else 'map_step_limit'),out
    assert out['travel_seconds']==pytest.approx(100/1.4,abs=.01)


def test_retention_rejects_changed_tiles_and_new_turn_prohibition():
    raw=osm([xy(0),xy(100),xy(200)],[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'})])
    n=compile_network(raw);src=make_source(n,ConnectorGuard(n),xy(0),'car',1.4,5.,0.)
    target=prepare_target(n,ConnectorGuard(n),xy(200),5.)
    r=solve(n,(src,),target);assert r and len(r.routes[0].arcs)>=2
    rel={'type':'relation','id':99,'tags':{'type':'restriction','restriction':'no_straight_on'},'members':[
        {'type':'way','role':'from','ref':100},{'type':'node','role':'via','ref':2},{'type':'way','role':'to','ref':101}]}
    grown=compile_network([rel],n)
    assert not search._witness_current(n,grown,r,{(1,1):'old'},{(1,1):'old',(1,2):'new'})
    assert not search._witness_current(n,compile_network([],n),r,{(1,1):'old'},{(1,1):'changed'})


def test_loaded_graph_last_resort_uses_real_directed_entry_not_disconnected_island():
    from custom_components.meetup.snapping import last_walk
    a,b,c,d=xy(0),xy(1000),xy(1100),xy(100,50)
    raw=osm([a,b,c,d],[((1,2),{'oneway:foot':'yes'}),((2,3),{'oneway:foot':'yes'}),((4,4),{})])
    n=compile_network(raw);src=make_source(n,ConnectorGuard(n),c,'walking',1.4,10.)
    root=last_walk(n,c,src.roots)
    assert root and n.walk.edge_way[root.edge] in (100,101)
    assert root.point!=c


def test_taxi_recovers_paid_access_outside_500m_foot_island(tmp_path):
    from custom_components.meetup.tile_grid import tile_area,distance
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);p=((s+n)/2,(w+e)/2)
    a=destination(p,0.,40.);b=destination(p,90.,750.);c=destination(p,90.,1100.)
    raw=osm([p,a,b,c],[((1,2),{'highway':'footway'}),((3,4),{})])
    net=compile_network(raw);guard=ConnectorGuard(net)
    src=make_source(net,guard,p,'taxi',1.4,100.,500.)
    assert solve(net,(src,),prepare_target(net,guard,c,100.,taxi=True)) is None
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(raw),time.time(),'test')
    out=engine.calculate((Position(p,'taxi',1.4,5.),Position(c,'stationary',1.4,0.)),
                         (False,False),cache_only=True,max_area=tile_area(key),max_extensions=0)
    assert out['route_available'] and out['position_assumption_uncertain'],out
    assert out['individual_seconds'][0]>=distance(p,b)/1.4-1e-6
    assert not out['within_tolerance']


@pytest.mark.parametrize('meters',[536.,750.])
def test_far_car_hypothesis_can_recover_to_larger_network(tmp_path,meters):
    from custom_components.meetup.tile_grid import tile_area
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);p=((s+n)/2,(w+e)/2)
    a=destination(p,270.,meters);b=destination(a,0.,40.)
    c=destination(p,90.,950.);d=destination(p,90.,1300.)
    raw=osm([a,b,c,d],[((1,2),{}),((3,4),{})])
    net=compile_network(raw);guard=ConnectorGuard(net)
    src=make_source(net,guard,p,'car',1.4,100.,500.,last_resort=True)
    other=make_source(net,guard,d,'car',1.4,100.,500.)
    assert src.roots[0].meters==pytest.approx(meters,abs=.01) and solve(net,(src,other)) is None
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(raw),time.time(),'test')
    out=engine.calculate((Position(p,'car',1.4,25.),Position(d,'car',1.4,0.)),
                         (False,False),cache_only=True,max_area=tile_area(key),max_extensions=0)
    assert out['route_available'] and out['position_assumption_uncertain'],out
    assert not out['within_tolerance']


def test_fixed_mixed_routes_are_independent_and_report_only_failed_sources(monkeypatch):
    from custom_components.meetup import solver
    from custom_components.meetup.solver import make_overlay
    from custom_components.meetup.zone_approach import TargetSnap
    a,b,c,d,e=xy(0),xy(100),xy(200),xy(0,1000),xy(100,1000)
    n=compile_network(osm([a,b,c,d,e],[((1,2,3),{}),((4,5),{})]))
    g=ConnectorGuard(n);target=prepare_target(n,g,c,10.,zone=True,taxi=True)
    sources=tuple(make_source(n,g,p,m,1.4,10.,0.) for p,m in ((a,'car'),(b,'walking'),(a,'taxi')))
    overlay=make_overlay(n,sources,target,(None,)*3);field=TargetSnap(overlay,target)
    expected=tuple(solve(n,(src,),target,_prepared=(overlay,field)).seconds for src in sources)
    calls=[]
    def traced(*args,**kw):
        calls.append(len(args[1]));return solve(*args,**kw)
    monkeypatch.setattr(solver,'solve',traced)
    result=solve(n,sources,target)
    assert result and result.individual_seconds==pytest.approx(expected)
    assert calls==[1,1,1]
    unreachable=make_source(n,g,d,'walking',1.4,10.,0.)
    failed={}
    assert solve(n,(sources[0],unreachable,sources[2]),target,_failed_car=failed) is None
    assert set(failed)=={1}


@pytest.mark.parametrize('blocked',[False,True])
def test_remote_taxi_target_searches_nearest_once(monkeypatch,blocked):
    from custom_components.meetup import zone_approach as za
    p=xy(0)
    pts=[xy(-100,800),xy(100,800),xy(-2000,400),xy(2000,400)]
    ways=[((1,2),{'highway':'footway'})]
    if blocked:ways.append(((3,4),{'highway':'','barrier':'fence'}))
    n=compile_network(osm(pts,ways));g=ConnectorGuard(n)
    original=za.safe_walk;calls=[]
    def traced(network,guard,point,radius,*args,**kw):
        calls.append((guard is None,radius,kw.get('nearest_only',False)))
        return original(network,guard,point,radius,*args,**kw)
    monkeypatch.setattr(za,'safe_walk',traced)
    target=za.prepare_target(n,g,p,100.,zone=True,recovery=500.,taxi=True)
    assert target.air_fallback and target.recovered
    assert target.walk[0].meters==pytest.approx(800.,abs=.01)
    assert not target.taxi_walk
    assert len(calls)==3
    assert calls[-1][0] and calls[-1][2]


def test_recovery_roots_are_unique_and_preserve_paid_costs():
    from dataclasses import replace
    from custom_components.meetup.snapping import Attachment,Source,extend_roots
    a=Attachment('walk',1,.5,(48.,11.),20.,10.)
    b=replace(a,edge=2,meters=30.,seconds=0.)
    src=Source((48.,11.),'walking',2.,(a,),group=1)
    result=extend_roots(src,(replace(a,seconds=0.),b,b),uncertain=False)
    assert result.roots==(a,replace(b,seconds=15.))
    assert result.group==1 and result.recovered and not result.position_assumption_uncertain
    assert extend_roots(result,(a,b)) is result


@pytest.mark.parametrize('meters',[100.,200.,599.,601.])
def test_car_gps_recovery_only_uncertain_beyond_normal_domain(meters):
    a,b=xy(0),xy(200)
    net=compile_network(osm([a,b],[((1,2),{})]));guard=ConnectorGuard(net)
    src=make_source(net,guard,destination(a,0.,meters),'car',1.4,100.,500.,last_resort=True)
    assert src.position_assumption_uncertain==(meters>600.)
    assert all(r.seconds==0. for r in src.roots)
    if 100.<meters<600.:
        assert src.recovered and src.free_radius==600.


def test_connection_and_refresh_share_finite_deadline(tmp_path,monkeypatch):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,(),time.time(),'test')
    clock=[10.];calls=[]
    monkeypatch.setattr(search,'monotonic',lambda:clock[0])
    monkeypatch.setattr(engine,'_static',lambda *args,**kw:((),None,None))
    def acquire(keys,**kwargs):
        calls.append(kwargs['deadline'])
        if len(calls)==1:return 0,None
        k=next(iter(keys))
        engine.records[k]=TileRecord(k,(),time.time(),'test')
        clock[0]=191.
        return 1,None
    monkeypatch.setattr(engine,'_acquire',acquire)
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'stationary',1.4,0.)),
                         (False,False),radius=10.,cache_only=True,max_area=1500.)
    assert calls==[190.,190.]
    assert not out['route_available'] and out['search_pending'] and out['map_reason']=='map_time_limit',out


def test_last_resort_deadline_does_not_cache_incomplete_search(tmp_path,monkeypatch):
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    coverage=search.Coverage(frozenset())
    monkeypatch.setattr(search,'monotonic',lambda:181.)
    def unexpected(*args,**kw):pytest.fail('expired recovery must not start another solve')
    monkeypatch.setattr(search,'solve',unexpected)
    assert engine._last_resort((),None,coverage,None,100.,deadline=180.)==((),None,None)
    assert engine.resort_memo is None


@pytest.mark.parametrize('connection_seconds',[0.,51.,179.])
def test_cancel_deadline_keeps_witness(tmp_path,monkeypatch,connection_seconds):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test')
    clock=[0.]
    monkeypatch.setattr(search,'monotonic',lambda:clock[0])
    static=engine._static
    def delayed(*args,**kwargs):
        row=static(*args,**kwargs);clock[0]=connection_seconds;return row
    monkeypatch.setattr(engine,'_static',delayed)
    def proof(*args,**kw):
        clock[0]=connection_seconds+44.;args[-1]()
        clock[0]=connection_seconds+46.;args[-1]()
        pytest.fail('deadline must interrupt proof')
    monkeypatch.setattr(search,'proof',proof)
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),radius=10.)
    assert out['route_available'] and out['estimate'] and out['map_reason']=='map_time_limit'
    assert not out['within_tolerance'] and not out['position_assumption_uncertain']
    assert out['uncertainty_status']=='map_incomplete'


def test_sealed_foot_component_can_offer_paid_alternative():
    from custom_components.meetup.snapping import last_walk,extend_roots
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a,b,c,d=(destination(center,90.,m) for m in (0.,20.,200.,250.))
    n=compile_network(osm([a,b,c,d],[((1,2),{}),((3,4),{})]));g=ConnectorGuard(n)
    src=make_source(n,g,a,'walking',1.4,10.)
    root=last_walk(n,a,src.roots,guard=g,coverage=search.Coverage(frozenset((point_tile(a),point_tile(b),point_tile(c),point_tile(d)))))
    assert root is not None and n.walk.edge_way[root.edge]==101
    recovered=extend_roots(src,(root,))
    assert recovered.position_assumption_uncertain and recovered.roots[-1].seconds==pytest.approx(root.meters/1.4)

@pytest.mark.parametrize('pbf',[False,True])
def test_connection_corridor_uses_local_pbf_budget(tmp_path,monkeypatch,pbf):
    a=xy(0);b=destination(a,90.,32000.);c=destination(a,0.,30000.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    for p in (a,b,c):
        k=point_tile(p);engine.records[k]=TileRecord(k,(),time.time(),'test')
    monkeypatch.setattr(engine.provider,'pbf_ready',lambda:pbf)
    monkeypatch.setattr(engine.provider,'pbf_serves',lambda k:pbf)
    monkeypatch.setattr(engine.provider,'current',lambda record:True)
    static_calls=[]
    def no_route(*args,**kw):static_calls.append(True);return (),None,None
    monkeypatch.setattr(engine,'_static',no_route)
    calls=[];original=search.corridor
    def corridor(points,limit=24):
        calls.append(limit);return original(points,limit=limit)
    monkeypatch.setattr(search,'corridor',corridor)
    first_batch=[]
    def acquire(keys,**kwargs):
        if keys:
            if not first_batch:first_batch.append(len(static_calls))
            raise search._SearchTimeout()
        return 0,None
    monkeypatch.setattr(engine,'_acquire',acquire)
    out=engine.calculate(tuple(Position(p,'car',1.4,0.) for p in (a,b,c)),(False,False,False))
    assert calls==[64 if pbf else 24]
    assert first_batch==[0 if pbf else 1]
    assert out['map_reason']=='map_time_limit'


def test_traffic_recovery_proof_uses_recovered_source_domain(tmp_path,monkeypatch):
    from dataclasses import replace
    from test_traffic import FakeClient
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),FakeClient())
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    actual=engine._static
    recovered=[]
    def static(*args,**kw):
        src,target,r=actual(*args,**kw)
        assert r is not None
        recovered[:]=[(tuple(replace(x,free_radius=900.,position_assumption_uncertain=True) for x in src),target,r)]
        return src,target,None
    monkeypatch.setattr(engine,'_static',static)
    monkeypatch.setattr(engine,'_isolated_walk',lambda *args,**kw:None)
    # Force the early island recovery only in calculate, not inside _static.
    original=engine._static
    def isolated_static(*args,**kw):
        row=original(*args,**kw)
        monkeypatch.setattr(engine,'_isolated_walk',lambda *args,**kw:(0,set(),True))
        return row
    monkeypatch.setattr(engine,'_static',isolated_static)
    monkeypatch.setattr(engine,'_last_resort',lambda *args,**kw:recovered[0])
    calls=[];actual_proof=search.proof
    def proof(net,index,sources,target,result,coverage,domains,*args,**kw):
        calls.append((sources,domains))
        return actual_proof(net,index,sources,target,result,coverage,domains,*args,**kw)
    monkeypatch.setattr(search,'proof',proof)
    out=engine.calculate((Position(a,'car',1.4,0.),Position(b,'stationary',1.4,0.)),(True,False),
                         radius=10.,car_recovery=0.,max_extensions=0)
    assert out['route_available'] and out['position_assumption_uncertain'] and not out['within_tolerance'],out
    assert len(calls)>=1 and all(src==recovered[0][0] and domains==(900.,) for src,domains in calls)



def test_sealed_car_island_skips_all_previously_tried_component_edges(tmp_path):
    from custom_components.meetup.tile_grid import tile_area
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);p=((s+n)/2,(w+e)/2)
    a=destination(p,0.,20.);b=destination(a,0.,20.);c=destination(b,0.,20.)
    d=destination(p,90.,750.);q=destination(p,90.,1000.)
    e=destination(d,90.,80.);f=destination(e,90.,80.)
    raw=osm([a,b,c,d,e,f,q],[((1,2,3),{}),((4,5,6,7),{})])
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(raw),time.time(),'test')
    out=engine.calculate((Position(p,'car',1.4,5.),Position(q,'car',1.4,5.)),(False,False),
                         radius=100.,max_area=tile_area(key),cache_only=True,max_extensions=0)
    assert out['route_available'] and out['position_assumption_uncertain'] and not out['within_tolerance'],out
    assert out['snap_recovered']==[0]


def test_traffic_witness_survives_timeout_before_map_proof(tmp_path,monkeypatch):
    from test_traffic import FakeClient
    from custom_components.meetup.traffic import scheduler
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),FakeClient())
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time.time(),'test')
    original=scheduler.evaluate
    def interrupted(*args,**kwargs):
        save=kwargs['on_validated']
        def checkpoint(candidate):
            assert candidate.reason=='time_limit' and candidate.requests>0  # after initial acquisition
            save(candidate)
            raise search._SearchTimeout()
        kwargs['on_validated']=checkpoint
        return original(*args,**kwargs)
    monkeypatch.setattr(search,'evaluate',interrupted)
    out=engine.calculate((Position(a,'car',1.4,0.),Position(b,'stationary',1.4,0.)),(True,False),radius=10.,max_extensions=0)
    assert out['route_available'] and out['estimate'] and not out['within_tolerance'],out
    assert out['map_reason']=='map_time_limit'


def test_remote_car_last_resort_uses_geometric_nearest_network():
    p=xy(0);a=xy(-750);b=xy(-790);c=xy(950);d=xy(6500)
    net=compile_network(osm([a,b,c,d],[((1,2),{}),((3,4),{})]))
    src=make_source(net,ConnectorGuard(net),p,'car',1.4,100.,500.,last_resort=True)
    assert src.position_assumption_uncertain and src.roots[0].meters==pytest.approx(750.,abs=.05)
    assert net.car.edge_way[src.roots[0].edge]==100


def test_connection_after_45_seconds_still_fetches_traffic(tmp_path,monkeypatch):
    from test_traffic import FakeClient
    from custom_components.meetup.traffic.mvt import Feature
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,100.);b=destination(center,90.,100.)
    client=FakeClient((Feature((a,b),'residential',.5,18.,False),))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path),client)
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})])),time.time(),'test')
    clock=[100.];monkeypatch.setattr(search,'monotonic',lambda:clock[0])
    original=engine._static
    def slow(*args,**kwargs):
        result=original(*args,**kwargs);clock[0]=151.;return result
    monkeypatch.setattr(engine,'_static',slow)
    previews=[]
    out=engine.calculate((Position(a,'car',1.4,0.),Position(b,'stationary',1.4,0.)),(True,False),radius=10.,max_extensions=0,on_progress=previews.append)
    assert out['route_available'] and out['travel_seconds']==pytest.approx(40.,abs=.001),out
    assert previews and all(p['route_available'] and p['travel_seconds']>=39.99 for p in previews)


def test_free_meeting_requires_joint_component_not_pairwise(tmp_path):
    from dataclasses import replace
    from test_core import src
    points=[xy(x,y) for y in (0,100,200) for x in (0,50)]
    net=compile_network(osm(points,[((1,2),{}),((3,4),{}),((5,6),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net
    coverage=search.Coverage(frozenset(point_tile(p) for p in points))
    engine.open_index=search.OpenIndex.build(net,coverage)
    a,b,c=(src(net,points[i],'walking') for i in (0,2,4))
    sources=(replace(a,roots=a.roots+b.roots),replace(b,roots=b.roots+c.roots),replace(c,roots=c.roots+a.roots))
    assert engine._isolated_walk(sources,None,coverage,None,1.) is not None


def test_free_mixed_meeting_requires_common_car_component(tmp_path):
    from test_core import src
    points=[xy(x) for x in (0,100,200,300)]
    net=compile_network(osm(points,[((1,2),{}),((2,3),{'highway':'footway'}),((3,4),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net
    coverage=search.Coverage(frozenset(point_tile(p) for p in points))
    engine.open_index=search.OpenIndex.build(net,coverage)
    sources=(make_source(net,ConnectorGuard(net),points[0],'car',1.4,10.,0.),make_source(net,ConnectorGuard(net),points[-1],'car',1.4,10.,0.),src(net,points[1],'walking'))
    island=engine._isolated_walk(sources,None,coverage,None,1.)
    assert island is not None and island[0] in (0,1)


@pytest.mark.parametrize('open_boundary',[False,True])
def test_directed_car_failure_defers_only_reachable_frontier(tmp_path,monkeypatch,open_boundary):
    from dataclasses import replace
    from test_core import src
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2,3),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net;engine.guard=ConnectorGuard(net)
    coverage=search.Coverage(frozenset(point_tile(p) for p in points))
    starts=(src(net,points[0],'car'),src(net,points[-1],'car'));engine.near_groups=(None,None)
    engine.open_index=replace(search.OpenIndex.build(net,coverage),car=(net.car.arc_v[0],) if open_boundary else ())
    monkeypatch.setattr(engine,'_isolated_walk',lambda *args,**kw:None)
    monkeypatch.setattr(search,'make_source',lambda network,guard,p,*args,**kw:starts[0 if p==points[0] else 1])
    calls=[]
    def failed(*args,**kw):
        kw['_failed_car'].update({0:{0},1:{0}})
        return None
    def retry(network,source,*args,**kw):
        calls.append(source)
        return source
    monkeypatch.setattr(search,'solve',failed)
    monkeypatch.setattr(search,'_retry_car',retry)
    positions=tuple(Position(p,'car',1.4,12.) for p in (points[0],points[-1]))
    engine._static(positions,(0,1),None,10.,500.,500.,coverage,None,can_expand=True)
    assert bool(calls)!=open_boundary
    if open_boundary:
        assert engine.static_memo[2][2] is False
        engine._static(positions,(0,1),None,10.,500.,500.,coverage,None,can_expand=False)
        assert calls


def test_traffic_isolation_does_not_recover_disabled_car(tmp_path):
    from test_core import src
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    points=[destination(center,90.,x) for x in (0.,100.,200.,300.)]
    net=compile_network(osm(points,[((1,2),{}),((2,3),{}),((3,4),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net
    coverage=search.Coverage(frozenset(point_tile(p) for p in points))
    engine.open_index=search.OpenIndex((),())
    starts=(src(net,points[0],'car'),src(net,points[-1],'car'))
    blocked=frozenset(range(len(net.car.arc_edge)))
    from custom_components.meetup.traffic.matching import TrafficCostView,Observation
    view=TrafficCostView(net.car,{a:Observation('closed') for a in blocked})
    assert solve(net,starts,cost_views=(None,view)) is not None
    assert engine._isolated_walk(starts,None,coverage,None,1.) is None


def test_fixed_traffic_reverse_recovery_precedes_weighted_solve(tmp_path,monkeypatch):
    from test_core import src
    from custom_components.meetup.traffic.matching import TrafficCostView
    a,b=xy(0),xy(100)
    net=compile_network(osm([a,b],[((1,2),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net;engine.guard=ConnectorGuard(net)
    coverage=search.Coverage(frozenset(point_tile(p) for p in (a,b)))
    engine.open_index=search.OpenIndex.build(net,coverage)
    starts=(src(net,a,'car'),);goal=prepare_target(net,engine.guard,b,1.)
    calls=[]
    def reverse(*args):
        calls.append('reverse')
        return starts
    original=search.solve
    def counted(*args,**kw):
        calls.append('solve')
        return original(*args,**kw)
    monkeypatch.setattr(engine,'_recover_car_toward',reverse)
    monkeypatch.setattr(search,'solve',counted)
    row=engine._last_resort(starts,goal,coverage,None,1.,cost_views=(TrafficCostView(net.car),))
    assert row[2] is not None and calls==['reverse','solve']


@pytest.mark.parametrize('local',['osm_unavailable','response_limit','overpass_busy'])
@pytest.mark.parametrize('hard',search._HARD_ERRORS)
def test_global_map_failure_has_priority(local,hard):
    assert search._prefer(local,hard)==hard
    assert search._prefer(hard,local)==hard
    assert search._prefer('request_budget',hard)=='request_budget'


@pytest.mark.parametrize('cache_only',[False,True])
def test_provider_reports_missing_tile(tmp_path,cache_only):
    key=point_tile(xy(0))
    provider=TileProvider(TileDisk(tmp_path))
    assert provider.get_many((key,),cache_only=cache_only)==((key,None,'osm_unavailable'),)


def test_static_without_recovery_after_map_failure(tmp_path,monkeypatch):
    from test_core import src
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2,3),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net;engine.guard=ConnectorGuard(net)
    coverage=search.Coverage(frozenset(point_tile(p) for p in points))
    engine.open_index=search.OpenIndex.build(net,coverage)
    engine.near_groups=(None,None)
    starts=(src(net,points[0],'walking'),src(net,points[-1],'walking'))
    monkeypatch.setattr(search,'make_source',lambda network,guard,p,*args,**kw:starts[0 if p==points[0] else 1])
    calls=[]
    def failed(*args,**kw):
        calls.append('solve')
        return None
    def forbidden(*args,**kw):raise AssertionError('recovery after provider error')
    monkeypatch.setattr(search,'solve',failed)
    monkeypatch.setattr(search,'recovery_walk_roots',forbidden)
    monkeypatch.setattr(search,'relax_source',forbidden)
    positions=tuple(Position(p,'walking',1.4,12.) for p in (points[0],points[-1]))
    assert engine._static(positions,(0,1),None,10.,500.,500.,coverage,None,allow_recovery=False)[2] is None
    assert calls==['solve']


def test_isolated_frontier_does_not_promote_distant_tiles(tmp_path):
    from test_core import src
    key=point_tile(xy(0));south,west,north,east=tile_bbox(key)
    lat=(south+north)/2;lon=(west+east)/2
    points=[(lat,lon),(lat,east+.001),(lat+.002,lon),(lat+.002,west-.001),(lat+.003,west-.001)]
    net=compile_network(osm(points,[((1,2),{}),((3,4,5),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net
    coverage=search.Coverage(frozenset((key,)))
    engine.open_index=search.OpenIndex.build(net,coverage)
    sources=(src(net,points[0],'walking'),src(net,points[2],'walking'))
    island=engine._isolated_walk(sources,None,coverage,None,10.)
    assert island is not None and island[0]==0 and not island[2]
    engine.static_memo=(None,(sources,None,None),island,None)
    positions=tuple(Position(p,'walking',1.4,0.) for p in (points[0],points[2]))
    def rank(unavailable):
        return engine._rank_frontier(positions,sources,None,coverage,[10.,10.],False,None,None,False,(),{},unavailable,4096.,None)
    candidates,blocked,_=rank(set())
    near={k for p,_,k in candidates if p==1}
    far={k for p,_,k in candidates if p==2}
    assert near and far and not blocked
    assert point_tile(points[3]) in far
    candidates,blocked,_=rank(near)
    assert blocked and candidates and all(p==2 for p,_,_ in candidates)
    candidates,blocked,_=rank(far)
    assert not blocked and any(p==1 for p,_,_ in candidates)
    candidates,blocked,_=rank(near-{next(iter(near))})
    assert any(p==1 for p,_,_ in candidates)


@pytest.mark.parametrize('error',['request_budget','overpass_unavailable'])
@pytest.mark.parametrize('have_route',[False,True])
def test_partial_download_checks_new_graph_once_without_recovery(tmp_path,monkeypatch,error,have_route):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270,100);b=destination(center,90,100)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test')
    calls=[];downloads=[]
    def acquire(keys,**kwargs):
        keys=tuple(keys)
        if not downloads:
            downloads.append(keys);return 0,None
        downloads.append(keys)
        k=next(k for k in keys if k not in engine.records)
        engine.records[k]=TileRecord(k,(),time.time(),'test')
        return 1,error
    original=engine._static
    actual=search.proof
    def static(*args,**kwargs):
        calls.append(kwargs['allow_recovery'])
        if have_route and len(calls)==1:return original(*args,**kwargs)
        return (),None,None
    def unresolved(*args,**kw):
        meta=actual(*args,**kw)
        meta.update(conditional_map_within_tolerance=False,within_tolerance=False,snap_covered=False,frontier_scores={},frontier_hints={},target_frontier=(),target_frontier_tiles=())
        return meta
    monkeypatch.setattr(search,'proof',unresolved)
    def forbidden(*args,**kwargs):raise AssertionError('last resort after provider failure')
    monkeypatch.setattr(engine,'_acquire',acquire)
    monkeypatch.setattr(engine,'_static',static)
    monkeypatch.setattr(engine,'_last_resort',forbidden)
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),radius=10.,cache_only=True)
    assert out['route_available']==have_route and out['map_reason']==error,out
    if have_route:
        assert out['estimate'] and not out['within_tolerance'] and out['travel_seconds']==pytest.approx(100/1.4,abs=.01)
    else:assert out['status']==('waiting_for_osm_budget' if error=='request_budget' else 'waiting_for_osm_tiles')
    assert calls==[True,False] and len(downloads)==2


@pytest.mark.parametrize('alternate_available',[False,True])
def test_local_missing_flank_only_blocks_if_no_other_boundary(tmp_path,monkeypatch,alternate_available):
    key=point_tile(xy(0));south,west,north,east=tile_bbox(key)
    lat=(south+north)/2;lon=(west+east)/2
    a,b=(lat,lon),(lat+.002,lon)
    points=[a,b,(lat,east+.001),(lat,west-.001),(lat+.002,west-.001),(lat+.002,lon-.002),(lat+.003,lon-.002)]
    ways=[((3,1,4) if alternate_available else (3,1),{}),((2,6,7,5),{})]
    raw=osm(points,ways+[((4,5),{})])
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(raw[:-1]),time.time(),'test')
    east_key,west_key=point_tile(points[2]),point_tile(points[3])
    requests=[]
    def acquire(keys,**kwargs):
        loaded=0;missing=False
        for k in keys:
            if k in engine.records:continue
            requests.append(k)
            if k==west_key and alternate_available:
                engine.records[k]=TileRecord(k,tuple(raw),time.time(),'test');loaded+=1
            else:missing=True
        return loaded,'osm_unavailable' if missing else None
    def forbidden(*args,**kwargs):raise AssertionError('missing map is not an isolated road')
    monkeypatch.setattr(engine,'_acquire',acquire)
    monkeypatch.setattr(engine,'_last_resort',forbidden)
    out=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),radius=10.,cache_only=True,max_extensions=1)
    assert out['route_available']==alternate_available,out
    assert east_key in requests
    if alternate_available:assert west_key in engine.records
    else:
        assert requests==[east_key]
        assert out['status']=='waiting_for_osm_tiles' and out['map_reason']=='osm_unavailable'


@pytest.mark.parametrize('local',sorted(set(search._MAP_ERRORS)-set(search._HARD_ERRORS)))
@pytest.mark.parametrize('routing',['no_public_vehicle_snap','no_safe_walk_snap','no_target_snap'])
def test_local_map_failure_precedes_routing_reason(local,routing):
    assert search._prefer(local,routing)==search._prefer(routing,local)==local


@pytest.mark.parametrize('available',['none','empty','road'])
def test_missing_snap_frontier_after_zero_or_partial_download(tmp_path,monkeypatch,available):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key)
    a,b=(n-.00015,e-.00025),(n-.00015,e-.0015)
    north=(key[0]-1,key[1])
    road=osm([(n+.00015,a[1]),(n+.00015,b[1])],[((1,2),{})])
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    initial=TileRecord(key,(),time.time(),'test')
    requests=[];calls=[]
    def get_many(keys,**kwargs):
        requests.extend(keys)
        return tuple((k,initial,None) if k==key else
                     (k,TileRecord(k,tuple(road) if available=='road' else (),time.time(),'test'),None)
                     if k==north and available!='none' else (k,None,'osm_unavailable') for k in keys)
    monkeypatch.setattr(engine.provider,'get_many',get_many)
    original=engine._static
    def static(*args,**kwargs):
        calls.append(kwargs.get('last_loaded',False))
        return original(*args,**kwargs)
    monkeypatch.setattr(engine,'_static',static)
    out=engine.calculate((Position(a,'car',1.4,25.),Position(b,'car',1.4,25.)),(False,False),cache_only=True)
    assert north in requests
    if available=='road':
        assert out['route_available'],out
        assert north in engine.records
    else:
        assert out['route_available'] is False and out['status']=='waiting_for_osm_tiles',out
        assert out['map_reason']=='osm_unavailable' and out['search_pending'] is True,out
        assert not any(calls)
        assert len(engine.records)==(2 if available=='empty' else 1)


def test_sealed_snap_error_overrides_irrelevant_map_failure(tmp_path,monkeypatch):
    from custom_components.meetup.snapping import SnapError
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a,b=destination(center,270,100),destination(center,90,100)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,(),time.time(),'test')
    monkeypatch.setattr(engine,'_acquire',lambda *args,**kw:(0,'osm_unavailable'))
    def static(*args,**kwargs):
        exc=SnapError('no_public_vehicle_snap');exc.slot=0;exc.radius=100.
        raise exc
    monkeypatch.setattr(engine,'_static',static)
    out=engine.calculate((Position(a,'car',1.4,25.),Position(b,'car',1.4,25.)),(False,False),cache_only=True)
    assert out['route_available'] is False and out['status']=='no_common_path',out
    assert out['map_reason']=='no_public_vehicle_snap' and out['search_pending'] is False,out


def test_recovery_roots_survive_clean_append_and_static_optimization(tmp_path):
    from custom_components.meetup.tile_grid import Coverage,CAR_CAP
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,0.,20.);b=destination(center,90.,250.)
    c=destination(b,90.,1000.);d=destination(b,0.,800.);f=destination(c,0.,800.)
    points=[center,a,b,c,d,f]
    ways=[((1,2),{'highway':'footway'}),((3,5,6,4),{'highway':'footway'})]
    raw=osm(points,ways)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(raw),time.time(),'test')
    engine.near_groups=(None,None);engine.activate()
    positions=(Position(center,'walking',1.4,0.),Position(c,'walking',1.4,0.))
    run=search._SearchRun(engine,positions,(False,False),(0,1),None,(),5.,500.,500.,600.,10.,True,None,36,CAR_CAP,True,None)
    run.coverage=Coverage(frozenset({key}));run.recovered_traffic=()
    args=(positions,(0,1),None,5.,500.,500.,run.coverage,None)
    sources,target,result=engine._static(*args,allow_recovery=False)
    assert result is None
    run.sources,run.target,first=engine._last_resort(sources,target,run.coverage,None,5.,after_failure=True)
    assert first and run.sources[0].position_assumption_uncertain
    run._carry_recovery()
    roots,_=run._carried_roots()
    assert roots[0] and not roots[1]
    new_key=min(run.coverage.frontier())
    raw2=osm(points,ways+[((3,4),{'highway':'footway'})])
    engine.records[new_key]=TileRecord(new_key,tuple(raw2[:len(points)]+[raw2[-1]]),time.time(),'test')
    engine.activate();run.coverage=Coverage(frozenset(engine.records))
    carried,_=run._carried_roots()
    assert carried==roots
    ss,tt,improved=engine._static(positions,(0,1),None,5.,500.,500.,run.coverage,None,allow_recovery=False,carried=carried)
    assert improved and improved.seconds<first.seconds*.75
    assert ss[0].position_assumption_uncertain and all(a in ss[0].roots for a in roots[0])
    # Full recompile invalidates generation-local recovery IDs.
    engine._invalidate_graph_memos();engine.activate()
    assert run._carried_roots()==((),())


@pytest.mark.parametrize('delta,replace_current',[
    (-3e-13,False),(0.,False),(3e-13,False),(-.01,True)])
def test_restore_saved_does_not_discard_certificate_for_roundoff(delta,replace_current):
    from types import SimpleNamespace
    run=search._SearchRun.__new__(search._SearchRun)
    run.refresh=lambda:None
    run.enabled=();run.mobile=();run.radius=100.
    run.sources=();run.target=None;run.traffic=None;run.views=None;run.recovered_traffic=()
    run.result=SimpleNamespace(seconds=970.1759606666559,routes=())
    current=run.result
    run.meta={'within_tolerance':True,'conditional_map_within_tolerance':True}
    run.retained=False;run.pending=True;run.optional_stop=False;run.reason=None
    saved=search._Witness(SimpleNamespace(seconds=current.seconds+delta,routes=()),(),None,
                          search._FALLBACK_META,None,None,(),None,{},None)
    run.routes={():saved}
    assert run.restore_saved()
    assert run.retained is replace_current
    assert (run.result is saved.result) is replace_current
    assert run.meta['within_tolerance'] is not replace_current


@pytest.mark.parametrize('uncertain,retained,blocked,recovered,usable',[
    (False,False,False,(),True),(True,False,False,(),False),
    (False,True,False,(),False),(False,False,True,(),False),
    (False,False,False,(0,),False)])
def test_proof_usable_matches_finalization(uncertain,retained,blocked,recovered,usable):
    from types import SimpleNamespace
    run=search._SearchRun.__new__(search._SearchRun)
    run.sources=(SimpleNamespace(position_assumption_uncertain=uncertain),)
    run.target=None;run.retained=retained;run.blocked=blocked;run.recovered_traffic=recovered
    assert run._proof_usable() is usable


def test_conditional_bound_does_not_skip_frontier_for_uncertain_snap(tmp_path,monkeypatch):
    from custom_components.meetup.tile_grid import tile_area
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    a=destination(center,270.,600.);b=destination(a,0.,50.)
    c=destination(center,90.,600.);d=destination(c,0.,50.)
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.records[key]=TileRecord(key,tuple(osm([a,b,c,d],[((1,2),{}),((3,4),{})])),time.time(),'test')
    original=search.proof
    def conditional(*args,**kwargs):
        meta=original(*args,**kwargs)
        meta.update(conditional_map_within_tolerance=True,within_tolerance=True)
        return meta
    monkeypatch.setattr(search,'proof',conditional)
    original_frontier=engine._rank_frontier;calls=[]
    def frontier(*args,**kwargs):
        calls.append(True)
        return original_frontier(*args,**kwargs)
    monkeypatch.setattr(engine,'_rank_frontier',frontier)
    out=engine.calculate((Position(a,'walking',1.4,12.),Position(c,'stationary',1.4,0.)),(False,False),
                         radius=100.,max_area=tile_area(key),cache_only=True,max_extensions=0)
    assert out['route_available'] and out['position_assumption_uncertain'],out
    assert not out['within_tolerance'] and not out['conditional_map_within_tolerance']
    assert calls and out['map_reason']!='conditional_map_bound'


def test_car_recovery_replaces_root_in_geometric_order():
    points=[xy(0,y) for y in (0,20,40)]+[xy(100,y) for y in (0,20,40)]
    net=compile_network(osm(points,[((1,4),{}),((2,5),{}),((3,6),{})]))
    original=make_source(net,ConnectorGuard(net),points[0],'car',1.4,5.,100.)
    tried=set()
    second=search._retry_car(net,original,5.,105.,set(),None,tried=tried)
    third=search._retry_car(net,second,5.,105.,set(),None,tried=tried)
    assert [len(x.roots) for x in (original,second,third)]==[1,1,1]
    assert [x.roots[0].meters for x in (original,second,third)]==pytest.approx([0.,20.,40.],abs=.05)
    assert second.position_assumption_uncertain and third.position_assumption_uncertain
    assert all(x.roots[0].seconds==0. for x in (original,second,third))
    assert search._retry_car(net,third,5.,105.,set(),None,tried=tried)==third
    # A directed admissibility filter must still use the same nearest-first,
    # single-root selection (including public-road eligibility).
    directed=search._retry_car(net,original,5.,105.,(),None,last=True,
                               allowed=lambda e,q:net.car.edge_way[e]==102)
    assert directed.roots==third.roots and directed.position_assumption_uncertain


def test_car_recovery_never_reenters_previously_rejected_island(tmp_path):
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    points=[destination(destination(center,90.,x),0.,y) for x,ys in ((0.,(0.,10.,20.,30.)),(100.,(0.,10.,20.,30.)),(200.,(0.,10.,20.,30.,40.,50.,60.,70.))) for y in ys]
    net=compile_network(osm(points,[((1,2,3,4),{}),((5,6,7,8),{}),((9,10,11,12,13,14,15,16),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net;engine.guard=ConnectorGuard(net)
    coverage=search.Coverage(frozenset({key}));engine.open_index=search.OpenIndex.build(net,coverage)
    source=make_source(net,engine.guard,points[0],'car',1.4,1.,0.)
    target=prepare_target(net,engine.guard,points[8],1.)
    recovered,_,result=engine._last_resort((source,),target,coverage,None,1.,after_failure=True)
    assert result is not None
    assert len(recovered[0].roots)==1
    assert net.car.edge_way[recovered[0].roots[0].edge]==102
    assert recovered[0].position_assumption_uncertain



def test_last_resort_reuses_static_failure_and_tried_roots(tmp_path,monkeypatch):
    from test_core import src
    points=[xy(0,y) for y in (0,20,40)]+[xy(100,y) for y in (0,20,40)]
    net=compile_network(osm(points,[((1,4),{}),((2,5),{}),((3,6),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net;engine.guard=ConnectorGuard(net)
    coverage=search.Coverage(frozenset(point_tile(p) for p in points))
    engine.open_index=search.OpenIndex((),())
    original=src(net,points[0],'car',5.)
    tried={original.roots[0].edge}
    current=search._retry_car(net,original,5.,105.,(),None,tried=tried)
    target=prepare_target(net,engine.guard,points[2],1.)
    sources=(current,)
    failed={0:set(net.car.arcs(current.roots[0].edge))}
    engine.static_memo=(None,(sources,target,None),None,None,(failed,[tried],coverage.keys,5.))
    monkeypatch.setattr(engine,'_isolated_walk',lambda *args,**kw:None)
    actual=search.solve;calls=[]
    def solve(network,ss,*args,**kw):
        calls.append(ss)
        assert ss!=sources
        return actual(network,ss,*args,**kw)
    monkeypatch.setattr(search,'solve',solve)
    ss,_,result=engine._last_resort(sources,target,coverage,None,5.,after_failure=True)
    assert result is not None and len(calls)==1
    assert net.car.edge_way[ss[0].roots[0].edge]==102
    assert engine._last_resort(sources,target,coverage,None,5.,after_failure=True)[2] is result
    assert len(calls)==1


@pytest.mark.parametrize('stage',['walk_component','last'])
def test_shared_recovery_step_preserves_healthy_slots(tmp_path,stage):
    from test_core import src
    points=[xy(0),xy(20),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2),{'highway':'footway'}),((3,4),{'highway':'footway'})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net;engine.guard=ConnectorGuard(net)
    coverage=search.Coverage(frozenset(point_tile(p) for p in points))
    sources=(src(net,points[0],'walking',1.),src(net,points[2],'walking',1.))
    nodes={('walk',v) for v in net.walk.endpoints(sources[0].roots[0].edge)}
    island=(0,nodes,True)
    changed,_=engine._advance_slots(sources,None,stage,coverage,None,150.,{},island,[set(),set()])
    assert changed[1] is sources[1]
    if stage=='last':
        assert changed[0]!=sources[0] and changed[0].position_assumption_uncertain
        assert all(a.seconds>=a.meters/changed[0].walking_mps-1e-8 for a in changed[0].roots)


@pytest.mark.parametrize('same_starts',[False,True])
def test_static_witness_horizon_only_for_matching_start_hypothesis(tmp_path,monkeypatch,same_starts):
    from test_core import src
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2,3),{})]))
    engine=search.SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    engine.network=net;engine.guard=ConnectorGuard(net)
    engine.open_index=search.OpenIndex((),())
    engine.near_groups=(None,None)
    coverage=search.Coverage(frozenset(point_tile(p) for p in points))
    starts=tuple(src(net,p,'walking',10.) for p in (points[0],points[-1]))
    old=(starts,None,search.solve(net,starts))
    positions=(Position(points[0] if same_starts else points[1],'walking',1.4,None),Position(points[-1],'walking',1.4,None))
    actual=search.solve;limits=[]
    def counted(*args,**kw):
        limits.append(kw.get('max_seconds',float('inf')))
        return actual(*args,**kw)
    monkeypatch.setattr(search,'solve',counted)
    _,_,result=engine._static(positions,(0,1),None,10.,500.,500.,coverage,None,incumbent=old)
    assert result is not None
    if same_starts:assert limits==[old[2].seconds]
    else:assert limits==[float('inf')]
