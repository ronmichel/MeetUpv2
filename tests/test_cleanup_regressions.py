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
                          'parking:left:conditional':'no @ (Mo-Fr)','stopping:conditional':'no @ (Mo-Fr)'})])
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


def test_stalled_optional_search_does_not_consume_tiles_each_refresh(tmp_path,monkeypatch):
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
                    frontier_scores={},frontier_hints={},proof_scope='physical_lower_only')
        return meta
    monkeypatch.setattr(search,'proof',no_progress)
    positions=(Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.))
    first=engine.calculate(positions,(False,False),radius=10.,cache_only=True,max_area=1500.)
    assert first['route_available'] and first['map_reason']=='proof_stalled',first
    assert first['map_deferred'] and not first['search_pending'] and not first['within_tolerance']
    loaded=len(engine.records)
    second=engine.calculate(positions,(False,False),radius=10.,cache_only=True,max_area=1500.)
    assert second['route_available'] and second['map_reason']=='proof_stalled',second
    assert len(engine.records)==loaded and second['travel_seconds']==pytest.approx(first['travel_seconds'])


def test_diagnostics_preserve_new_statuses_without_private_data():
    for reason in ('proof_stalled','sealed_unreachable_conditional'):
        assert safe_result({'map_reason':reason,'uncertainty_status':'fixed_point_estimated',
                            'optimal_uncertainty_status':'time_limit','traffic_verified_alternative_gap_seconds':1.5,
                            'latitude':48.,'map_issues':['conditional_restriction_ignored']})=={
            'map_reason':reason,'uncertainty_status':'fixed_point_estimated','optimal_uncertainty_status':'time_limit',
            'traffic_verified_alternative_gap_seconds':1.5,'map_issues':['conditional_restriction_ignored']}
