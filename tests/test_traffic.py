import struct,zlib
from math import inf
import pytest
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.solver import solve
from custom_components.meetup.traffic.mvt import Feature,decode as mvt_decode
from custom_components.meetup.traffic.png import decode as png_decode
from custom_components.meetup.traffic.matching import Evidence,Matcher,TrafficCostView,Observation
from custom_components.meetup.traffic.scheduler import evaluate
from custom_components.meetup.overpass import FetchDeferred
from test_core import xy,osm,src
from test_storage import field,pack,zz


class FakeRun:
    def __init__(self):self.snapshot={};self.requests=0
    def get(self,kind,key):return self.snapshot.get((kind,key))


class FakeClient:
    strategy='vector'
    def __init__(self,features=(),error=None):self.features=features;self.error=error;self.run=FakeRun()
    def begin(self):return self.run
    def fetch(self,run,kind,key,**kwargs):
        if self.error:raise FetchDeferred(self.error)
        run.requests+=1;run.snapshot[kind,key]=self.features;return self.features


def mock_observations(monkeypatch,observe):
    monkeypatch.setattr(Matcher,'observe',observe)
    monkeypatch.setattr(Matcher,'bulk',lambda self,run,cancel=None:Evidence((a,observe(self,a,run)) for a in range(len(self.network.car.arc_edge))))


def test_vector_mapped_slowdown_and_unknown_separate():
    a,b=xy(0),xy(100);n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]));s=[src(n,a,'car')];t=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,s,t);assert static.seconds==pytest.approx(10,abs=1e-5)
    feature=Feature((a,b),'residential',.5,18.,False)
    r=evaluate(n,s,t,[True],FakeClient((feature,)),static=static,tolerance=.01)
    assert r.nominal.seconds==pytest.approx(20.,abs=1e-5)
    assert r.upper.seconds==pytest.approx(r.nominal.seconds)
    assert r.lower.seconds==pytest.approx(r.nominal.seconds)
    assert not r.incomplete and r.reason=='local_within_tolerance'
    missing=evaluate(n,s,t,[True],FakeClient(error='no_api_key'),static=static)
    assert missing.nominal is None and missing.candidate.seconds==static.seconds and missing.upper is None
    assert missing.incomplete and missing.reason=='no_api_key'


def test_evaluated_unmonitored_is_not_incomplete():
    a,b=xy(0),xy(100);n=compile_network(osm([a,b],[((1,2),{})]));s=[src(n,a,'car')];t=prepare_target(n,ConnectorGuard(n),b,1.);static=solve(n,s,t)
    r=evaluate(n,s,t,[True],FakeClient(),static=static)
    assert not r.incomplete and r.upper.seconds==static.seconds
    assert r.nominal.routes[0].arcs and all(r.observations.get(a).state=='unmonitored' for a in r.nominal.routes[0].arcs)


def test_directional_matching_no_opposite_closure():
    a,b=xy(0),xy(100);n=compile_network(osm([a,b],[((1,2),{})]));matcher=Matcher(n);run=FakeRun();feature=Feature((a,b),'residential',None,None,True)
    for key in matcher.tiles(0)|matcher.tiles(1):run.snapshot['vector',key]=(feature,)
    first=matcher.observe(0,run);second=matcher.observe(1,run)
    assert TrafficCostView(n.car,{0:first},'nominal').cost(0)==inf
    assert second.state=='unmonitored'


def test_mvt_actual_protobuf_and_wrong_layer():
    feature=field(3,2)+field(2,pack([0,0,1,1]))+field(4,pack([9,zz(10),zz(20),10,zz(100),zz(0)]))
    layer=field(1,b'Traffic flow')+field(2,feature)+field(3,b'road_category')+field(3,b'road_closure')+field(4,field(1,b'residential'))+field(4,field(7,1))+field(5,4096)+field(15,2)
    result=mvt_decode(field(3,layer),(13,4353,2847));assert len(result)==1 and result[0].closed and len(result[0].points)==2
    with pytest.raises(ValueError):mvt_decode(field(3,field(1,b'not flow')),(13,4353,2847))


def chunk(k,v):return struct.pack('>I',len(v))+k+v+struct.pack('>I',zlib.crc32(k+v)&0xffffffff)


@pytest.mark.parametrize('color,pixel,rgba',[(0,b'\x08',b'\x08\x08\x08\xff'),(4,b'\x08\x09',b'\x08\x08\x08\x09'),(2,b'\x2a\xe5\x7b',b'\x2a\xe5\x7b\xff'),(6,b'\x2a\xe5\x7b\xff',b'\x2a\xe5\x7b\xff')])
def test_png_types(color,pixel,rgba):
    raw=(b'\0'+pixel*256)*256
    blob=b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',256,256,8,color,0,0,0))+chunk(b'IDAT',zlib.compress(raw))+chunk(b'IEND',b'')
    size,out=png_decode(blob);assert size==256 and out==rgba*(256*256)
    with pytest.raises(ValueError):png_decode(blob[:-1]+bytes([blob[-1]^1]))

def test_seam_overlap_prefers_slower_rate_and_zoom():
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    matcher=Matcher(n,15);run=FakeRun()
    features=(Feature((a,b),'residential',.5,18.,False),
              Feature((a,b),'residential',.4,14.4,False))
    for k in matcher.tiles(0):
        assert k[0]==15
        run.snapshot['vector',k]=features
    o=matcher.observe(0,run)
    assert o.known
    assert TrafficCostView(n.car,{0:o}).cost(0)==pytest.approx(25.)
    assert all(sum(map(len,entry[1].rows.values()))==2 for entry in matcher.indices.values())
    assert matcher.observe(0,run)==o


def test_sparse_traffic_view_preserves_unknown_and_disabled():
    n=compile_network(osm([xy(0),xy(100),xy(200)],[((1,2,3),{})]))
    c=n.car
    upper=TrafficCostView(c,{0:Observation('unmonitored',1,1,1)},'upper')
    assert upper.cost(0)==c.arc_base_time[0] and upper.cost(1)==inf
    assert upper.states=={0:'unmonitored'}
    assert not upper.complete([1])
    disabled=TrafficCostView(c,{},'upper',enabled=False)
    assert disabled.costs==c.arc_base_time and disabled.complete([1])

def test_endpoint_spill_does_not_discard_real_closure():
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes'})]))
    matcher=Matcher(n);run=FakeRun()
    spill=Feature((xy(-50),xy(1)),'residential',None,None,True)
    real=Feature((xy(40),xy(60)),'residential',None,None,True)
    for k in matcher.tiles(0):run.snapshot['vector',k]=(spill,real)
    o=matcher.observe(0,run)
    assert not o.known
    assert TrafficCostView(n.car,{0:o}).cost(0)==inf


@pytest.mark.parametrize('limit,cap,base_speed',[('none',160,160),('120',160,120),('none',200,200),('180',200,180),('',160,160)])
def test_motorway_speed_model(limit,cap,base_speed):
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'highway':'motorway','maxspeed':limit,'oneway':'yes'})]),max_speed_mps=cap/3.6)
    c=n.car;length=c.arc_len[0];base=length/(base_speed/3.6)
    assert c.arc_base_time[0]==pytest.approx(base)
    assert TrafficCostView(c,{},'lower').cost(0)==pytest.approx(base)
    assert TrafficCostView(c,{},'nominal').cost(0)==pytest.approx(base)
    assert TrafficCostView(c,{},'upper').cost(0)==inf
    m=Matcher(n);run=FakeRun()
    for k in m.tiles(0):run.snapshot['vector',k]=()
    for kind in ('lower','nominal','upper'):
        assert TrafficCostView(c,m.bulk(run),kind).cost(0)==pytest.approx(base)
        assert TrafficCostView(c,{0:m.observe(0,run)},kind).cost(0)==pytest.approx(base)
    for reported in (120.,140.,190.):
        run=FakeRun()
        for k in m.tiles(0):run.snapshot['vector',k]=(Feature((a,b),'motorway',1.,reported,False),)
        obs=m.observe(0,run);assert obs.known
        for kind in ('lower','nominal','upper'):
            assert TrafficCostView(c,{0:obs},kind).cost(0)==pytest.approx(length/(min(base_speed,reported)/3.6))


def test_connected_closure_spill_does_not_close_next_edge():
    a,b,c=xy(0),xy(100),xy(200)
    n=compile_network(osm([a,b,c],[((1,2,3),{'oneway':'yes'})]))
    m=Matcher(n);run=FakeRun()
    for k in m.tiles(0)|m.tiles(1):
        run.snapshot['vector',k]=(Feature((a,xy(101)),'residential',None,None,True),)
    first,second=m.observe(0,run),m.observe(1,run)
    assert TrafficCostView(n.car,{0:first}).cost(0)==inf
    assert second.state=='unmonitored'


@pytest.mark.parametrize('expired',[False,True])
def test_pinned_traffic_closure_reopens_geographic_search(tmp_path,monkeypatch,expired):
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from time import time
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key)
    edge=((s+n)/2,e)
    a=destination(edge,270,240);b=destination(a,0,100)
    c=destination(edge,90,120);d=destination(c,0,100)
    other=point_tile(c)
    assert point_tile(a)==point_tile(b)==key and other!=key
    raw=osm([a,b,c,d],[((1,2),{'maxspeed':'36'}),((1,3),{'maxspeed':'36'}),((2,4),{'maxspeed':'36'}),((3,4),{'maxspeed':'36'})])
    disk=TileDisk(tmp_path)
    disk.write(TileRecord(key,tuple(raw[:-1]),time(),'test'))
    disk.write(TileRecord(other,tuple(raw[:4]+raw[5:]),time(),'test'))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    positions=(Position(a,'car',1.4,0.),Position(b,'car',1.4,0.))
    static=engine.calculate(positions,[False,False],radius=5.,car_recovery=0,cache_only=True,tolerance=.1)
    assert static['route_available'] and static['loaded_tiles']==1,static
    class Client(FakeClient):
        def __init__(self):
            super().__init__((Feature((a,b),'residential',None,None,True),Feature((b,a),'residential',None,None,True)))
            self.begins=0
            self.fetched=[]
        def begin(self):
            self.begins+=1
            return super().begin()
        def fetch(self,run,kind,key,**kwargs):
            self.fetched.append((kind,key))
            return super().fetch(run,kind,key,**kwargs)
    client=Client()
    if expired:
        from custom_components.meetup.traffic import scheduler
        clock=[0.];monkeypatch.setattr(scheduler,'monotonic',lambda:clock[0])
        original=Matcher.observe
        def observe(self,arc,run):
            value=original(self,arc,run)
            if value.state=='closed' or any(nom==inf for _,_,_,nom,_ in value.pieces):clock[0]=16.
            return value
        monkeypatch.setattr(Matcher,'observe',observe)
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path),client)
    result=engine.calculate(positions,[True,True],radius=5.,car_recovery=0,tolerance=.1,max_extensions=8)
    assert result['route_available'],result
    assert result['loaded_tiles']>=2 and result['travel_seconds']>static['travel_seconds']+10,result
    assert client.begins==1
    assert len(client.fetched)==len(set(client.fetched))>0


def test_confirmed_blocked_start_recovery_respects_accuracy():
    from custom_components.meetup.traffic.scheduler import TrafficSession
    from custom_components.meetup.snapping import traffic_entry_domain
    a,b,c,d=xy(0),xy(100),xy(0,20),xy(100,20)
    n=compile_network(osm([a,b,c,d],[((1,2),{'oneway':'yes','foot':'no'}),((3,4),{'oneway':'yes'}),((2,4),{'oneway':'yes','foot':'no'})]))
    s=src(n,a,'car',1.)
    # Force the normal exact snap for this evidence test.
    from dataclasses import replace
    from custom_components.meetup.snapping import Attachment
    s=replace(s,roots=(Attachment('car',0,0.,a,0.,0.),))
    target=prepare_target(n,ConnectorGuard(n),d,1.)
    client=FakeClient((Feature((a,b),'residential',None,None,True),Feature((c,d),'residential',.8,24.,False)))
    session=TrafficSession(client.begin());m=Matcher(n)
    for k in m.tiles(0)|m.tiles(1):client.fetch(session.run,'vector',k)
    traffic=evaluate(n,[s],target,[True],client,static=solve(n,[s],target),session=session)
    assert traffic.nominal is None
    from custom_components.meetup.search import SearchEngine
    engine=SearchEngine(None,None);engine.network=n
    allowed=traffic_entry_domain(n,s,target,session,client)
    assert allowed is not None
    recovered,_=engine._advance_slots((s,),target,'entry',None,None,100.,{},None,[set()],entries={0:(25.,150.,allowed)})
    changed=tuple(i for i,x in enumerate(recovered) if x!=s)
    assert changed==(0,) and recovered[0].roots[0].edge==1
    assert recovered[0].roots[0].seconds==0 and recovered[0].recovered
    wide,_=engine._advance_slots((s,),target,'entry',None,None,100.,{},None,[set()],entries={0:(10.,150.,allowed)})
    changed=tuple(i for i,x in enumerate(wide) if x!=s)
    assert changed==(0,) and wide[0].position_assumption_uncertain and wide[0].free_radius>=150.
    assert not recovered[0].position_assumption_uncertain
    assert engine._advance_slots((s,),target,'entry',None,None,100.,{},None,[set()],entries={})[0]==(s,)


def test_upper_does_not_park_early_when_target_arrival_is_unknown():
    a,b,c=xy(0),xy(100),xy(200)
    n=compile_network(osm([a,b,c],[((1,2,3),{'oneway':'yes','maxspeed':'36'})]))
    sources=[src(n,a,'car',1.)];target=prepare_target(n,ConnectorGuard(n),c,5.)
    nominal=solve(n,sources,target,cost_views=[TrafficCostView(n.car,{},'nominal')])
    from dataclasses import replace
    reference=tuple(replace(p,nodes=(node,)) for p,node in zip(nominal.parkings,nominal.parked_nodes))
    upper=TrafficCostView(n.car,{0:Observation('unmonitored',1,1,1)},'upper')
    assert solve(n,sources,target,cost_views=[upper],parking_reference=reference) is None


def test_shared_monthly_budgets_reset_on_utc_billing_day(tmp_path,monkeypatch):
    from custom_components.meetup.traffic import client as tc
    from datetime import datetime,timezone
    import json
    def stamp(y,m,d,h=0):return datetime(y,m,d,h,tzinfo=timezone.utc).timestamp()
    monkeypatch.setattr(tc,'time',lambda:stamp(2026,12,2,23))
    a=tc.TrafficClient.shared('test-key',tmp_path,vector_limit=1,raster_limit=2,reset_day=3)
    b=tc.TrafficClient.shared('test-key',tmp_path,vector_limit=1,raster_limit=2,reset_day=3,strategy='raster')
    assert a.account is b.account
    a.account.reserve('vector')
    with pytest.raises(FetchDeferred,match='request_budget'):b.account.reserve('vector')
    b.account.reserve('raster');a.account.reserve('raster')
    with pytest.raises(FetchDeferred,match='request_budget'):a.account.reserve('raster')
    monkeypatch.setattr(tc,'time',lambda:stamp(2026,12,3))
    a.account.reserve('vector');b.account.reserve('raster')
    assert len(json.loads(a.account.ledger.read_text()))==2
    assert 'test-key' not in str(a.account.ledger)
    with pytest.raises(ValueError):tc.TrafficClient.shared('test-key',tmp_path,reset_day=4)
    other=tc.TrafficClient.shared('other-key',tmp_path,vector_limit=1)
    other.account.reserve('vector')


def test_shared_traffic_fetch_and_pinned_ttl(tmp_path,monkeypatch):
    from custom_components.meetup.traffic import client as tc
    from concurrent.futures import ThreadPoolExecutor
    from threading import Barrier
    import json
    clock=[100.]
    monkeypatch.setattr(tc,'monotonic',lambda:clock[0])
    a=tc.TrafficClient.shared('key',tmp_path,ttl=300);b=tc.TrafficClient.shared('key',tmp_path,ttl=300)
    class Response:
        headers={'Cache-Control':'max-age=60'}
        def __enter__(self):return self
        def __exit__(self,*args):pass
        def read(self,n):return b'fixture'
    class Opener:
        calls=0
        def open(self,*args,**kw):
            self.calls+=1;return Response()
    opener=Opener();a.account.opener=opener
    monkeypatch.setattr(tc.mvt,'decode',lambda raw,tile:('decoded',))
    key=(13,1,1);ra=a.begin();rb=b.begin()
    barrier=Barrier(2)
    def fetch(args):
        client,run=args;barrier.wait();return client.fetch(run,'vector',key)
    with ThreadPoolExecutor(2) as ex:assert list(ex.map(fetch,[(a,ra),(b,rb)]))==[('decoded',),('decoded',)]
    assert opener.calls==1 and ra.requests+rb.requests==1
    clock[0]+=61
    assert a.fetch(ra,'vector',key)==('decoded',) and opener.calls==1
    fresh=a.begin();assert fresh.get('vector',key) is None
    assert a.fetch(fresh,'vector',key)==('decoded',) and opener.calls==2
    assert ra.snapshot['vector',key] is not fresh.snapshot['vector',key]
    assert a.fetch(ra,'vector',key)==('decoded',) and opener.calls==2
    a.cache.clear();assert a.account.ledger.is_file()
    assert sum(v[0] for v in json.loads(a.account.ledger.read_text()).values())==2


def test_pure_raster_never_requests_vector():
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    target=prepare_target(n,ConnectorGuard(n),b,1.)
    sources=[src(n,a,'car',1.)]
    class Raster(FakeClient):
        strategy='raster'
        def fetch(self,run,kind,key,**kwargs):
            assert kind=='raster'
            run.requests+=1
            run.snapshot[kind,key]=(512,bytes((255,193,5,255))*512*512)
    client=Raster();r=evaluate(n,sources,target,[True],client,static=solve(n,sources,target))
    assert r.nominal and r.nominal.seconds>10 and not r.incomplete and r.upper is None
    assert client.run.requests>0

def test_distant_zero_drive_keeps_geographic_car_start(tmp_path):
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from time import time
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key)
    a=destination(((s+n)/2,(w+e)/2),270,600)
    b=destination(a,90,100);c=destination(a,0,20);d=destination(c,90,1000)
    # A foot-accessible closed spur and a parallel open public road.
    raw=osm([a,b,c,d],[((1,2),{'oneway':'yes','maxspeed':'36'}),((3,4),{'oneway':'yes','maxspeed':'36'}),((2,4),{'maxspeed':'36'})])
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(raw),time(),'test'))
    client=FakeClient((Feature((a,b),'residential',None,None,True),))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path),client)
    positions=(Position(a,'car',1.4,25.),Position(d,'stationary',1.4,0.,True))
    r=engine.calculate(positions,[True,False],radius=1.,car_recovery=50.,max_extensions=0)
    assert r['route_available'] and not r['traffic_gps_recovery_assumed'],r
    assert r['travel_seconds']>100.
    assert not r['traffic_gps_recovery_sources']


def test_flexible_meeting_keeps_geographic_car_start(tmp_path):
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from time import time
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key)
    a=destination(((s+n)/2,(w+e)/2),270,600)
    b=destination(a,90,100);c=destination(a,0,20);d=destination(c,90,1000)
    raw=osm([a,b,c,d],[((1,2),{'oneway':'yes','maxspeed':'36'}),((3,4),{'oneway':'yes','maxspeed':'36'}),((2,4),{'maxspeed':'36'})])
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(raw),time(),'test'))
    def calculate(accuracy):
        client=FakeClient((Feature((a,b),'residential',None,None,True),))
        engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path),client)
        return engine.calculate((Position(a,'car',1.4,accuracy),Position(d,'walking',1.4,0.)),[True,False],radius=1.,car_recovery=50.,max_extensions=0,tolerance=.1)
    original=calculate(0.);recovered=calculate(25.)
    assert original['route_available'] and original['individual_seconds'][0]==0.,original
    assert recovered['route_available'] and not recovered['traffic_gps_recovery_assumed'],recovered
    assert recovered['individual_seconds'][0]==0.
    assert recovered['travel_seconds']==pytest.approx(original['travel_seconds'])


def test_matcher_reuses_only_identical_pinned_vector_payloads(monkeypatch):
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes'})]))
    client=FakeClient();m=Matcher.shared(n,client)
    for k in m.tiles(0):client.run.snapshot['vector',k]=()
    first=m.observe(0,client.run)
    assert first.state=='unmonitored'
    assert Matcher.shared(n,client).observe(0,client.run) is first
    for k in m.tiles(0):client.run.snapshot['vector',k]=(Feature((a,b),'residential',None,None,True),)
    second=m.observe(0,client.run)
    assert second is not first and TrafficCostView(n.car,{0:second}).cost(0)==inf
    assert m.size<=m.limit


@pytest.mark.parametrize('zoom',[12,13,14])
def test_repeat_traffic_search_preserves_witness_priority(tmp_path,zoom):
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from time import time
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2)
    b=destination(a,90,100)
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(osm([a,b],[((1,2),{'maxspeed':'36'})])),time(),'test'))
    client=FakeClient();client.zoom=zoom
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path),client)
    positions=(Position(a,'car',1.4,0.),Position(b,'stationary',1.4,0.,True))
    first=engine.calculate(positions,[True,False],radius=1.,car_recovery=0,max_extensions=0)
    assert first['route_available'] and engine.witness_tiles,first
    requests=client.run.requests
    second=engine.calculate(positions,[True,False],radius=1.,car_recovery=0,max_extensions=0,traffic_cache_only=True)
    assert second['route_available'] and second['travel_seconds']==pytest.approx(first['travel_seconds'])
    assert client.run.requests==requests


def test_disabled_geometry_cache_still_matches_correctly():
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes'})]))
    m=Matcher(n,cache_mib=0);run=FakeRun()
    for k in m.tiles(0):run.snapshot['vector',k]=()
    assert m.observe(0,run).state=='unmonitored'
    assert not m.indices and not m.required


def test_witness_prefetch_shares_quota_and_skips_unneeded_tiles(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    sources=[src(n,a,'car')];target=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,sources,target);client=FakeClient();m=Matcher.shared(n,client)
    session=scheduler.TrafficSession(client.begin(),preferred=set(m.tiles(0))|{(13,0,0)})
    calls=[];original=scheduler.solve
    def trace(*args,**kwargs):
        calls.append('solve');return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',trace)
    original_fetch=client.fetch
    def fetch(run,kind,key,**kwargs):
        calls.append(('fetch',key));return original_fetch(run,kind,key,**kwargs)
    client.fetch=fetch
    r=scheduler.evaluate(n,sources,target,[True],client,static=static,session=session,max_requests=1)
    assert r.nominal and session.prefetched and client.run.requests==1
    assert calls[0][0]=='fetch' and calls[0][1] in m.tiles(0)
    assert ('fetch',(13,0,0)) not in calls

def test_account_reload_updates_limits_without_gc_and_keeps_usage(tmp_path):
    from custom_components.meetup.traffic.client import TrafficClient
    a=TrafficClient.shared('key',tmp_path,entry_id='one',vector_limit=3)
    b=TrafficClient.shared('key',tmp_path,entry_id='two',vector_limit=3)
    a.account.reserve('vector')
    a.close()
    with pytest.raises(ValueError):TrafficClient.shared('key',tmp_path,entry_id='one',vector_limit=1)
    b.close()
    new=TrafficClient.shared('key',tmp_path,entry_id='one',vector_limit=1,reset_day=2)
    assert new.account is a.account and new.account.limits==(1,190000,2)
    with pytest.raises(FetchDeferred,match='request_budget'):new.account.reserve('vector')
    with pytest.raises(FetchDeferred,match='client_closed'):a.fetch(a.begin(),'vector',(13,1,1))
    # A repeated close of the old instance must not unregister its replacement.
    a.close()
    assert new.account.clients['one'] is new
    with pytest.raises(ValueError):TrafficClient.shared('key',tmp_path,entry_id='two',vector_limit=3)
    new.close()


@pytest.mark.parametrize('strategy',['vector','raster'])
def test_pure_traffic_budget_stops_after_first_rejection(strategy):
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    sources=[src(n,a,'car')];target=prepare_target(n,ConnectorGuard(n),b,1.)
    class Limited(FakeClient):
        calls=0
        def fetch(self,*args,**kw):
            self.calls+=1;raise FetchDeferred('request_budget')
    client=Limited();client.strategy=strategy
    r=evaluate(n,sources,target,[True],client,static=solve(n,sources,target))
    assert r.nominal is None and r.candidate is not None and r.reason=='request_budget' and client.calls==1


def test_cancelled_reload_cannot_replace_live_registration(tmp_path):
    from custom_components.meetup.traffic.client import TrafficClient
    live=TrafficClient.shared('key',tmp_path,entry_id='one',vector_limit=1)
    def cancelled():raise InterruptedError
    with pytest.raises(InterruptedError):
        TrafficClient.shared('key',tmp_path,entry_id='one',vector_limit=2,cancel=cancelled)
    assert live.account.clients['one'] is live and live.account.limits[0]==1
    assert not live._closed


@pytest.mark.parametrize('cache_mib',[0,0.0001])
def test_large_or_disabled_matcher_reuses_index_within_run(monkeypatch,cache_mib):
    from custom_components.meetup.traffic import matching
    a,b,c=xy(0),xy(100),xy(200)
    n=compile_network(osm([a,b,c],[((1,2,3),{'oneway':'yes'})]))
    matcher=Matcher(n,cache_mib=cache_mib);run=FakeRun()
    features=(Feature((a,b,c),'residential',None,None,False),)
    keys=set().union(*(matcher.tiles(i) for i in range(len(n.car.arc_edge))))
    for k in keys:run.snapshot['vector',k]=features
    original=matching._SegmentIndex;calls=[]
    def traced(*args):calls.append(args[0]);return original(*args)
    monkeypatch.setattr(matching,'_SegmentIndex',traced)
    for _ in range(3):
        for i in range(len(n.car.arc_edge)):matcher.observe(i,run)
    assert len(calls)==len(keys) and not matcher.indices
    other=Matcher(n,cache_mib=0)
    other.observe(0,run)
    assert len(calls)==len(keys)


def test_vector_match_append_rechecks_observation_dependencies():
    a,b=xy(0),xy(100)
    elements=osm([a,b],[((1,2),{'oneway':'yes'})])
    n=compile_network(elements);client=FakeClient();run=client.begin();m=Matcher.shared(n,client)
    payload=(Feature((a,b),'residential',.5,18.,False),)
    for k in m.tiles(0):run.snapshot['vector',k]=payload
    first=m.observe(0,run);assert first.known
    def extra(p,q,offset):
        return [{'type':'node','id':offset,'lat':p[0],'lon':p[1]},
                {'type':'node','id':offset+1,'lat':q[0],'lon':q[1]},
                {'type':'way','id':offset+2,'nodes':[offset,offset+1],'tags':{'highway':'residential','oneway':'yes'}}]
    far=compile_network(extra(xy(1000),xy(1100),1000),n)
    far_matcher=Matcher.shared(far,client)
    assert far_matcher.observe(0,run)==first
    assert all(far_matcher.indices[k][1] is not m.indices[k][1] for k in m.indices)
    close=compile_network(extra(xy(0,5),xy(100,5),2000),far)
    changed=Matcher.shared(close,client).observe(0,run)
    assert changed==Matcher(close).observe(0,run)
    assert changed.state=='ambiguous'
    for k in m.tiles(0):run.snapshot['vector',k]=()
    assert Matcher.shared(close,client).observe(0,run).state=='unmonitored'


@pytest.mark.parametrize('mode',['car','taxi'])
@pytest.mark.parametrize('fixed',[False,True])
def test_traffic_changes_match_fresh_routes(mode,fixed):
    p=[xy(0),xy(50),xy(100),xy(50,50)]
    raw=osm(p,[((1,2,3),{'maxspeed':'36'}),((1,4,3),{'maxspeed':'36'})])
    n=compile_network(raw);s=tuple(src(n,q,mode,1.) for q in (p[:1] if fixed else (p[0],p[2])))
    target=prepare_target(n,ConnectorGuard(n),p[2],1.,taxi=mode=='taxi') if fixed else None
    base=solve(n,s,target,cost_views=(TrafficCostView(n.car,{},'nominal'),)*len(s))
    assert base
    a=base.routes[0].arcs[0]
    for observations in ({a:Observation('vector',3.,3.,3.)},{a:Observation('closed')},{}):
        view=TrafficCostView(n.car,observations,'nominal')
        resumed=solve(n,s,target,cost_views=(view,)*len(s))
        cold=compile_network(raw)
        fresh=solve(cold,s,target,cost_views=(TrafficCostView(cold.car,observations,'nominal'),)*len(s))
        assert resumed and fresh
        assert resumed.seconds==pytest.approx(fresh.seconds)
        assert resumed.individual_seconds==pytest.approx(fresh.individual_seconds)


def test_fixed_taxi_identical_lower_nominal_and_verified_upper_reuse(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    starts=(src(n,a,'taxi'),);goal=prepare_target(n,ConnectorGuard(n),b,1.,taxi=True)
    static=solve(n,starts,goal);calls=[]
    original=scheduler.solve
    def counted(*args,**kwargs):
        calls.append(tuple(v.kind if v else None for v in kwargs.get('cost_views',())))
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',counted)
    result=evaluate(n,starts,goal,[True],FakeClient((Feature((a,b),'residential',.5,18.,False),)),static=static,tolerance=.01)
    assert result.nominal and result.upper and result.lower
    assert result.nominal.seconds==pytest.approx(20.)
    assert result.upper.seconds==pytest.approx(result.lower.seconds)
    assert not result.incomplete
    assert ('lower',) not in calls


def test_free_upper_search_does_not_explore_outside_certificate_horizon(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(1000)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    sources=[src(n,a,'taxi',1.),src(n,b,'taxi',1.)]
    static=solve(n,sources)
    original=scheduler.solve;limits=[]
    def traced(*args,**kwargs):
        views=kwargs.get('cost_views',())
        if any(v is not None and v.kind=='upper' for v in views):limits.append(kwargs.get('max_seconds',inf))
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',traced)
    result=scheduler.evaluate(n,sources,None,[True,True],FakeClient(error='no_api_key'),static=static,tolerance=.1)
    assert result.nominal and result.nominal.seconds>=static.seconds
    assert all(not r.arcs for r in result.nominal.routes)
    assert not result.incomplete and result.upper is None
    assert not limits  # no pessimistic solve for an unverified candidate


def test_identical_pinned_free_traffic_refresh_reuses_solve_but_new_evidence_invalidates(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(1000)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    sources=[src(n,a,'taxi',1.),src(n,b,'taxi',1.)]
    static=solve(n,sources);client=FakeClient(error='no_api_key')
    original=scheduler.solve;calls=[]
    def traced(*args,**kwargs):
        calls.append(kwargs.get('cost_views'));return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',traced)
    first=scheduler.evaluate(n,sources,None,[True,True],client,static=static,tolerance=.1)
    assert first.nominal and not first.incomplete and calls
    assert all(not r.arcs for r in first.nominal.routes)
    calls.clear()
    second=scheduler.evaluate(n,sources,None,[True,True],client,static=static,tolerance=.1)
    assert second.nominal.seconds==first.nominal.seconds and not second.incomplete
    assert not calls
    # A fresh vector payload is different evidence, even at identical GPS.
    from custom_components.meetup.traffic.mvt import Feature
    fresh=FakeClient((Feature((a,b),'residential',.5,18.,False),))
    third=scheduler.evaluate(n,sources,None,[True,True],fresh,static=static,tolerance=.1)
    assert calls and third.nominal
    assert third.nominal.seconds<first.nominal.seconds and any(r.arcs for r in third.nominal.routes)


def test_cleanup_shared_interval_cost_handles_infinite_base_without_nan():
    from custom_components.meetup.traffic.matching import interval_cost
    pieces=((.25,.75,12.),)
    assert interval_cost(inf,pieces,.25,.75)==6.
    assert interval_cost(inf,pieces,.25,.25)==0.
    assert interval_cost(inf,pieces,0.,.75)==inf
    assert interval_cost(8.,pieces,0.,1.)==10.

def test_verified_strict_car_upper_reuses_route_and_rematches_moved_gps(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    goal=prepare_target(n,ConnectorGuard(n),b,1.)
    client=FakeClient((Feature((a,b),'residential',.5,18.,False),))
    for k in Matcher.shared(n,client).tiles(0):client.run.snapshot['vector',k]=client.features
    original=scheduler.solve;calls=[]
    def counted(*args,**kwargs):
        calls.extend(v.kind for v in kwargs.get('cost_views',()) if v is not None)
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',counted)
    for x in (0.,5.):
        starts=(src(n,xy(x),'car',1.),)
        result=evaluate(n,starts,goal,[True],client,static=solve(n,starts,goal),tolerance=.01)
        assert result.upper and result.nominal and not result.incomplete
        assert result.upper.seconds==pytest.approx(result.nominal.seconds,abs=1e-6)
        assert result.nominal.seconds==pytest.approx((100.-x)/5.,abs=1e-5)
    assert 'upper' not in calls
    # Fresh evidence must supersede the warm observation, not its old speed.
    fast=FakeClient((Feature((a,b),'residential',1.,36.,False),))
    for k in Matcher.shared(n,fast).tiles(0):fast.run.snapshot['vector',k]=fast.features
    refreshed=evaluate(n,starts,goal,[True],fast,static=solve(n,starts,goal),tolerance=.01)
    assert refreshed.nominal.seconds==pytest.approx(9.5,abs=1e-5)

def test_traffic_deadline_keeps_only_completed_nominal_and_retries(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);client=FakeClient()
    clock=[0.];monkeypatch.setattr(scheduler,'monotonic',lambda:clock[0])
    mock_observations(monkeypatch,lambda *args:Observation('ambiguous',1.25,2.,inf,coverage_checked=True))
    original=scheduler.solve;calls=[]
    def interrupted(*args,**kwargs):
        role=kwargs['cost_views'][0].kind;calls.append(role)
        if role=='lower':
            clock[0]=16.;kwargs['cancel']()
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',interrupted)
    result=evaluate(n,starts,goal,[True],client,static=static,tolerance=.01,optimization_remaining=lambda:15.-clock[0])
    assert result.reason=='time_limit' and not result.incomplete
    assert result.nominal and result.nominal.seconds==pytest.approx(20.)
    assert result.lower is None and result.upper is None
    assert calls==['optimistic','lower'] and 'lower' not in n._checked_traffic_memo[1]
    calls.clear();clock[0]=0.
    repeated=evaluate(n,starts,goal,[True],client,static=static,tolerance=.01,optimization_remaining=lambda:15.-clock[0])
    assert repeated.nominal==result.nominal and calls==['lower']
    clock[0]=0.;monkeypatch.setattr(scheduler,'solve',original)
    mock_observations(monkeypatch,lambda *args:Observation('unmonitored',1.,1.,1.))
    retry=evaluate(n,starts,goal,[True],client,static=static,tolerance=.01)
    assert retry.reason=='local_within_tolerance' and retry.nominal.seconds==pytest.approx(10.)


def test_traffic_deadline_never_reuses_previous_route_after_closure(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);client=FakeClient()
    initial=evaluate(n,starts,goal,[True],client,static=static,tolerance=.01)
    assert initial.nominal and initial.reason=='local_within_tolerance'
    clock=[0.];monkeypatch.setattr(scheduler,'monotonic',lambda:clock[0])
    # The new closure belongs to a different pinned vector payload.
    client.run.snapshot.clear()
    client.features=(Feature((a,b),'residential',None,None,True),)
    mock_observations(monkeypatch,lambda *args:Observation('closed'))
    original=scheduler.solve
    def interrupted(*args,**kwargs):
        clock[0]=16.
        assert kwargs['cost_views'][0].kind=='optimistic'
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',interrupted)
    result=evaluate(n,starts,goal,[True],client,static=static,tolerance=.01,optimization_remaining=lambda:15.-clock[0])
    assert result.reason in ('time_limit','local_within_tolerance','optimality_unproven')
    assert result.nominal and not result.nominal.routes[0].arcs
    assert result.nominal.seconds>initial.nominal.seconds
    if result.reason!='local_within_tolerance':assert result.lower is None and result.upper is None


def test_traffic_deadline_does_not_swallow_external_cancellation(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);clock=[0.];cancelled=[False]
    monkeypatch.setattr(scheduler,'monotonic',lambda:clock[0])
    mock_observations(monkeypatch,lambda *args:Observation('unknown',1.,2.,inf))
    def cancel():
        if cancelled[0]:raise InterruptedError
    def interrupted(*args,**kwargs):
        cancelled[0]=True;clock[0]=16.;kwargs['cancel']()
    monkeypatch.setattr(scheduler,'solve',interrupted)
    with pytest.raises(InterruptedError):
        evaluate(n,starts,goal,[True],FakeClient(),static=static,cancel=cancel)

def test_traffic_deadline_still_validates_new_nominal_arcs(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b,c=xy(0),xy(100),xy(50,80)
    n=compile_network(osm([a,b,c],[((1,2),{'maxspeed':'36'}),((1,3,2),{'maxspeed':'36'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);blocked=set(static.routes[0].arcs)
    clock=[0.];monkeypatch.setattr(scheduler,'monotonic',lambda:clock[0])
    def observe(self,arc,run):
        clock[0]=16.
        return Observation('closed') if arc in blocked else Observation('unmonitored',1.,1.,1.)
    mock_observations(monkeypatch,observe)
    result=evaluate(n,starts,goal,[True],FakeClient(),static=static,tolerance=.01,optimization_remaining=lambda:15.-clock[0])
    assert result.nominal and result.reason=='local_within_tolerance'
    arcs=set(result.nominal.routes[0].arcs)
    assert arcs and not arcs&blocked and arcs<=result.observations.keys()
    assert result.lower and result.upper and not result.incomplete
    assert result.lower.seconds==pytest.approx(result.upper.seconds)

def test_paid_zero_drive_taxi_access_requires_stop_evidence():
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'foot':'no','oneway':'yes','maxspeed':'36'})]))
    starts=(src(n,xy(50,2),'taxi',20.),)
    assert all(s.roots[0].graph=='car' and s.roots[0].seconds>0 for s in starts)
    static=solve(n,starts)
    assert static and all(not r.arcs for r in static.routes)
    client=FakeClient((Feature((a,b),'residential',None,None,True),))
    result=evaluate(n,starts,None,[True],client,static=static,tolerance=.01)
    assert result.observations and result.upper is None
    assert result.reason!='local_within_tolerance'

def test_taxi_egress_changes_when_unused_stop_arc_closes(monkeypatch):
    from custom_components.meetup.csr_graph import STOP
    points=[xy(0),xy(100),xy(1000),xy(1100),xy(1000,100)]
    raw=osm(points,[((1,2),{'oneway':'yes','maxspeed':'36'}),
                    ((2,3),{'highway':'motorway','oneway':'yes','maxspeed':'120'}),
                    ((3,4),{'oneway':'yes','maxspeed':'36'}),
                    ((3,5),{'highway':'footway'}),((2,5),{'highway':'footway'})])
    n=compile_network(raw);starts=(src(n,points[0],'taxi',1.),)
    goal=prepare_target(n,ConnectorGuard(n),points[-1],1.,taxi=True)
    view=TrafficCostView(n.car,{},'nominal')
    first=solve(n,starts,goal,cost_views=(view,))
    assert first and first.routes[0].arcs and not n.car.arc_flags[first.routes[0].arcs[-1]]&STOP
    stop_arc=next(a for a,e in enumerate(n.car.arc_edge) if n.car.edge_way[e]==102)
    assert stop_arc not in first.routes[0].arcs
    closed=TrafficCostView(n.car,{stop_arc:Observation('closed')},'nominal')
    warm=solve(n,starts,goal,cost_views=(closed,))
    cold=solve(n,starts,goal,cost_views=(closed,),reuse=False)
    assert warm and cold and warm.seconds==pytest.approx(cold.seconds)
    assert cold.seconds>first.seconds
    mock_observations(monkeypatch,lambda self,a,run:Observation('closed') if a==stop_arc else Observation('unmonitored',1.,1.,1.))
    traffic=evaluate(n,starts,goal,[True],FakeClient(),static=solve(n,starts,goal),tolerance=.01)
    assert stop_arc in traffic.observations
    assert traffic.nominal and traffic.nominal.seconds==pytest.approx(cold.seconds)


def test_validated_checkpoint_precedes_optional_proof_timeout(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);client=FakeClient();saved=[]
    mock_observations(monkeypatch,lambda self,a,run:Observation('ambiguous',1.25,2.,inf,coverage_checked=True) if run.snapshot else Observation('unknown'))
    original=scheduler.solve
    def interrupted(*args,**kw):
        assert client.run.requests>0
        if kw['cost_views'][0].kind=='lower':
            assert saved and saved[-1].nominal.seconds==pytest.approx(20.)
            raise InterruptedError
        return original(*args,**kw)
    monkeypatch.setattr(scheduler,'solve',interrupted)
    with pytest.raises(InterruptedError):
        evaluate(n,starts,goal,[True],client,static=static,on_validated=saved.append)
    assert not saved[-1].incomplete and saved[-1].lower is None and saved[-1].upper is None


@pytest.mark.parametrize('mode,fixed',[('car',False),('taxi',True),('car',True)])
@pytest.mark.parametrize('observation,valid',[(Observation('vector',2.,2.,2.),True),(Observation('unknown'),False),(Observation('closed'),False)])
def test_existing_witness_is_checked_before_optimistic_solve(monkeypatch,mode,fixed,observation,valid):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','foot':'no'})]))
    starts=(src(n,a,mode),) if fixed else (src(n,a,mode),src(n,b,mode))
    goal=prepare_target(n,ConnectorGuard(n),b,1.) if fixed else None
    static=solve(n,starts,goal);assert static and any(r.arcs for r in static.routes)
    saved=[]
    mock_observations(monkeypatch,lambda *args:observation)
    def interrupted(*args,**kw):
        assert bool(saved)==valid
        if valid:
            assert kw['cost_views'][0].kind=='optimistic'
            assert saved[-1].nominal.seconds==pytest.approx(static.seconds*2)
            assert not saved[-1].incomplete and saved[-1].lower is None
        raise InterruptedError
    monkeypatch.setattr(scheduler,'solve',interrupted)
    with pytest.raises(InterruptedError):
        evaluate(n,starts,goal,[True]*len(starts),FakeClient(),static=static,on_validated=saved.append)


def test_partial_closure_after_snap_blocks_departure(monkeypatch):
    from custom_components.meetup.snapping import _start_evidence
    from custom_components.meetup.snapping import Attachment
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    root=Attachment('car',0,.1,xy(10),0.,0.)
    monkeypatch.setattr(Matcher,'observe',lambda *args:Observation('vector_fallback',1.,1.,1.,((.4,.7,inf,inf,inf),)))
    assert _start_evidence(n,root,Matcher(n),FakeRun())=='blocked'
    root=Attachment('car',0,.8,xy(80),0.,0.)
    assert _start_evidence(n,root,Matcher(n),FakeRun())=='open'


def test_revalidate_witness_rejects_new_closure_but_accepts_unchanged_cost(monkeypatch):
    from custom_components.meetup.traffic.scheduler import TrafficSession,revalidate_witness
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    client=FakeClient();session=TrafficSession(client.begin())
    static=solve(n,starts,goal);traffic=evaluate(n,starts,goal,[True],client,static=static,session=session)
    assert traffic.nominal
    old=frozenset(session.run.snapshot)
    # Force rematching the same actual route, using an additional raster tile.
    session.run.snapshot['raster',(13,0,0)]=()
    assert revalidate_witness(n,starts,goal,[True],traffic,session,client,old)
    monkeypatch.setattr(Matcher,'observe',lambda *args:Observation('vector',2.,2.,2.))
    repriced=revalidate_witness(n,starts,goal,[True],traffic,session,client,old)
    assert repriced.nominal.seconds==pytest.approx(2*traffic.nominal.seconds)
    assert repriced.lower is None and repriced.upper is None
    monkeypatch.setattr(Matcher,'observe',lambda *args:Observation('closed'))
    assert revalidate_witness(n,starts,goal,[True],traffic,session,client,old) is None


def test_revalidate_witness_partial_arc_closure_and_append(monkeypatch):
    from custom_components.meetup.traffic.scheduler import TrafficSession,TrafficResult,revalidate_witness
    from custom_components.meetup.solver import Result,Route
    a,b,c=xy(0),xy(100),xy(200)
    raw=osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})])
    n=compile_network(raw);starts=(src(n,xy(20),'car'),)
    route=Route(3.,(('car',xy(20),xy(50),30.,0),))
    result=Result(xy(50),(route,),0,0,None)
    client=FakeClient();session=TrafficSession(client.begin())
    traffic=TrafficResult(result,None,None,{},(TrafficCostView(n.car),),True,'time_limit',0)
    # A closure beyond the driven portion does not invalidate this route.
    monkeypatch.setattr(Matcher,'observe',lambda *args:Observation('vector',2.,2.,2.,((.75,1.,inf,inf,inf),)))
    expanded=compile_network(osm([a,b,c],[((1,2),{'oneway':'yes','maxspeed':'36'}),((2,3),{'oneway':'yes','maxspeed':'36'})]),n)
    checked=revalidate_witness(expanded,starts,None,[True],traffic,session,client,frozenset())
    assert checked.nominal.seconds==pytest.approx(6.,abs=1e-5)
    monkeypatch.setattr(Matcher,'observe',lambda *args:Observation('vector',1.,1.,1.,((.25,.4,inf,inf,inf),)))
    assert revalidate_witness(expanded,starts,None,[True],traffic,session,client,frozenset()) is None


def test_traffic_last_resort_reuses_failed_component_recovery(tmp_path,monkeypatch):
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from custom_components.meetup.tiles import TileDisk,TileProvider
    from custom_components.meetup.prepared import PreparedDisk
    points=[xy(x) for x in (0,100,200,300)]
    raw=osm(points,[((1,2),{}),((2,3),{}),((3,4),{})])
    engine=SearchEngine(TileProvider(TileDisk(tmp_path)),PreparedDisk(tmp_path))
    n=engine.network=compile_network(raw,profile='car');engine.open_index=OpenIndex((),())
    closed=frozenset(a for a,e in enumerate(n.car.arc_edge) if n.car.edge_way[e]==101)
    assert closed
    view=TrafficCostView(n.car,{a:Observation('closed') for a in closed})
    starts=tuple(src(n,p,'car') for p in (points[0],points[-1]))
    coverage=Coverage(frozenset({point_tile(points[0])}));coverage=Coverage(coverage.keys|coverage.frontier())
    assert solve(n,starts,cost_views=(view,view)) is None
    args=(starts,None,coverage,None,10.)
    from custom_components.meetup import search
    original=search.solve;calls=[]
    def counted(*a,**kw):
        calls.append(1);return original(*a,**kw)
    monkeypatch.setattr(search,'solve',counted)
    (recovered,target,result),_=engine._route_model(*args,cost_views=(view,view),seed_point=points[-1],after_failure=True)
    assert result and any(s.position_assumption_uncertain for s in recovered)
    assert all(not closed.intersection(r.arcs) for r in result.routes)
    assert len(calls)<=2


def test_fetch_uses_only_remaining_global_deadline(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    clock=[100.];deadline=130.
    monkeypatch.setattr(scheduler,'monotonic',lambda:clock[0])
    client=FakeClient();session=scheduler.TrafficSession(client.begin(),remaining=lambda:deadline-clock[0])
    original=client.fetch;timeouts=[]
    def fetch(*args,**kwargs):
        timeouts.append(kwargs['timeout'])
        clock[0]+=2.
        return original(*args,**kwargs)
    client.fetch=fetch
    clock[0]+=25.
    session.fetch(client,'vector',(13,1,1))
    assert timeouts==[5.]
    clock[0]+=61.
    assert session.run.get('vector',(13,1,1))==()
    with pytest.raises(FetchDeferred,match='time_limit'):
        session.fetch(client,'vector',(13,1,2))
    assert session.run.requests==1


def test_ambiguous_closure_diagnostics_distinguish_speed_features():
    a,b,c,d=xy(0),xy(100),xy(0,5),xy(100,5)
    n=compile_network(osm([a,b,c,d],[((1,2),{'oneway':'yes'}),((3,4),{'oneway':'yes'})]))
    m=Matcher(n);run=FakeRun()
    for closed in (False,True):
        feature=Feature((a,b),'residential',None if closed else .5,None,closed)
        for k in m.tiles(0):run.snapshot['vector',k]=(feature,)
        obs=m.observe(0,run)
        assert obs.state=='ambiguous' and obs.ambiguous_closure==closed
        assert obs.known is not closed
        assert TrafficCostView(n.car,{0:obs},'nominal').cost(0)==pytest.approx(n.car.arc_base_time[0])
        assert TrafficCostView(n.car,{0:obs},'upper').cost(0)==pytest.approx(inf if closed else 2*n.car.arc_base_time[0])


def test_witness_batch_fetches_all_needed_tiles_before_proof(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);client=FakeClient();keys={(13,i,1) for i in range(11)}
    monkeypatch.setattr(Matcher,'tiles',lambda self,arc:keys)
    mock_observations(monkeypatch,lambda self,arc,run:Observation('unknown',1.,2.,inf)
                        if any(run.get('vector',k) is None for k in keys) else Observation('vector',2.,2.,2.))
    original=scheduler.solve
    def checked(*args,**kwargs):
        assert client.run.requests==11
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',checked)
    out=evaluate(n,starts,goal,[True],client,static=static,tolerance=.01)
    assert out.requests==11 and not out.incomplete
    assert out.nominal.seconds==pytest.approx(20.) and out.reason=='local_within_tolerance'


def test_no_production_traffic_timer_across_graph_generations(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    clock=[100.]
    monkeypatch.setattr(scheduler,'monotonic',lambda:clock[0])
    client=FakeClient();session=scheduler.TrafficSession(client.begin())
    original=scheduler.solve;roles=[]
    def measured(*args,**kwargs):
        roles.append(kwargs['cost_views'][0].kind)
        if kwargs['cancel']:kwargs['cancel']()
        clock[0]+=16.
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',measured)
    mock_observations(monkeypatch,lambda self,a,run:Observation('ambiguous',1.25,2.,inf,coverage_checked=True) if run.snapshot else Observation('unknown'))
    for i in range(2):
        a,b=xy(0),xy(100+i*10)
        n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
        starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
        roles.clear()
        out=evaluate(n,starts,goal,[True],client,static=solve(n,starts,goal),session=session,tolerance=.01)
        assert out.nominal and 'lower' in roles and out.reason!='time_limit'
        clock[0]+=60.
    assert session.run is client.run and session.run.requests>0


def test_global_optimization_deadline_preserves_nominal_witness(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    clock=[0.]
    monkeypatch.setattr(scheduler,'monotonic',lambda:clock[0])
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);original=scheduler.solve;saved=[]
    mock_observations(monkeypatch,lambda *args:Observation('ambiguous',1.,2.,inf,coverage_checked=True))
    def measured(*args,**kwargs):
        assert kwargs['cost_views'][0].kind=='optimistic'
        clock[0]+=46.
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',measured)
    out=evaluate(n,starts,goal,[True],FakeClient(),static=static,on_validated=saved.append,
                 optimization_remaining=lambda:45.-clock[0])
    assert out.reason=='time_limit' and out.nominal and out.nominal.seconds==pytest.approx(20.)
    assert out.lower is None and out.upper is None and saved[-1].nominal is out.nominal


def test_tile_matching_parallel_alternatives_and_sixty_second_refresh(tmp_path,monkeypatch):
    from custom_components.meetup.traffic import client as tc,scheduler
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    k=point_tile(xy(0));s,w,n,e=tile_bbox(k);origin=((s+n)/2,(w+e)/2)
    def p(x,y=0):return destination(destination(origin,90.,x),0.,y)
    points=[p(0),p(800)];ways=[];features=[]
    for i in range(8):
        u,v=p(100,30*i),p(700,30*i);points.extend((u,v))
        ways.append(((1,3+2*i,4+2*i,2),{'oneway':'yes','maxspeed':'36'}))
        if i<7:features.append(Feature((u,v),'residential',.2,7.2,False))
    net=compile_network(osm(points,ways));starts=(src(net,points[0],'car',1.),)
    goal=prepare_target(net,ConnectorGuard(net),points[1],1.);static=solve(net,starts,goal)
    clock=[100.];monkeypatch.setattr(tc,'monotonic',lambda:clock[0]);payload=[tuple(features)]
    class Response:
        headers={'Cache-Control':'max-age=60'}
        def __enter__(self):return self
        def __exit__(self,*args):pass
        def read(self,n):return b'fixture'
    class Opener:
        calls=0
        def open(self,*args,**kwargs):self.calls+=1;return Response()
    client=tc.TrafficClient.shared('parallel-tile-fixture',tmp_path,ttl=300)
    opener=Opener();client.account.opener=opener
    monkeypatch.setattr(tc.mvt,'decode',lambda *_:payload[0])
    calls=[];original=scheduler.solve
    def counted(*args,**kwargs):
        calls.append(kwargs['cost_views'][0].kind)
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',counted)
    first_session=scheduler.TrafficSession(client.begin())
    first=evaluate(net,starts,goal,[True],client,static=static,session=first_session,tolerance=.01)
    assert first.nominal and first.upper and first.lower and first.reason=='local_within_tolerance'
    assert not first.incomplete and calls.count('nominal')<=2
    assert first.nominal.seconds>static.seconds and first.nominal.seconds<150.
    before=opener.calls;clock[0]+=61.
    assert first_session.run.snapshot and all(first_session.run.get(kind,key) is not None for kind,key in first_session.run.snapshot)
    # A new generation of the same tile changes which alternative is fastest.
    # The seven formerly congested roads now explicitly report free flow.
    payload[0]=tuple(Feature((points[2+2*i],points[3+2*i]),'residential',1.,36.,False) for i in range(7))+(Feature((points[-2],points[-1]),'residential',None,None,True),)
    fresh=scheduler.TrafficSession(client.begin());assert not fresh.run.snapshot
    calls.clear()
    second=evaluate(net,starts,goal,[True],client,static=static,session=fresh,tolerance=.01)
    assert second.nominal and second.upper and second.lower and second.reason=='local_within_tolerance'
    assert not second.incomplete and calls.count('nominal')<=2 and opener.calls>before
    assert second.nominal.seconds<first.nominal.seconds
    assert first_session.run.snapshot.keys()==fresh.run.snapshot.keys()


@pytest.mark.parametrize('zoom',[12,13,14,15])
def test_bulk_coverage_matches_exact_halo_on_tile_seams(zoom):
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    y,x=point_tile(xy(0),zoom);s,w,n,e=tile_bbox((y,x),zoom)
    middle=(s+n)/2;points=[]
    for lon in (w,(w+e)/2,e):
        for meters in (-90.,-20.,0.,20.,90.):
            a=destination((middle,lon),90.,meters)
            points.extend((a,destination(a,90.,80.)))
    ways=[((i+1,i+2),{'oneway':'yes'}) for i in range(0,len(points),2)]
    net=compile_network(osm(points,ways));matcher=Matcher(net,zoom);run=FakeRun()
    run.snapshot['vector',(zoom,x,y)]=()
    bulk=matcher.bulk(run)
    for a in range(len(net.car.arc_edge)):
        assert (bulk.get(a) is not None)==(matcher.tiles(a)<={(zoom,x,y)})
        upper=TrafficCostView(net.car,bulk,'upper')
        assert upper.complete([a])==(matcher.tiles(a)<={(zoom,x,y)})


def test_missing_speed_and_missing_neighbor_never_certify():
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    y,x=point_tile(xy(0));s,w,n,e=tile_bbox((y,x));mid=((s+n)/2,w)
    a,b=destination(mid,270.,20.),destination(mid,90.,20.)
    net=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    m=Matcher(net);run=FakeRun();keys=m.tiles(0)
    assert len(keys)>1
    key=next(iter(keys))
    run.snapshot['vector',key]=(Feature((a,b),'residential',.5,18.,False),)
    obs=m.bulk(run);assert not obs.get(0).known
    assert TrafficCostView(net.car,obs,'upper').cost(0)==inf
    for k in keys:run.snapshot['vector',k]=(Feature((a,b),'residential',None,None,False),)
    obs=m.bulk(run);assert not obs.get(0).known
    assert TrafficCostView(net.car,obs,'upper').cost(0)==inf
    for k in keys:run.snapshot['vector',k]=(Feature((a,b),'residential',0.,None,False),)
    obs=m.bulk(run);assert obs.get(0).known
    assert TrafficCostView(net.car,obs,'nominal').cost(0)==pytest.approx(50*net.car.arc_base_time[0])


def test_implicit_free_upper_matches_explicit_costs():
    a,b,c=xy(0),xy(1000),xy(2000)
    net=compile_network(osm([a,b,c],[((1,2,3),{'maxspeed':'90'})]))
    matcher=Matcher(net);run=FakeRun()
    for arc in range(len(net.car.arc_edge)):
        for k in matcher.tiles(arc):run.snapshot['vector',k]=()
    implicit=TrafficCostView(net.car,matcher.bulk(run),'upper')
    explicit=TrafficCostView(net.car,{a:Observation('unmonitored',1.,1.,1.) for a in range(len(net.car.arc_edge))},'upper')
    assert implicit.costs==explicit.costs and not implicit.states
    sources=(src(net,a,'car'),src(net,c,'car'))
    r1=solve(net,sources,cost_views=(implicit,implicit));r2=solve(net,sources,cost_views=(explicit,explicit),reuse=False)
    assert r1 and r2 and r1.seconds==pytest.approx(r2.seconds)


def test_overlapping_definite_closure_dominates_ambiguous_speed():
    a,b,c,d=xy(0),xy(100),xy(0,5),xy(100,5)
    net=compile_network(osm([a,b,c,d],[((1,2),{'oneway':'yes','highway':'residential'}),((3,4),{'oneway':'yes','highway':'unclassified'})]))
    m=Matcher(net);run=FakeRun()
    # Speed can match both categories. A closure is compatible only with
    # the residential arc, even where an ambiguous speed also overlaps.
    features=(Feature((a,b),'residential',.5,None,False),Feature((a,b),'residential',None,None,True))
    for k in m.tiles(0)|m.tiles(1):run.snapshot['vector',k]=features
    obs=m.bulk(run)
    for kind in ('lower','nominal','upper'):
        view=TrafficCostView(net.car,obs,kind)
        assert view.cost(0)==inf and view.cost(1)<inf


@pytest.fixture
def holdover_client(tmp_path,monkeypatch):
    from custom_components.meetup.traffic import client as tc
    clock=[100.];monkeypatch.setattr(tc,'monotonic',lambda:clock[0])
    client=tc.TrafficClient.shared('holdover-test',tmp_path)
    return client,clock,tc


def test_holdover_pins_slowdown_after_http_expiry_and_missing_segments(holdover_client):
    client,clock,tc=holdover_client
    a,b=xy(0),xy(100)
    elements=osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})])
    network=compile_network(elements);matcher=Matcher(network)
    keys=matcher.tiles(0);key=matcher.road_key(0)
    def load(features):
        client.cache.update({('vector',k):tc.Tile(features,clock[0]+60.,clock[0]) for k in keys})
        return client.begin()
    initial=load((Feature((a,b),'residential',.5,18.,False),))
    measured=matcher.observe(0,initial)
    assert measured.known and TrafficCostView(network.car,{0:measured}).cost(0)==pytest.approx(20.)
    assert not client.account.road_history
    matcher.record_history({0},{0:measured},initial)
    assert client.account.road_history[key][1]==400.
    clock[0]=155.
    run=client.begin();matcher.record_history({0},{0:matcher.observe(0,run)},run)
    assert client.account.road_history[key][1]==400.  # repeated matching cannot prolong TTL
    clock[0]=161.
    missing=client.begin();assert not missing.snapshot and key in missing.history
    unknown=matcher.observe(0,missing)
    assert unknown.state=='unknown' and not unknown.known
    for kind,expected in [('nominal',20.),('lower',10.),('upper',inf)]:
        assert TrafficCostView(network.car,matcher.bulk(missing),kind).cost(0)==pytest.approx(expected)
    # Graph rebuild retains the stable directed road identity.
    rebuilt=compile_network(elements);assert Matcher(rebuilt).observe(0,missing)==unknown
    blank=load(());carried=matcher.observe(0,blank)
    assert carried.state=='vector_carried' and carried.known
    assert matcher.bulk(blank)[0]==carried
    assert TrafficCostView(network.car,{0:carried}).cost(0)==pytest.approx(20.)
    assert client.account.road_history[key][1]==400.
    clock[0]=399.;assert matcher.observe(0,load(())).state=='vector_carried'
    clock[0]=401.;expired=client.begin()
    assert key not in expired.history and matcher.observe(0,expired).state=='unmonitored'
    # Earlier run remains deterministic even when global history expires.
    assert matcher.observe(0,blank)==carried


@pytest.mark.parametrize('closed',[False,True])
def test_explicit_free_or_closure_clears_holdover(holdover_client,closed):
    client,clock,tc=holdover_client
    a,b=xy(0),xy(100);network=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    matcher=Matcher(network);key=matcher.road_key(0);keys=matcher.tiles(0)
    def load(features):
        client.cache.update({('vector',k):tc.Tile(features,clock[0]+60.,clock[0]) for k in keys})
        return client.begin()
    old=load((Feature((a,b),'residential',.5,18.,False),))
    matcher.record_history({0},{0:matcher.observe(0,old)},old);assert key in client.account.road_history
    clock[0]+=61.
    current=load((Feature((a,b),'residential',1.,36.,closed),))
    obs=matcher.observe(0,current)
    assert TrafficCostView(network.car,{0:obs}).cost(0)==pytest.approx(inf if closed else 10.)
    matcher.record_history({0},{0:obs},current)
    assert key not in client.account.road_history
    matcher.record_history({0},{0:matcher.observe(0,old)},old)  # superseded pinned payload cannot resurrect history
    assert key not in client.account.road_history
    clock[0]+=61.
    missing=client.begin();assert key not in missing.history
    assert matcher.observe(0,missing).state=='unknown'
    assert TrafficCostView(network.car,matcher.bulk(missing)).cost(0)==pytest.approx(10.)


def test_holdover_is_directional_bounded_and_clearable(holdover_client):
    client,clock,tc=holdover_client
    a,b=xy(0),xy(100);network=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    matcher=Matcher(network)
    keys=matcher.tiles(0)|matcher.tiles(1)
    client.cache.update({('vector',k):tc.Tile((Feature((a,b),'residential',.5,18.,False),),160.,100.) for k in keys})
    run=client.begin();matcher.record_history({0,1},{a:matcher.observe(a,run) for a in (0,1)},run)
    assert len(client.account.road_history)==1
    old_key=next(iter(client.account.road_history))
    for i in range(4096):run.remember_road(('fixture',i),((0.,1.,2.),),keys)
    assert len(client.account.road_history)==4096 and old_key not in client.account.road_history
    pinned=client.begin()
    with pytest.raises(TypeError):pinned.history['new']=()
    client.clear_cache()
    assert not client.cache and not client.account.road_history and not client.begin().history
    assert len(pinned.history)==4096


def test_offline_holdover_preview_then_fresh_traffic(holdover_client,monkeypatch,tmp_path):
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from time import time
    client,clock,tc=holdover_client
    tile=point_tile(xy(0));s,w,n,e=tile_bbox(tile);a=((s+n)/2,(w+e)/2);b=destination(a,90.,100.)
    raw=osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})])
    disk=TileDisk(tmp_path);disk.write(TileRecord(tile,tuple(raw),time(),'test'))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path),client)
    positions=(Position(a,'car',1.4,0.),Position(b,'stationary',1.4,0.,True))
    flags=(True,False)
    payload=[(Feature((a,b),'residential',.5,18.,False),)]
    class Response:
        headers={'Cache-Control':'max-age=60'}
        def __enter__(self):return self
        def __exit__(self,*args):pass
        def read(self,n):return b'fixture'
    class Opener:
        calls=0
        def open(self,*args,**kw):self.calls+=1;return Response()
    opener=Opener();client.account.opener=opener
    monkeypatch.setattr(tc.mvt,'decode',lambda *_:payload[0])
    first=engine.calculate(positions,flags,radius=1.,max_extensions=0)
    assert first['route_available'] and first['travel_seconds']==pytest.approx(20.,abs=.001)
    calls=opener.calls;clock[0]+=61.
    previews=[]
    offline=engine.calculate(positions,flags,radius=1.,max_extensions=0,cache_only=True,on_progress=previews.append)
    assert opener.calls==calls and not offline['route_available'] and not previews
    payload[0]=(Feature((a,b),'residential',1.,36.,False),)
    fresh=engine.calculate(positions,flags,radius=1.,max_extensions=0,cache_only=True,traffic_cache_only=False)
    assert opener.calls>calls and fresh['route_available'] and not fresh['traffic_data_incomplete']
    assert fresh['travel_seconds']==pytest.approx(10.,abs=.001)
    assert not client.account.road_history


def test_ambiguous_measurements_do_not_create_holdover(holdover_client):
    client,clock,tc=holdover_client
    a,b,c,d=xy(0),xy(100),xy(0,5),xy(100,5)
    network=compile_network(osm([a,b,c,d],[((1,2),{'oneway':'yes','maxspeed':'36'}),((3,4),{'oneway':'yes','maxspeed':'36'})]))
    matcher=Matcher(network)
    keys=matcher.tiles(0)|matcher.tiles(1)
    client.cache.update({('vector',k):tc.Tile((Feature((a,b),'residential',.5,18.,False),),160.,100.) for k in keys})
    run=client.begin();obs=matcher.bulk(run);matcher.record_history(set(obs),obs,run)
    assert any(o.state in ('ambiguous','partial_vector') for o in obs.values())
    assert not client.account.road_history


def test_holdover_does_not_cross_incompatible_speed_models(holdover_client):
    client,clock,tc=holdover_client
    a,b=xy(0),xy(100);raw=osm([a,b],[((1,2),{'highway':'motorway','oneway':'yes','maxspeed':'none'})])
    first=Matcher(compile_network(raw,max_speed_mps=160./3.6))
    client.cache.update({('vector',k):tc.Tile((Feature((a,b),'motorway',.5,80.,False),),160.,100.) for k in first.tiles(0)})
    run=client.begin();first.record_history({0},{0:first.observe(0,run)},run)
    assert client.account.road_history
    clock[0]+=61.
    other=Matcher(compile_network(raw,max_speed_mps=100./3.6))
    assert first.road_key(0)!=other.road_key(0)
    assert not other.observe(0,client.begin()).pieces


def test_bulk_cache_hit_and_history_change(monkeypatch,holdover_client):
    client,clock,tc=holdover_client
    a,b=xy(0),xy(100);n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    m=Matcher(n);keys=m.tiles(0);key=m.road_key(0)
    client.cache.update({('vector',k):tc.Tile((),160.,100.) for k in keys})
    calls=[];original=m.observe
    def counted(*args):
        calls.append(args[0]);return original(*args)
    monkeypatch.setattr(m,'observe',counted)
    blank=client.begin();base=m.bulk(blank);assert base.get(0).state=='unmonitored'
    cached=m._bulk[1]
    assert m.bulk(client.begin())==base and m._bulk[1] is cached
    client.account.road_history[key]=(((0.,1.,2.),),400.)
    carried=m.bulk(client.begin())
    assert calls==[0] and carried[0].state=='vector_carried'
    carried.clear()
    assert m.bulk(client.begin())[0].state=='vector_carried' and calls==[0]
    clock[0]=401.;assert not m.bulk(client.begin())
    

def test_moved_prefetch_includes_preferred_tiles_before_nominal_solve(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100);n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);client=FakeClient();session=scheduler.TrafficSession(client.begin())
    preferred=(13,1,1);session.preferred.add(preferred)
    mock_observations(monkeypatch,lambda *args:Observation('vector',2.,2.,2.))
    original=scheduler.solve
    def checked(*args,**kwargs):
        assert session.run.get('vector',preferred) is not None
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',checked)
    out=evaluate(n,starts,goal,[True],client,static=static,session=session)
    assert out.nominal and session.run.get('vector',preferred) is not None


@pytest.mark.parametrize('accuracy',[100.,None])
@pytest.mark.parametrize('late',[False,True])
def test_long_zero_drive_keeps_geographic_start(tmp_path,accuracy,late,monkeypatch):
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from time import time
    key=point_tile((48.14,11.57));s,w,n,e=tile_bbox(key)
    a=destination(((s+n)/2,(w+e)/2),270,900.)
    b=destination(a,90,160.);c=destination(a,0,200.);d=destination(c,90,1700.)
    raw=osm([a,b,c,d],[((1,2),{'oneway':'yes','maxspeed':'36'}),((3,4),{'oneway':'yes','maxspeed':'36'}),((2,4),{'maxspeed':'36'})])
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(raw),time(),'test'))
    client=FakeClient((Feature((a,b),'residential',None,None,True),))
    engine=SearchEngine(TileProvider(disk),PreparedDisk(tmp_path),client)
    positions=(Position(a,'car',1.4,accuracy),Position(d,'stationary',1.4,0.,True))
    from custom_components.meetup import search
    clock=[100.];monkeypatch.setattr(search,'monotonic',lambda:clock[0])
    original=engine._route_positions
    def delayed(*args,**kwargs):
        row=original(*args,**kwargs)
        if late:clock[0]=151.
        return row
    monkeypatch.setattr(engine,'_route_positions',delayed)
    previews=[]
    result=engine.calculate(positions,[True,False],radius=100.,car_recovery=500.,max_extensions=0,on_progress=previews.append)
    assert all(p['route_available'] for p in previews),previews
    assert result['route_available'] and not result['traffic_gps_recovery_sources'],result
    assert result['travel_seconds']>300.,result


@pytest.mark.parametrize('zoom',[12,13,14,15])
def test_bulk_interior_matches_full_observation_without_tile_enumeration(zoom,monkeypatch):
    from custom_components.meetup.tile_grid import tile_bbox,point_tile,destination
    y,x=point_tile((48.14,11.57),zoom);s,w,n,e=tile_bbox((y,x),zoom)
    a=((s+n)/2,(w+e)/2);b=destination(a,90.,80.)
    net=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    m=Matcher(net,zoom);run=FakeRun()
    key=(zoom,x,y);run.snapshot['vector',key]=(Feature((a,b),'residential',.5,18.,False),)
    assert m.tiles(0)=={key}
    expected=m.observe(0,run)
    def forbidden(*args):raise AssertionError('interior match must not enumerate halo tiles')
    monkeypatch.setattr(m,'tiles',forbidden)
    assert m.bulk(run)[0]==expected


@pytest.mark.parametrize('accuracy',[None,100.])
def test_recovery_does_not_move_unknown_start_or_short_local_egress(accuracy,monkeypatch):
    from types import SimpleNamespace
    from custom_components.meetup.traffic.scheduler import TrafficSession
    from custom_components.meetup.snapping import traffic_entry_domain
    a,b,c,d=xy(0),xy(200),xy(0,200),xy(200,200)
    n=compile_network(osm([a,b,c,d],[((1,2),{}),((3,4),{}),((2,4),{})]))
    sources=(src(n,a,'car'),);target=prepare_target(n,ConnectorGuard(n),b,1.)
    client=FakeClient(error='no_api_key');session=TrafficSession(client.begin())
    traffic=SimpleNamespace(nominal=None,observations={})
    assert traffic_entry_domain(n,sources[0],target,session,client) is None
    client=FakeClient((Feature((a,b),'residential',None,None,True),))
    session=TrafficSession(client.begin())
    traffic=SimpleNamespace(nominal=SimpleNamespace(routes=(SimpleNamespace(arcs=(),steps=(('walk',a,b,20.,None),)),)),observations={})
    from custom_components.meetup import search
    from custom_components.meetup.proximity import Position
    engine=search.SearchEngine(None,None,client);engine.network=n
    run=search._SearchRun(engine,(Position(a,'car',1.4,accuracy),Position(b,'stationary',1.4,0.)),(True,False),(0,),1,(),100.,500.,500.,600.,10.,True,None,0,160./3.6,True,None)
    run.sources=sources;run.target=target;run.enabled=(True,);run.session=session;run.coverage=None
    run.failed_traffic=None;run.traffic_missing=False;run.traffic_expansions=0;run.recovered_traffic=();run.previous=()
    traffic.nominal_views=(None,);traffic.optimistic_views=();traffic.candidate=traffic.nominal
    monkeypatch.setattr(search,'evaluate',lambda *args,**kw:traffic)
    monkeypatch.setattr(search,'traffic_entry_domain',lambda *args,**kw:pytest.fail('short local egress is not a failed entry'))
    run._traffic_model(traffic.nominal,True,())
    assert run.sources==sources and run.result is traffic.nominal


def test_route_history_excludes_thousands_of_unrelated_slow_arcs(holdover_client):
    client,clock,tc=holdover_client
    # More distinct directed segments than the account's entire LRU.
    points=[xy(i*0.1) for i in range(5002)]
    n=compile_network(osm(points,[(tuple(range(1,5003)),{'oneway':'yes','maxspeed':'36'})]))
    m=Matcher(n);keys=m.tiles(0)
    client.cache.update({('vector',k):tc.Tile((),160.,100.) for k in keys})
    run=client.begin();slow=Observation('vector',1.,1.,1.,((0.,1.,2.,2.,2.),))
    observations={a:slow for a in range(len(n.car.arc_u))}
    assert len(observations)>5000
    m.record_history({0},observations,run)
    assert list(client.account.road_history)==[m.road_key(0)]
    assert client.begin().history[m.road_key(0)]==((0.,1.,2.),)


def test_current_route_tiles_precede_old_preferred_tiles():
    from custom_components.meetup.traffic.scheduler import TrafficSession
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    client=FakeClient();session=TrafficSession(client.begin());m=Matcher.shared(n,client)
    required=m.tiles(0)
    session.preferred.update((13,i,1) for i in range(30))
    result=evaluate(n,starts,goal,[True],client,static=solve(n,starts,goal),session=session,max_requests=20)
    assert required<={k for kind,k in session.run.snapshot if kind=='vector'}
    assert result.nominal and not result.incomplete


@pytest.mark.parametrize('closed',[False,True])
def test_short_consecutive_segments_are_not_parallel_competitors(closed):
    points=[xy(i*5.) for i in range(7)]
    n=compile_network(osm(points,[(tuple(range(1,8)),{'oneway':'yes','maxspeed':'36'})]))
    m=Matcher(n);run=FakeRun()
    feature=Feature((points[0],points[-1]),'residential',None if closed else .5,None,closed)
    for a in range(len(n.car.arc_u)):
        for k in m.tiles(a):run.snapshot['vector',k]=(feature,)
    obs=m.bulk(run);view=TrafficCostView(n.car,obs)
    assert len(obs)==6
    assert all(o.state=='vector' and not o.ambiguous_closure for o in obs.values())
    assert all(view.cost(a)==pytest.approx(inf if closed else 2*n.car.arc_base_time[a]) for a in obs)


def test_large_vector_memo_survives_20000_observations(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    # Synthetic evidence count stresses memo eviction without a dense
    # geometric benchmark; the separate dense benchmark exercises matching.
    points=[xy(i) for i in range(20003)]
    n=compile_network(osm(points,[(tuple(range(1,len(points)+1)),{'oneway':'yes','maxspeed':'36'})]))
    starts=(src(n,points[0],'car'),);goal=prepare_target(n,ConnectorGuard(n),points[1],1.)
    static=solve(n,starts,goal);client=FakeClient()
    mock_observations(monkeypatch,lambda *args:Observation('vector',2.,2.,2.))
    out=evaluate(n,starts,goal,[True],client,static=static,tolerance=.01)
    assert out.nominal and 'optimistic' in n._checked_traffic_memo[1]
    assert len(out.observations)>20000
    memo=n._checked_traffic_memo[1]['optimistic'];requests=client.run.requests
    def forbidden(*args,**kwargs):raise AssertionError('complete solve should be reused')
    monkeypatch.setattr(scheduler,'solve',forbidden)
    second=evaluate(n,starts,goal,[True],client,static=static,tolerance=.01)
    assert second.nominal==out.nominal and client.run.requests==requests
    assert n._checked_traffic_memo[1]['optimistic'] is memo


def test_failed_nominal_skips_duplicate_proof_solves(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36','oneway':'yes'})]))
    starts=(src(n,a,'car'),);goal=prepare_target(n,ConnectorGuard(n),b,1.)
    static=solve(n,starts,goal);assert static
    calls=[]
    def failed(*args,**kwargs):
        calls.append(tuple(v.kind if v else None for v in kwargs['cost_views']))
        return None
    monkeypatch.setattr(scheduler,'solve',failed)
    result=evaluate(n,starts,goal,[True],FakeClient((Feature((a,b),'residential',None,None,True),)),static=static,tolerance=.01)
    assert result.nominal is None and result.upper is None and result.lower is None
    assert calls==[('optimistic',)]


@pytest.mark.parametrize('change',['slower','closure','reopen','split'])
def test_completed_failure_reused_only_for_monotone_unchanged_split_domain(monkeypatch,change):
    from custom_components.meetup.traffic import scheduler
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'})]))
    starts=tuple(src(net,p,'car') for p in (points[0],points[-1]))
    static=solve(net,starts);assert static
    a,b=sorted(range(len(net.car.arc_edge)),key=lambda a:net.car.edge_way[net.car.arc_edge[a]],reverse=True)
    evidence={a:Observation('closed'),b:Observation('vector',1.,1.,1.)}
    monkeypatch.setattr(Matcher,'bulk',lambda *args,**kwargs:Evidence(evidence))
    original=scheduler.solve;calls=[]
    def counted(*args,**kwargs):
        calls.append(kwargs['cost_views'][0].kind)
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',counted)
    client=FakeClient()
    first=evaluate(net,starts,None,(True,True),client,static=static,cache_only=True)
    assert first.nominal is None and calls==['optimistic']
    calls.clear()
    if change=='slower':evidence[b]=Observation('vector',2.,2.,2.)
    elif change=='closure':evidence[b]=Observation('closed')
    elif change=='reopen':evidence[a]=Observation('vector',2.,2.,2.)
    else:evidence[b]=Observation('vector',1.,1.,1.,((.4,.6,inf,inf,inf),))
    second=evaluate(net,starts,None,(True,True),client,static=static,cache_only=True)
    if change in ('slower','closure'):assert not calls and second.nominal is None
    else:assert 'optimistic' in calls
    if change=='reopen':assert second.nominal is not None


def test_exhausted_traffic_hypotheses_survive_full_model_eviction(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'})]))
    starts=[(src(net,xy(i),'car'),src(net,points[-1],'car')) for i in range(24)]
    statics=[solve(net,ss) for ss in starts]
    assert all(statics)
    a=max(range(len(net.car.arc_edge)),key=lambda a:net.car.edge_way[net.car.arc_edge[a]])
    evidence={a:Observation('closed')}
    monkeypatch.setattr(Matcher,'bulk',lambda *args,**kw:Evidence(evidence))
    actual=scheduler.solve;calls=[]
    def counted(*args,**kw):
        calls.append(kw['cost_views'][0].kind)
        return actual(*args,**kw)
    monkeypatch.setattr(scheduler,'solve',counted)
    client=FakeClient()
    for _ in range(2):
        for ss,static in zip(starts,statics):
            assert evaluate(net,ss,None,(True,True),client,static=static,cache_only=True).nominal is None
        assert calls==['optimistic']*len(starts)
    monkeypatch.setattr(Matcher,'bulk',lambda *args,**kw:Evidence({i:Observation('vector',2.,2.,2.) for i in range(len(net.car.arc_edge))}))
    assert evaluate(net,starts[0],None,(True,True),client,static=statics[0],cache_only=True).nominal is not None


@pytest.mark.parametrize('open_frontier',[False,True])
def test_driven_start_pocket_skips_next_trapped_geometric_candidate(open_frontier):
    from math import isfinite
    from types import SimpleNamespace
    from custom_components.meetup.traffic.scheduler import TrafficSession
    from custom_components.meetup.snapping import traffic_entry_domain
    from custom_components.meetup.bounds import OpenIndex
    a,b,c,d,e,f,g,h=xy(0),xy(30),xy(300),xy(0,20),xy(30,20),xy(0,60),xy(300,60),xy(300,20)
    n=compile_network(osm([a,b,c,d,e,f,g,h],[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((4,5),{'oneway':'yes'}),((5,8),{'oneway':'yes'}),((6,7),{'oneway':'yes'})]))
    starts=(src(n,a,'car'),)
    client=FakeClient((Feature((b,c),'residential',None,None,True),Feature((e,h),'residential',None,None,True)))
    session=TrafficSession(client.begin());matcher=Matcher.shared(n,client)
    for k in {k for arc in range(len(n.car.arc_edge)) for k in matcher.tiles(arc)}:client.fetch(session.run,'vector',k)
    observations=matcher.bulk(session.run)
    root=starts[0].roots[0];arc=next(iter(n.car.arcs(root.edge)))
    assert isfinite(TrafficCostView(n.car,observations).cost(arc))
    route=SimpleNamespace(arcs=(arc,),steps=(('car',a,b,30.,arc),('walk',b,c,270.,None)))
    baseline=SimpleNamespace(routes=(SimpleNamespace(arcs=(arc,),steps=(('car',a,c,300.,arc),)),))
    traffic=SimpleNamespace(nominal=SimpleNamespace(routes=(route,)),observations=observations)
    frontier=OpenIndex((),(n.car.edge_u[root.edge],) if open_frontier else ())
    from custom_components.meetup.search import SearchEngine
    engine=SearchEngine(None,None);engine.network=n
    allowed=traffic_entry_domain(n,starts[0],None,session,client,open_index=frontier)
    recovered,_=engine._advance_slots(starts,None,'entry',None,None,10.,{},None,[set()],entries={0:(10.,110.,allowed)} if allowed else {})
    changed=tuple(i for i,x in enumerate(recovered) if x!=starts[i])
    if open_frontier:assert not changed
    else:
        assert changed==(0,)
        assert n.car.edge_way[recovered[0].roots[0].edge]==104
        assert recovered[0].roots[0].meters==pytest.approx(60.,abs=.01)



@pytest.mark.parametrize('reachable',[True,False])
def test_geometric_recovery_only_retries_unreachable_candidates(monkeypatch,reachable):
    from dataclasses import replace
    from custom_components.meetup import search
    from custom_components.meetup.solver import Result,Route
    from custom_components.meetup.traffic.scheduler import TrafficResult,TrafficSession
    points=[xy(0,y) for y in (0,20,40)]+[xy(300,y) for y in (0,20,40)]
    net=compile_network(osm(points,[((1,4),{}),((2,5),{}),((3,6),{})]))
    original=src(net,points[0],'car')
    candidates=tuple(replace(original,roots=src(net,p,'car').roots,recovered=True,position_assumption_uncertain=True) for p in points[1:3])
    engine=search.SearchEngine(None,None,FakeClient());engine.network=net
    session=TrafficSession(engine.client.begin())
    def result(seconds,walk=0.):
        steps=(('car',points[0],points[3],300.,0),)
        if walk:steps+=(('walk',points[3],points[4],walk,None),)
        return Result(points[3],(Route(seconds,steps),),0,0,None)
    static=result(10.);degraded=result(100.,150.);escaped=result(120.)
    calls=[];published=[]
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from custom_components.meetup.proximity import Position
    engine.open_index=OpenIndex((),())
    edges=[original.roots[0].edge]+[s.roots[0].edge for s in candidates]
    def evaluate(network,sources,target,flags,client,*,static,on_validated,**kw):
        edge=sources[0].roots[0].edge;calls.append(edge)
        assert (static is not None)==(edge==edges[0])
        nominal=degraded if reachable and edge==edges[0] else escaped if edge==edges[2] else None
        tr=TrafficResult(nominal,None,None,{},(None,),False,'optimality_unproven' if nominal is not None else 'traffic_no_route',0)
        if nominal is not None:on_validated(tr)
        return tr
    def entry_domain(*args,**kw):
        if reachable:pytest.fail('valid geographic start must not be changed')
        return lambda e,q:e in edges[1:]
    monkeypatch.setattr(search,'traffic_entry_domain',entry_domain)
    monkeypatch.setattr(search,'solve',lambda *args,**kw:pytest.fail('redundant static recovery solve'))
    monkeypatch.setattr(search,'evaluate',evaluate)
    run=search._SearchRun(engine,(Position(points[0],'car',1.4,10.),),(True,),(0,),None,(),10.,100.,100.,600.,.1,True,None,0,160./3.6,True,None)
    run.sources=(original,);run.target=None;run.session=session;run.enabled=(True,);run.previous=();run.recovered_traffic=()
    run.failed_traffic=None;run.traffic_missing=False;run.traffic_expansions=0;run.coverage=Coverage(frozenset(point_tile(p) for p in points))
    run.checkpoint=lambda tr,ss,tt,rr:published.append(tr.nominal)
    run._traffic_model(static,True,())
    if reachable:
        assert calls==edges[:1] and run.sources==(original,) and not run.recovered_traffic
        assert run.traffic.nominal is degraded and published==[degraded]
    else:
        assert calls==edges
        assert run.sources[0].roots[0].edge==edges[2] and run.recovered_traffic==(0,)
        assert run.traffic.nominal is escaped and published==[escaped]


@pytest.mark.parametrize('failure',[None,'no_tile_progress','refresh_limit','time_limit'])
@pytest.mark.parametrize('proved',[False,True])
def test_completed_nominal_failure_skips_duplicate_recovery_solve(tmp_path,monkeypatch,failure,proved):
    from custom_components.meetup import search
    from custom_components.meetup.csr_overlay import TransferOverlay
    from custom_components.meetup.bounds import OpenIndex
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from custom_components.meetup.traffic.scheduler import TrafficSession
    points=[xy(x) for x in (0,100,200,300)]
    net=compile_network(osm(points,[((1,2),{}),((2,3),{'foot':'no'}),((3,4),{})]))
    sources=tuple(src(net,p,'taxi') for p in (points[0],points[-1]))
    static=solve(net,sources);assert static is not None
    def observe(self,a,run):
        return Observation('closed') if net.car.edge_way[net.car.arc_edge[a]]==101 else Observation('unmonitored',1.,1.,1.)
    mock_observations(monkeypatch,observe)
    client=FakeClient();session=TrafficSession(client.begin(),failure=failure)
    traffic=evaluate(net,sources,None,(True,True),client,static=static,session=session,cache_only=True,open_index=OpenIndex((),()) if proved else None)
    assert traffic.nominal is None and traffic.reason==(failure or 'traffic_no_route')
    assert (traffic.island is not None)==proved
    engine=search.SearchEngine(None,None,client)
    engine.network=net;engine.open_index=OpenIndex((),())
    run=search._SearchRun.__new__(search._SearchRun)
    run.engine=engine;run.sources=sources;run.target=None;run.traffic=traffic
    run.views=traffic.nominal_views;run.coverage=Coverage(frozenset(point_tile(p) for p in points))
    run.radius=10.;run.connection_deadline=inf;run.timed_cancel=None
    # Inconclusive bounded isolation must not force a second weighted solve
    # of the unchanged, already exhausted model.
    def diagnose(*args,**kw):
        if proved:pytest.fail('duplicate isolation diagnosis')
    monkeypatch.setattr(TransferOverlay,'isolated',diagnose)
    monkeypatch.setattr(engine,'_isolated_walk',diagnose)
    monkeypatch.setattr(search,'solve',lambda *args,**kw:pytest.fail('duplicate weighted solve'))
    attempted=[]
    def advance(ss,tt,*args,**kw):
        assert args[5] is traffic.island
        attempted.append(ss)
        return ss,tt
    monkeypatch.setattr(engine,'_advance_slots',advance)
    run.session=session;run.mobile=(0,1);run.enabled=(True,True);run.previous=();run.car_recovery=0.
    run.blocked=False;run.traffic_missing=False;run.traffic_expansions=0;run.traffic_only=True;run.expansion_deadline=inf
    run.failed_traffic=((engine.key,sources,None,frozenset(session.run.snapshot)),traffic)
    run._traffic_model(static,True,())
    assert attempted==[sources]


@pytest.mark.parametrize('with_static',[True,False])
def test_nominal_passes_incumbent_to_one_solve(monkeypatch,with_static):
    from custom_components.meetup.traffic import scheduler
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2,3),{'maxspeed':'36'})]))
    starts=tuple(src(net,p,'car') for p in (points[0],points[-1]))
    static=solve(net,starts) if with_static else None
    mock_observations(monkeypatch,lambda *args:Observation('vector',2.,2.,2.))
    view=TrafficCostView(net.car,{a:Observation('vector',2.,2.,2.) for a in range(len(net.car.arc_edge))})
    expected=solve(net,starts,cost_views=(view,view))
    actual=scheduler.solve;calls=[]
    def counted(*args,**kw):
        if kw['cost_views'][0] is not None and kw['cost_views'][0].kind=='optimistic':calls.append(kw['incumbents'])
        return actual(*args,**kw)
    monkeypatch.setattr(scheduler,'solve',counted)
    out=evaluate(net,starts,None,(True,True),FakeClient(),static=static,cache_only=True)
    assert out.nominal.seconds==pytest.approx(expected.seconds)
    assert len(calls)==1 and calls[0][0] is not None
    if with_static:assert calls[0][0] is static

def test_repriced_witness_bound_is_not_reused_after_closure():
    from custom_components.meetup.traffic.scheduler import reprice_witness
    points=[xy(0),xy(100)]
    net=compile_network(osm(points,[((1,2),{'oneway':'yes','foot':'no'})]))
    starts=tuple(src(net,p,'car') for p in points)
    static=solve(net,starts);assert static
    view=TrafficCostView(net.car,{0:Observation('closed')})
    assert reprice_witness(net,starts,None,static,(view,view)) is None


@pytest.mark.parametrize('mode',['walking','car','taxi'])
def test_solver_incumbent_matches_unbounded_optimum(mode):
    points=[xy(0),xy(100),xy(200),xy(300)]
    net=compile_network(osm(points,[((1,2,3,4),{'maxspeed':'36'})]))
    starts=tuple(src(net,p,mode) for p in (points[0],points[-1]))
    static=solve(net,starts)
    view=TrafficCostView(net.car,{a:Observation('vector',2.,2.,2.) for a in range(len(net.car.arc_edge))})
    views=(view,view) if mode!='walking' else (None,None)
    expected=solve(net,starts,cost_views=views,reuse=False)
    bounded=solve(net,starts,cost_views=views,reuse=False,incumbents=(static,))
    assert bounded.seconds==pytest.approx(expected.seconds,abs=1e-8)
    assert bounded.point==pytest.approx(expected.point,abs=1e-9)


def test_solver_rejects_disappeared_taxi_transfer_cut():
    from custom_components.meetup.solver import reprice_witness,make_overlay,Result,Route
    from custom_components.meetup.tile_grid import interpolate
    points=[xy(0),xy(100),xy(200)]
    net=compile_network(osm(points,[((1,2,3),{})]))
    starts=(src(net,points[0],'taxi'),src(net,points[-1],'taxi'))
    cut=interpolate(points[0],points[1],.5)
    arc=next(a for a in net.car.outgoing(net.car.edge_u[0]) if net.car.arc_edge[a]==0)
    candidate=Result(points[1],(Route(40.,(('walk',points[0],cut,50.,None),('car',cut,points[1],50.,arc))),Route(80.,(('walk',points[2],points[1],100.,None),))),0,0,None)
    views=(None,None);overlay=make_overlay(net,starts,None,views)
    assert reprice_witness(net,starts,None,candidate,views,overlay) is None


@pytest.mark.parametrize('raises',[True,False])
def test_tile_unavailable_does_not_block_batch(raises):
    from custom_components.meetup.traffic.scheduler import TrafficSession
    client=FakeClient();session=TrafficSession(client.begin())
    missing=('vector',(13,1,1));other=('vector',(13,2,1))
    original=client.fetch;calls=[]
    def fetch(run,kind,key,**kwargs):
        calls.append((kind,key))
        if (kind,key)==missing:
            if raises:raise FetchDeferred('no_tile_progress')
            return None
        return original(run,kind,key,**kwargs)
    client.fetch=fetch
    assert session.acquire(client,[missing,other])[0]
    assert session.failure is None and session.tile_failures=={missing}
    assert session.run.get(*other)==()
    assert not session.acquire(client,[missing,other])[0] and calls==[missing,other]
    client.error='auth_disabled';client.fetch=original
    assert not session.acquire(client,[('vector',(13,3,1)),('vector',(13,4,1))])[0]
    assert session.failure=='auth_disabled' and ('vector',(13,4,1)) not in session.attempted


@pytest.mark.parametrize('kind',['lower','nominal','upper'])
@pytest.mark.parametrize('obs',[
    Observation('closed'),
    Observation('vector',2.,2.,2.),
    Observation('unknown',1.,1.,inf),
    Observation('partial_vector',1.,1.,1.,((.4,.6,1.,inf,inf),)),
    Observation('partial_vector',1.,1.,inf,((0.,1.,1.,1.,1.),)),
])
def test_closure_flag_matches_effective_observed_costs(kind,obs):
    from math import isfinite
    n=compile_network(osm([xy(0),xy(100)],[((1,2),{})]))
    v=TrafficCostView(n.car,{0:obs},kind)
    assert v.has_closures == any(not isfinite(v.cost(a)) for a in v.states)
    assert not TrafficCostView(n.car,{},kind).has_closures


@pytest.mark.parametrize('close',[False,True])
def test_traffic_moved_witness_is_repriced(close):
    from custom_components.meetup.solver import moved_witness,reprice_witness
    from custom_components.meetup.tile_grid import interpolate
    p=[xy(0),xy(1000),xy(1000,1000),xy(0,1000)]
    n=compile_network(osm(p,[((1,2,3,4,1),{'maxspeed':'36'}),((1,3),{'maxspeed':'30'})]))
    starts=(src(n,p[0],'car'),src(n,p[2],'car'))
    view=TrafficCostView(n.car,{a:Observation('vector',2.,2.,2.) for a in range(len(n.car.arc_edge))})
    first=solve(n,starts,cost_views=(view,view),reuse=False);assert first
    moved=(src(n,interpolate(p[0],p[1],.035),'car'),starts[1])
    witness=moved_witness(n,(starts,first),moved)
    obs={a:Observation('vector',3.,3.,3.) for a in range(len(n.car.arc_edge))}
    if close:
        for a in first.routes[0].arcs or first.routes[1].arcs:obs[a]=Observation('closed')
    changed=TrafficCostView(n.car,obs);views=(changed,changed)
    reference=solve(n,moved,cost_views=views,reuse=False)
    actual=solve(n,moved,cost_views=views,reuse=False,incumbents=(witness,))
    assert (actual is None)==(reference is None)
    if reference is not None:assert actual.seconds==pytest.approx(reference.seconds,abs=1e-6)


@pytest.mark.parametrize('budget,error,reason',[(0,None,'refresh_limit'),(20,'no_tile_progress','no_tile_progress')])
def test_nominal_only_skips_upper_and_continuous_but_reports_missing_evidence(monkeypatch,budget,error,reason):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(1000)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    sources=(src(n,a,'taxi',1.),src(n,b,'taxi',1.))
    original=scheduler.solve
    def counted(*args,**kwargs):
        assert not any(v is not None and v.kind=='upper' for v in kwargs.get('cost_views',()))
        return original(*args,**kwargs)
    def forbidden(*args,**kwargs):raise AssertionError('unnecessary continuous solve')
    monkeypatch.setattr(scheduler,'solve',counted);monkeypatch.setattr(scheduler,'continuous_relaxation',forbidden)
    r=evaluate(n,sources,None,(True,True),FakeClient(error=error),prove=False,max_requests=budget)
    assert r.nominal and not r.incomplete and r.upper is None and r.reason==reason
    assert all(not route.arcs for route in r.nominal.routes)


def test_reprice_upper_when_noncritical_participant_changes_cost(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    a,b=xy(0),xy(1000)
    n=compile_network(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    sources=(src(n,a,'taxi'),src(n,a,'walking'))
    goal=prepare_target(n,ConnectorGuard(n),b,1.,taxi=True)
    mock_observations(monkeypatch,lambda *args:Observation('ambiguous',1.,1.,1.1,coverage_checked=True))
    original=scheduler.solve
    def counted(*args,**kw):
        assert not any(v is not None and v.kind=='upper' for v in kw.get('cost_views',()))
        return original(*args,**kw)
    monkeypatch.setattr(scheduler,'solve',counted)
    r=evaluate(n,sources,goal,(True,False),FakeClient(),cache_only=True,tolerance=.01)
    assert r.nominal and r.upper and r.lower and r.nominal.routes[0].arcs
    assert r.upper.routes[0].seconds>r.nominal.routes[0].seconds
    assert r.upper.seconds==pytest.approx(r.nominal.seconds,abs=1e-6)


def test_nominal_reprices_all_saved_bounds_when_shortest_is_closed(monkeypatch):
    from custom_components.meetup.traffic import scheduler
    from custom_components.meetup.solver import reprice_witness
    points=[xy(0),xy(1000),xy(0,1000),xy(1000,1000)]
    n=compile_network(osm(points,[((1,2),{'maxspeed':'36','foot':'no'}),((1,3,4,2),{'maxspeed':'36','foot':'no'})]))
    sources=tuple(src(n,p,'car') for p in points[:2])
    fast=solve(n,sources);assert fast is not None
    def observation(m,a,run):return Observation('closed') if n.car.edge_way[n.car.arc_edge[a]]==100 else Observation('unmonitored',1.,1.,1.)
    obs={a:observation(None,a,None) for a in range(len(n.car.arc_edge))};v=TrafficCostView(n.car,obs,'nominal');views=(v,v)
    backup=solve(n,sources,cost_views=views,reuse=False);assert backup is not None and backup.seconds>fast.seconds
    assert reprice_witness(n,sources,None,fast,views) is None
    mock_observations(monkeypatch,observation)
    original=scheduler.solve;calls=[]
    def checked(*args,**kw):
        if kw['cost_views'][0] is not None and kw['cost_views'][0].kind=='optimistic':calls.append(kw['incumbents'])
        return original(*args,**kw)
    monkeypatch.setattr(scheduler,'solve',checked)
    result=evaluate(n,sources,None,(True,True),FakeClient(),cache_only=True,prove=False,incumbents=(fast,backup))
    assert len(calls)==1 and fast in calls[0] and backup in calls[0]
    assert result.nominal and result.nominal.seconds==pytest.approx(backup.seconds,abs=1e-6)


@pytest.mark.parametrize('mode',['car','taxi'])
@pytest.mark.parametrize('interval',[(0.,1.),(.2,.8)])
def test_nominal_optimum_reused_after_coverage_increases_off_route(monkeypatch,mode,interval):
    from custom_components.meetup.traffic import scheduler
    from custom_components.meetup.traffic.matching import Evidence
    a,b,c,d=xy(0),xy(100),xy(0,100),xy(100,100)
    net=compile_network(osm([a,b,c,d],[((1,2),{'maxspeed':'36'}),((1,3,4,2),{'maxspeed':'36'})]))
    starts=tuple(src(net,p,mode) for p in (a,b))
    client=FakeClient();original=scheduler.solve;calls=[]
    def bulk(self,run,cancel=None):
        obs=Evidence();obs.covered=bytes([bool(run.snapshot)])*len(net.car.arc_edge)
        if run.snapshot:
            for i in range(len(net.car.arc_edge)):
                if net.car.edge_way[net.car.arc_edge[i]]==101:obs[i]=Observation('vector',1.,1.,1.,((*interval,2.,2.,2.),))
        return obs
    monkeypatch.setattr(Matcher,'bulk',bulk)
    def counted(*args,**kwargs):
        calls.append(kwargs['cost_views'][0].kind if kwargs['cost_views'][0] is not None else 'static');return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',counted)
    out=evaluate(net,starts,None,(True,True),client,prove=False)
    assert client.run.snapshot and out.nominal and not out.incomplete
    assert calls.count('static')==1 and calls.count('optimistic')<=1
    assert out.nominal.seconds==pytest.approx(original(net,starts).seconds)


@pytest.mark.parametrize('kind,rate',[('lower',1.5),('nominal',2.),('upper',3.)])
def test_full_arc_interval_is_a_single_weight(kind,rate):
    n=compile_network(osm([xy(0),xy(100)],[((1,2),{'maxspeed':'36'})]))
    base=n.car.arc_base_time[0]
    full=TrafficCostView(n.car,{0:Observation('vector',1.,1.,1.,((0.,1.,1.5,2.,3.),))},kind)
    partial=TrafficCostView(n.car,{0:Observation('vector',1.,1.,1.,((.001,1.,1.5,2.,3.),))},kind)
    assert 0 not in full.pieces and full.costs[0]==base*rate
    assert full.cost(0,.2,.7)==pytest.approx(.5*base*rate)
    assert 0 in partial.pieces and partial.cost(0,0.,.001)==pytest.approx(.001*base)


def test_nominal_grouping_defers_same_cost_refinement(monkeypatch):
    from dataclasses import replace
    from custom_components.meetup.traffic import scheduler
    a,b,c=xy(0),xy(2),xy(200)
    net=compile_network(osm([a,c],[((1,2),{'maxspeed':'36'})]))
    starts=(replace(src(net,a,'taxi'),group=1),replace(src(net,b,'taxi'),group=1),src(net,c,'taxi'))
    original=scheduler.solve;calls=[]
    def counted(*args,**kwargs):
        calls.append((kwargs['cost_views'][0].kind if kwargs['cost_views'][0] is not None else 'static',kwargs.get('group_tolerance',0.)))
        return original(*args,**kwargs)
    monkeypatch.setattr(scheduler,'solve',counted)
    out=evaluate(net,starts,None,(True,True,True),FakeClient(),prove=False,tolerance=10.)
    assert out.nominal and out.nominal.group_lower is None
    assert calls and all(tolerance==0. for role,tolerance in calls)
    assert calls.count(('static',0.))==1
    exact=evaluate(net,starts,None,(True,True,True),FakeClient(),prove=True,tolerance=10.)
    assert exact.nominal and exact.lower and exact.nominal.seconds>=exact.lower.seconds-1e-8

def test_checked_coverage_is_independent_of_cost_uncertainty():
    n=compile_network(osm([xy(0),xy(100)],[((1,2),{'oneway':'yes'})]))
    m=Matcher(n);run=FakeRun()
    assert not m.observe(0,run).examined
    keys=m.tiles(0)
    for k in keys:run.snapshot['vector',k]=()
    o=m.observe(0,run)
    assert o.examined and o.known and o.state=='unmonitored'
    assert m.bulk(run).get(0).examined
    assert Observation('ambiguous',coverage_checked=True).examined
    assert not Observation('ambiguous',coverage_checked=True).known
    assert not Observation('partial_vector').examined
    assert not Observation('unknown',1.,2.,inf).examined
    run.snapshot.pop(('vector',next(iter(keys))))
    assert not m.observe(0,run).examined


def test_raster_checked_even_without_attributable_report(monkeypatch):
    from custom_components.meetup.traffic import matching
    n=compile_network(osm([xy(0),xy(100)],[((1,2),{})]))
    m=Matcher(n,strategy='raster');run=FakeRun()
    monkeypatch.setattr(matching,'raster_estimate',lambda *args:Observation('raster_unknown'))
    assert not m.observe(0,run).examined
    for k in m.tiles(0):run.snapshot['raster',k]=(256,b'')
    o=m.observe(0,run)
    assert o.examined and not o.known and o.state=='raster_unknown'


def test_checked_view_excludes_unexamined_and_ambiguous_closures():
    n=compile_network(osm([xy(0),xy(100),xy(200)],[((1,2,3),{})]))
    c=n.car
    o=Evidence({0:Observation('unknown',1.,2.,inf),1:Observation('ambiguous',1.,2.,inf,coverage_checked=True),
                2:Observation('ambiguous',ambiguous_closure=True,coverage_checked=True)},
               bytes([0,0,0,1]))
    checked=TrafficCostView(c,o,'checked')
    assert checked.cost(0)==inf and not checked.complete([0])
    assert checked.cost(1)==pytest.approx(2*c.arc_base_time[1]) and checked.complete([1])
    assert checked.cost(2)==inf and not checked.complete([2])
    assert checked.cost(3)==c.arc_base_time[3] and checked.complete([3])
    nominal=TrafficCostView(c,o,'nominal')
    assert nominal.cost(0)==pytest.approx(2*c.arc_base_time[0])
    assert not nominal.complete([1])
    assert TrafficCostView(c,o,'checked',enabled=False).costs==c.arc_base_time


def test_checked_view_does_not_use_unknown_road_to_fixed_destination():
    n=compile_network(osm([xy(0),xy(100)],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    s=[src(n,xy(0),'car')];t=prepare_target(n,ConnectorGuard(n),xy(100),1.)
    static=solve(n,s,t)
    assert static is not None
    checked=TrafficCostView(n.car,{},'checked')
    # An unexamined road cannot carry the physical car witness.
    from custom_components.meetup.solver import reprice_witness
    assert reprice_witness(n,s,t,static,(checked,)) is None
    checked=TrafficCostView(n.car,{0:Observation('unmonitored',1.,1.,1.)},'checked')
    assert reprice_witness(n,s,t,static,(checked,)).seconds==pytest.approx(static.seconds)



@pytest.mark.parametrize('observation',[
    Observation('unknown',1.,2.,inf),
    Observation('partial_vector',1.,2.,inf,((.2,.7,1.5,3.,inf),)),
    Observation('unmonitored',1.,1.,1.),
    Observation('vector',1.,2.,3.,((.2,.7,2.,4.,5.),)),
    Observation('raster_unknown',coverage_checked=True),
    Observation('ambiguous',1.,2.,inf,ambiguous_closure=True,coverage_checked=True),
    Observation('closed',inf,inf,inf),
])
def test_optimistic_checked_cost_order(observation):
    n=compile_network(osm([xy(0),xy(100)],[((1,2),{'oneway':'yes'})]))
    c=n.car;obs=Evidence({0:observation})
    lower,optimistic,checked=(TrafficCostView(c,obs,k) for k in ('lower','optimistic','checked'))
    nominal=TrafficCostView(c,obs,'nominal')
    for l,r in [(0.,1.),(0.,.1),(.1,.5),(.2,.7),(.7,1.)]:
        assert lower.cost(0,l,r)<=optimistic.cost(0,l,r)<=checked.cost(0,l,r)
        if observation.examined and not observation.ambiguous_closure:
            assert optimistic.cost(0,l,r)==checked.cost(0,l,r)==nominal.cost(0,l,r)
        else:
            assert optimistic.cost(0,l,r)==lower.cost(0,l,r)
            assert checked.cost(0,l,r)==inf


def test_optimistic_unknown_is_free_but_not_checked():
    n=compile_network(osm([xy(0),xy(100)],[((1,2),{'oneway':'yes'})]))
    c=n.car
    assert TrafficCostView(c,{},'optimistic').cost(0)==c.arc_base_time[0]
    assert TrafficCostView(c,{},'checked').cost(0)==inf
    obs=Evidence(covered=b'\x01')
    assert TrafficCostView(c,obs,'checked').cost(0)==TrafficCostView(c,obs,'optimistic').cost(0)==c.arc_base_time[0]


@pytest.mark.parametrize('observation,seconds',[
    (Observation('unknown'),None),
    (Observation('ambiguous',ambiguous_closure=True,coverage_checked=True),None),
    (Observation('closed'),None),
    (Observation('unmonitored',1.,1.,1.),10.),
    (Observation('vector',2.,2.,2.),20.),
])
def test_checked_witness_is_revalidated_without_free_flow_fallback(monkeypatch,observation,seconds):
    from custom_components.meetup.traffic.scheduler import TrafficResult,TrafficSession,revalidate_witness
    a,b=xy(0),xy(100)
    net=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    starts=(src(net,a,'car'),);goal=prepare_target(net,ConnectorGuard(net),b,1.)
    obs=Evidence({0:Observation('unmonitored',1.,1.,1.)});view=TrafficCostView(net.car,obs,'checked')
    r=solve(net,starts,goal,cost_views=(view,))
    tr=TrafficResult(r,r,r,obs,(view,),False,'local_within_tolerance',0)
    client=FakeClient();session=TrafficSession(client.begin())
    monkeypatch.setattr(Matcher,'observe',lambda *args:observation)
    out=revalidate_witness(net,starts,goal,(True,),tr,session,client,frozenset())
    if seconds is None:assert out is None
    else:
        assert out.nominal.seconds==pytest.approx(seconds)
        assert not out.incomplete and out.nominal_views[0].kind=='checked'
        assert out.lower is None and out.upper is None


@pytest.mark.parametrize('observation,available',[(Observation('closed'),True),(Observation('unknown'),False)])
def test_checked_car_can_wait_on_examined_closed_start(observation,available):
    from custom_components.meetup.solver import reprice_witness
    a,b=xy(0),xy(100)
    net=compile_network(osm([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
    sources=(src(net,a,'car'),src(net,b,'walking'))
    static=solve(net,sources)
    view=TrafficCostView(net.car,{0:observation},'checked')
    assert view.cost(0)==inf
    result=solve(net,sources,cost_views=(view,None))
    if available:
        assert result is not None and not result.routes[0].arcs
        assert result.routes[0].seconds==0.
        assert result.routes[1].seconds==pytest.approx(100/1.4)
        assert reprice_witness(net,sources,None,result,(view,None)) is not None
    else:
        assert result is None
    assert reprice_witness(net,sources,None,static,(view,None)) is None

