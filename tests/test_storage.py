import json,struct,zlib,time
from pathlib import Path
import pytest
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.prepared import PreparedDisk,encode,decode
from custom_components.meetup.tiles import TileDisk,TileRecord,records_key,TileProvider
from custom_components.meetup.overpass import Budget,FetchDeferred
from custom_components.meetup.pbf import PBFIndex,covered
from custom_components.meetup.tile_grid import point_tile,tile_bbox
from test_core import xy,osm


def test_binary_csr_round_trip_and_corruption(tmp_path):
    a,b=xy(0),xy(100);data=osm([a,b],[((1,2),{'oneway':'yes'})]);key=point_tile(a)
    record=TileRecord(key,tuple(data),time.time(),'test');records={key:record};network=compile_network(data)
    disk=PreparedDisk(tmp_path);disk.save(records,network);restored=disk.load(records)
    assert restored is not None
    assert restored.walk.edge_len==network.walk.edge_len
    assert restored.car.arc_base_time==network.car.arc_base_time
    assert restored.car.turn_rev_targets==network.car.turn_rev_targets
    assert restored.car_to_walk_edge==network.car_to_walk_edge
    raw=disk.path.read_bytes();disk.path.write_bytes(raw[:-1]+bytes([raw[-1]^1]));assert disk.load(records) is None
    disk.save(records,network);assert disk.load({}) is None


def test_raw_tile_clean_slate_and_budget(tmp_path):
    a,b=xy(0),xy(100);key=point_tile(a);record=TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test')
    d=TileDisk(tmp_path);legacy=tmp_path/'xyz13-safety1';legacy.mkdir();assert d.read(key) is None
    d.write(record);assert d.read(key)==record;d.clear();assert d.read(key) is None and legacy.exists()
    budget=Budget(tmp_path/'budget.json',2,100)
    t=budget.reserve(60);budget.settle(t,30);t=budget.reserve(80);assert t[1]==70;budget.settle(t,20)
    with pytest.raises(FetchDeferred,match='request_budget'):Budget(tmp_path/'budget.json',2,100).reserve(1)


def vi(n):
    out=bytearray()
    while n>127:out.append((n&127)|128);n>>=7
    out.append(n);return bytes(out)


def field(n,v):return vi(n*8)+vi(v) if isinstance(v,int) else vi(n*8+2)+vi(len(v))+v

def zz(n):return (n<<1) if n>=0 else (-n<<1)-1

def pack(ns):return b''.join(map(vi,ns))

def blob(kind,payload):
    body=field(2,len(payload))+field(3,zlib.compress(payload));h=field(1,kind)+field(3,len(body))
    return struct.pack('>I',len(h))+h+body


def test_real_pbf_binary_full_way_and_coverage(tmp_path):
    a=xy(0);key=point_tile(a);s,w,n,e=tile_bbox(key);p=((s+n)/2,w-.01);q=((s+n)/2,e+.01)
    lats=[round(x[0]*1e7) for x in (p,q)];lons=[round(x[1]*1e7) for x in (p,q)]
    dense=field(1,pack([zz(1),zz(1)]))+field(8,pack([zz(lats[0]),zz(lats[1]-lats[0])]))+field(9,pack([zz(lons[0]),zz(lons[1]-lons[0])]))+field(10,b'\0\0')
    way=field(1,100)+field(2,pack([1]))+field(3,pack([2]))+field(8,pack([zz(1),zz(1)]))
    stringtable=b''.join(field(1,x) for x in (b'',b'highway',b'residential'))
    block=field(1,stringtable)+field(2,field(2,dense)+field(3,way))
    path=tmp_path/'sample.osm.pbf';path.write_bytes(blob(b'OSMHeader',field(4,b'OsmSchema-V0.6')+field(4,b'DenseNodes'))+blob(b'OSMData',block))
    polygon=[[[w-.1,s-.1],[e+.1,s-.1],[e+.1,n+.1],[w-.1,n+.1],[w-.1,s-.1]]]
    coverage=tmp_path/'sample.geojson';coverage.write_text(json.dumps({'type':'Polygon','coordinates':polygon}))
    idx=PBFIndex(path,tmp_path/'index.sqlite');assert idx.covers((s,w,n,e))
    elements=list(idx.tile((s,w,n,e)));assert {x['id'] for x in elements}=={1,2,100};assert idx.ready()
    assert any(x['id']==2 and x['lon']>e for x in elements)
    assert compile_network(elements).clean
    assert list(idx.tile((s,w,n,e)))==elements
    before=idx.version;coverage.write_text(coverage.read_text()+' ')
    assert idx.version!=before and not idx.ready()
    idx.build();assert idx.ready()
    # Missing reference cannot be safely located, so the extract fails closed.
    bad=field(1,100)+field(2,pack([1]))+field(3,pack([2]))+field(8,pack([zz(1),zz(2)]))
    path.write_bytes(blob(b'OSMData',field(1,stringtable)+field(2,field(2,dense)+field(3,bad))))
    with pytest.raises(ValueError,match='incomplete_extract'):list(idx.tile((s,w,n,e)))
    class Fallback:
        parallelism=1
        def fetch_batch(self,keys,**kw):return {k:() for k in keys}
    provider=TileProvider(TileDisk(tmp_path),Fallback(),idx)
    assert provider.get_many((key,))[0][1].source=='overpass'
    hole=(((w+e)/2-.001,(s+n)/2-.001),((w+e)/2+.001,(s+n)/2-.001),((w+e)/2+.001,(s+n)/2+.001),((w+e)/2-.001,(s+n)/2+.001))
    assert not covered((s,w,n,e),((tuple(map(tuple,polygon[0])),hole),))


def test_spatial_snapshot_restores_without_rebuilding_bvh(monkeypatch):
    from custom_components.meetup.csr_graph import SpatialIndex
    a,b=xy(0),xy(100);network=compile_network(osm([a,b],[((1,2),{})]));blob=encode(network,b'z'*32)
    expected=list(network.car_index.radius(a,20.))
    def forbidden(*args):raise AssertionError('snapshot must contain the compiled BVH')
    monkeypatch.setattr(SpatialIndex,'__init__',forbidden)
    loaded=decode(blob,b'z'*32)
    assert list(loaded.car_index.radius(a,20.))==expected
    assert loaded.walk_index.lo is loaded.car_index.lo

def test_pbf_background_provider_does_not_build_in_search(tmp_path):
    class Pending:
        version='test'
        def covers(self,bbox):return True
        def ready(self):return False
        def start(self):self.started=True
        def tile(self,*args,**kwargs):raise AssertionError('must not block on index')
    class Fallback:
        parallelism=1
        def fetch_batch(self,keys,**kw):return {k:() for k in keys}
    p=Pending();provider=TileProvider(TileDisk(tmp_path),Fallback(),p)
    assert provider.get_many((point_tile(xy(0)),))[0][1].source=='overpass'
    assert p.started

def test_pbf_segment_intersection_includes_boundary_and_rejects_bbox_false_positive():
    from custom_components.meetup.pbf import segment_hits
    box=(0.,0.,1.,1.)
    assert segment_hits((-1.,.5),(2.,.5),box)
    assert segment_hits((-1.,0.),(0.,0.),box)
    assert not segment_hits((-1.,.5),(.5,2.),box)

def test_lru_preserves_active_tiles_across_instances(tmp_path):
    a=TileDisk(tmp_path,max_mib=0);b=TileDisk(tmp_path,max_mib=0)
    a.protect({(1,1)});a.write(TileRecord((1,1),(),time.time(),'test'))
    b.write(TileRecord((1,2),(),time.time(),'test'))
    b.write(TileRecord((1,3),(),time.time(),'test'))
    assert a.read((1,1)) is not None and b.read((1,2)) is None
    a.protect(());b.prune();assert a.read((1,1)) is None


def test_overpass_retry_after_persists(tmp_path,monkeypatch):
    from custom_components.meetup.overpass import OverpassPool,retry_after
    from email.utils import formatdate
    assert retry_after('120')==120
    assert 58<=retry_after(formatdate(time.time()+60,usegmt=True))<=60
    budget=Budget(tmp_path/'budget.json')
    url='https://example.com/api'
    p=OverpassPool([url],budget);p._mark(url,120)
    from hashlib import sha256
    assert OverpassPool([url],budget)._state()[sha256(url.encode()).hexdigest()][0]>=time.time()+119
    with pytest.raises(FetchDeferred,match='overpass_cooldown'):OverpassPool([url],budget).fetch_batch(((1,1),))


def test_pbf_cancel_and_connection_lifecycle(tmp_path,monkeypatch):
    from custom_components.meetup import pbf
    import sqlite3
    path=tmp_path/'sample.pbf';path.write_bytes(blob(b'OSMHeader',field(4,b'OsmSchema-V0.6')))
    area=tmp_path/'sample.poly';area.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    idx=PBFIndex(path,tmp_path/'index.sqlite')
    connections=[];connect=sqlite3.connect
    def track(*args,**kw):
        db=connect(*args,**kw);connections.append(db);return db
    monkeypatch.setattr(pbf.sqlite3,'connect',track)
    idx.build();assert idx.ready()
    list(idx.tile((.2,.2,.3,.3)))
    for db in connections:
        with pytest.raises(sqlite3.ProgrammingError):db.execute('select 1')
    idx.close()
    with pytest.raises(InterruptedError):idx._check()


def test_stale_pbf_disk_tile_cannot_be_used_after_version_change(tmp_path):
    class Pending:
        version='new'
        def covers(self,bbox):return True
        def ready(self):return False
        def start(self):pass
    key=point_tile(xy(0));disk=TileDisk(tmp_path)
    disk.write(TileRecord(key,(),time.time(),'pbf','old'))
    assert TileProvider(disk,pbf=Pending()).get_many((key,),cache_only=True)[0][1] is None


def test_overpass_429_does_not_consume_download_budget_before_fallback(tmp_path,monkeypatch):
    from custom_components.meetup import overpass
    from urllib.error import HTTPError
    from io import BytesIO
    urls=['https://first.example/api','https://second.example/api']
    seen=[]
    class Response(BytesIO):
        pass
    def open_(req,**kw):
        seen.append(req.full_url)
        if req.full_url==urls[0]:raise HTTPError(req.full_url,429,'busy',{'Retry-After':'120'},BytesIO())
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',open_)
    budget=Budget(tmp_path/'budget.json',2,100)
    pool=overpass.OverpassPool(urls,budget)
    assert pool.fetch_batch(((1,1),))=={(1,1):()} and seen==urls
    rows=json.loads(budget.path.read_text())
    assert len(rows)==1 and sum(x[1] for x in rows)==len(b'{"elements":[]}')


@pytest.mark.parametrize('ready',[False,True])
def test_conflicting_tiles_are_repaired_with_cooldown(tmp_path,ready):
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from custom_components.meetup.tile_grid import destination
    k=point_tile(xy(0));s,w,n,e=tile_bbox(k);boundary=((s+n)/2,e)
    a=destination(boundary,270,100);b=destination(boundary,90,100);j=point_tile(b)
    correct=osm([a,b],[((1,2),{'maxspeed':'36'})]);bad=osm([a,b],[((1,2),{'maxspeed':'10'})])
    disk=TileDisk(tmp_path)
    disk.write(TileRecord(k,tuple(correct),time.time(),'pbf','fixture'))
    disk.write(TileRecord(j,tuple(bad),time.time(),'overpass'))
    class Local:
        version='fixture'
        def covers(self,bbox):return True
        def ready(self):return ready
        def start(self):pass
        def tile_many(self,boxes,**kw):
            for box in boxes:yield box,tuple(correct),self.version
    class Remote:
        calls=0;parallelism=1
        def fetch_batch(self,keys,**kw):
            self.calls+=1;return {k:correct for k in keys}
    remote=Remote()
    engine=SearchEngine(TileProvider(disk,remote,Local()),PreparedDisk(tmp_path))
    # Seed both records to model a conflict in already active tiles.
    engine.records={k:disk.read(k),j:disk.read(j)}
    r=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),[False,False],radius=1.,max_extensions=0)
    assert r['route_available'] and r['clean']
    if ready:
        assert remote.calls==0 and all(x.source=='pbf' for x in engine.records.values())
        assert engine.provider.repair(k).source=='pbf'
        assert engine.provider.repair(k) is None and remote.calls==0
    else:
        assert remote.calls==2 and all(x.source_version=='conflict-repair' for x in engine.records.values())
        assert engine.provider.repair(k) is None and remote.calls==2


def test_records_key_reuses_content_fingerprints(monkeypatch):
    from custom_components.meetup import tiles
    from dataclasses import replace
    k=(1,2);row=TileRecord(k,({'type':'node','id':1,'lat':1.,'lon':2.},),1.,'test')
    refreshed=replace(row,fetched=2.,source='overpass')
    changed=replace(row,elements=({'type':'node','id':1,'lat':2.,'lon':2.},))
    def forbidden(*args):raise AssertionError('serializing tile during key lookup')
    monkeypatch.setattr(tiles,'canonical',forbidden)
    assert tiles.records_key({k:row})==tiles.records_key({k:refreshed})
    assert tiles.records_key({k:row})!=tiles.records_key({k:changed})
    assert len(row.fingerprint)==32

def test_overpass_download_limit_stops_without_backoff(tmp_path,monkeypatch):
    from custom_components.meetup import overpass
    from io import BytesIO
    seen=[]
    def open_(req,**kw):
        seen.append(req.full_url);return BytesIO(b'x'*101)
    monkeypatch.setattr(overpass,'urlopen',open_)
    budget=Budget(tmp_path/'budget.json',5,100)
    pool=overpass.OverpassPool(['https://first.example/api'],budget)
    with pytest.raises(FetchDeferred,match='^download_budget$'):pool.fetch_batch(((1,1),))
    assert seen==['https://first.example/api']
    assert pool._state()=={}
    rows=json.loads(budget.path.read_text());assert len(rows)==1 and rows[0][1]==100


def test_private_overpass_auto_never_discloses_query_to_public_server():
    from custom_components.meetup.overpass import overpass_endpoints,PUBLIC_ENDPOINTS
    private='https://private.example/api'
    assert overpass_endpoints(private)==(private,)
    assert overpass_endpoints()==PUBLIC_ENDPOINTS
    assert overpass_endpoints(PUBLIC_ENDPOINTS[1])==PUBLIC_ENDPOINTS[::-1]
    assert overpass_endpoints(private,PUBLIC_ENDPOINTS[0])==(private,PUBLIC_ENDPOINTS[0])


def test_tile_read_survives_failed_lru_touch(tmp_path,monkeypatch):
    from custom_components.meetup import tiles
    key=point_tile(xy(0));record=TileRecord(key,(),time.time(),'test')
    disk=TileDisk(tmp_path);disk.write(record)
    def denied(*a,**kw):raise PermissionError('read-only timestamp')
    monkeypatch.setattr(tiles.os,'utime',denied)
    assert disk.read(key)==record


def test_old_pbf_tile_stays_in_memory_until_version_changes(tmp_path):
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from custom_components.meetup.tile_grid import destination
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90,100)
    raw=tuple(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,raw,time.time()-8*86400,'pbf','fixture'))
    class Local:
        version='fixture'
        def covers(self,bbox):return True
        def ready(self):return True
        def tile_many(self,boxes,**kw):
            for box in boxes:yield box,raw,self.version
    local=Local()
    class CountedProvider(TileProvider):
        calls=0
        def get_many(self,keys,**kw):
            if keys:self.calls+=1
            return super().get_many(keys,**kw)
    provider=CountedProvider(disk,pbf=local)
    engine=SearchEngine(provider,PreparedDisk(tmp_path))
    positions=(Position(a,'walking',1.4,0.),Position(b,'stationary',1.4,0.,True))
    assert engine.calculate(positions,[False,False],radius=1.,max_extensions=0)['route_available']
    assert provider.calls==1
    assert engine.calculate(positions,[False,False],radius=1.,max_extensions=0)['route_available']
    assert provider.calls==1
    local.version='new'
    assert engine.calculate(positions,[False,False],radius=1.,max_extensions=0)['route_available']
    assert provider.calls==2 and engine.records[key].source_version=='new'


def test_pbf_filters_only_irrelevant_restrictions_and_preserves_fail_closed(tmp_path):
    # A missing non-highway way must not invalidate a tile merely because
    # a bicycle restriction or an exempt motorcar relation references it.
    from custom_components.meetup.pbf import primitive
    from custom_components.meetup.csr_graph import car_restriction
    strings=['','highway','residential','type','restriction','restriction:bicycle','no_left_turn','except','motorcar','from','via','to','restriction:motorcar:conditional','no_left_turn @ (Mo-Fr)']
    st=b''.join(field(1,x.encode()) for x in strings)
    dense=field(1,pack([zz(1),zz(1)]))+field(8,pack([zz(5000000),zz(1000)]))+field(9,pack([zz(5000000),zz(1000)]))+field(10,b'\0\0')
    way=field(1,100)+field(2,pack([1]))+field(3,pack([2]))+field(8,pack([zz(1),zz(1)]))
    def relation(i,keys,values):
        return field(1,i)+field(2,pack(keys))+field(3,pack(values))+field(8,pack([9,10,11]))+field(9,pack([zz(100),zz(-98),zz(198)]))+field(10,pack([1,0,1]))
    bicycle=relation(300,[3,5],[4,6]);exempt=relation(301,[3,4,7],[4,6,8])
    real=relation(302,[3,12],[4,13])
    def block(rels):return field(1,st)+field(2,field(2,dense)+field(3,way)+b''.join(field(4,r) for r in rels))
    path=tmp_path/'sample.pbf';path.write_bytes(blob(b'OSMData',block([bicycle,exempt])))
    coverage=tmp_path/'sample.poly';coverage.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    idx=PBFIndex(path,tmp_path/'index.sqlite')
    assert {x['id'] for x in idx.tile((.4,.4,.6,.6))}=={1,2,100}
    assert [r['id'] for r in primitive(block([bicycle,exempt,real]),{4})]==[302]
    assert car_restriction({'type':'restriction','restriction:motor_vehicle':'only_right_turn'})
    path.write_bytes(blob(b'OSMData',block([bicycle,exempt,real])))
    with pytest.raises(ValueError,match='incomplete_restriction_members'):list(idx.tile((.4,.4,.6,.6)))


def test_way_conflict_ignores_only_nonrouting_tags():
    from custom_components.meetup.csr_graph import compile_network
    raw=osm([xy(0),xy(100)],[((1,2),{'maxspeed':'36','name':'A'})])
    way=next(x for x in raw if x['type']=='way')
    assert compile_network([*raw,{**way,'tags':{**way['tags'],'name':'B','surface':'asphalt'}}]).clean
    for tags in ({'maxspeed':'10'},{'access':'private'},{'oneway':'yes'},{'motorroad':'yes'},{'parking:left':'no_stopping'}):
        assert not compile_network([*raw,{**way,'tags':{**way['tags'],**tags}}]).clean


def test_compact_refs_coordinates_and_filtered_nodes():
    from array import array
    from custom_components.meetup.pbf import pack_refs,unpack_refs,compact_coord,coord,primitive
    refs=[1,2**62,3,2**62+9,1]
    assert unpack_refs(pack_refs(refs))==refs and unpack_refs(b'')==[]
    for v in (48.1234567,-179.1234567,48.123456789):
        assert coord(compact_coord(v))==v
    assert type(compact_coord(48.1234567)) is int
    assert type(compact_coord(48.123456789)) is float
    st=b''.join(field(1,t) for t in (b'',b'barrier',b'gate',b'name',b'private',b'access'))
    dense=field(1,pack([zz(1)]*3))+field(8,pack([0]*3))+field(9,pack([0]*3))+field(10,pack([3,4,0,1,2,0,5,4,0]))
    rows=list(primitive(field(1,st)+field(2,field(2,dense)),{2},array('q',[1])))
    assert [(r['id'],r['tags']) for r in rows]==[(1,{}),(2,{'barrier':'gate'})]


def test_compact_pbf_batch_and_source_preference(tmp_path):
    import sqlite3
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);box=(s,w,n,e)
    st=b''.join(field(1,t) for t in (b'',b'highway',b'residential',b'barrier',b'gate',b'name',b'ignored',b'construction'))
    lat=round((s+n)/2*1e7);lon=round((w+e)/2*1e7)
    dense=field(1,pack([zz(1)]*4))+field(8,pack([zz(lat),0,0,0]))+field(9,pack([zz(lon),zz(10),zz(10),zz(10)]))+field(10,pack([0,0,3,4,5,6,0,5,6,0]))
    way=field(1,100)+field(2,pack([1,5]))+field(3,pack([2,6]))+field(8,pack([zz(1),zz(1)]))
    irrelevant=field(1,101)+field(2,pack([1]))+field(3,pack([7]))+field(8,pack([zz(4),zz(1)]))
    path=tmp_path/'sample.pbf';path.write_bytes(blob(b'OSMData',field(1,st)+field(2,field(2,dense)+field(3,way)+field(3,irrelevant))))
    area=tmp_path/'sample.geojson';area.write_text(json.dumps({'type':'Polygon','coordinates':[[[w-.2,s-.2],[e+.2,s-.2],[e+.2,n+.2],[w-.2,n+.2],[w-.2,s-.2]]]}))
    idx=PBFIndex(path,tmp_path/'index.sqlite');idx.build()
    with sqlite3.connect(idx.index) as db:
        assert db.execute('select count(*) from nodes').fetchone()==(4,)
        assert db.execute('select count(*) from ways').fetchone()==(2,)
        assert db.execute('select count(*) from barrier_boxes').fetchone()==(1,)
        assert not db.execute("select 1 from sqlite_master where name in ('refs','refs_node','refs_way','nodes_coord','members_rel')").fetchone()
        assert db.execute('select tags from nodes where id=1').fetchone()==(None,)
        assert db.execute('select typeof(lat) from nodes where id=1').fetchone()==('integer',)
    expected=tuple(idx.tile(box));assert {x['id'] for x in expected}=={1,2,3,100}
    assert next(x for x in expected if x['id']==100)['tags']=={'highway':'residential'}
    second=(s,w+.000001,n,e)
    assert {b:r for b,r,_ in idx.tile_many((box,second))}=={b:tuple(idx.tile(b)) for b in (box,second)}
    disk=TileDisk(tmp_path);provider=TileProvider(disk,pbf=idx)
    for version in ('','conflict-repair'):
        old=TileRecord(key,(),time.time(),'overpass',version);disk.write(old)
        assert not provider.current(old)
        row=provider.get_many((key,))[0][1]
        assert row.source=='pbf' and row.source_version==idx.version and row.elements
    assert provider.repair(key).source=='pbf'


def test_pbf_restriction_via_node_closure(tmp_path):
    strings=['','highway','residential','type','restriction','no_left_turn','from','via','to']
    st=b''.join(field(1,t.encode()) for t in strings)
    dense=field(1,pack([zz(1)]*4))+field(8,pack([zz(5000000),100,100,100]))+field(9,pack([zz(5000000),100,100,100]))+field(10,b'\0'*4)
    def way(i,refs):
        return field(1,i)+field(2,pack([1]))+field(3,pack([2]))+field(8,pack([zz(refs[0]),zz(refs[1]-refs[0])]))
    def rel(via):
        return field(1,300)+field(2,pack([3,4]))+field(3,pack([4,5]))+field(8,pack([6,7,8]))+field(9,pack([zz(100),zz(via-100),zz(101-via)]))+field(10,pack([1,0,1]))
    path=tmp_path/'sample.pbf';area=tmp_path/'sample.poly';area.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    def write(via):path.write_bytes(blob(b'OSMData',field(1,st)+field(2,field(2,dense)+field(3,way(100,[1,2]))+field(3,way(101,[2,3]))+field(4,rel(via)))))
    write(4);idx=PBFIndex(path,tmp_path/'index.sqlite')
    assert {x['id'] for x in idx.tile((.4,.4,.6,.6))}=={1,2,3,4,100,101,300}
    write(5)
    with pytest.raises(ValueError,match='incomplete_restriction_members'):list(idx.tile((.4,.4,.6,.6)))


def test_pbf_auto_sidecar_latest_name(tmp_path):
    path=tmp_path/'bayern-latest.osm.pbf';path.write_bytes(b'')
    with pytest.raises(ValueError,match='PBF coverage sidecar missing'):PBFIndex(path,tmp_path/'index.sqlite')
    area=tmp_path/'bayern.poly';area.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    assert PBFIndex(path,tmp_path/'index.sqlite').covers((.2,.2,.3,.3))


def test_pbf_nonrouting_restriction_member_and_empty_way(tmp_path):
    strings=['','highway','residential','busway','type','restriction','no_left_turn','from','via','to']
    st=b''.join(field(1,t.encode()) for t in strings)
    dense=field(1,pack([zz(1)]*3))+field(8,pack([zz(5000000),100,100]))+field(9,pack([zz(5000000),100,100]))+field(10,b'\0'*3)
    def way(i,kind,refs):
        return field(1,i)+field(2,pack([1]))+field(3,pack([kind]))+field(8,pack(refs))
    rel=field(1,300)+field(2,pack([4,5]))+field(3,pack([5,6]))+field(8,pack([7,8,9]))+field(9,pack([zz(100),zz(2-100),zz(101-2)]))+field(10,pack([1,0,1]))
    path=tmp_path/'sample.pbf';area=tmp_path/'sample.poly';area.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    data=field(2,dense)+field(3,way(100,2,[zz(1),zz(1)]))+field(3,way(101,3,[zz(2),zz(1)]))+field(3,way(102,2,[]))+field(4,rel)
    path.write_bytes(blob(b'OSMData',field(1,st)+field(2,data)))
    idx=PBFIndex(path,tmp_path/'index.sqlite')
    assert {x['id'] for x in idx.tile((.4,.4,.6,.6))}=={1,2,3,100,101,300}
):pool.fetch_batch(((1,1),))
    assert seen==['https://first.example/api']
    assert pool._state()=={}
    rows=json.loads(budget.path.read_text());assert len(rows)==1 and rows[0][1]==100


def test_private_overpass_auto_never_discloses_query_to_public_server():
    from custom_components.meetup.overpass import overpass_endpoints,PUBLIC_ENDPOINTS
    private='https://private.example/api'
    assert overpass_endpoints(private)==(private,)
    assert overpass_endpoints()==PUBLIC_ENDPOINTS
    assert overpass_endpoints(PUBLIC_ENDPOINTS[1])==PUBLIC_ENDPOINTS[::-1]
    assert overpass_endpoints(private,PUBLIC_ENDPOINTS[0])==(private,PUBLIC_ENDPOINTS[0])


def test_tile_read_survives_failed_lru_touch(tmp_path,monkeypatch):
    from custom_components.meetup import tiles
    key=point_tile(xy(0));record=TileRecord(key,(),time.time(),'test')
    disk=TileDisk(tmp_path);disk.write(record)
    def denied(*a,**kw):raise PermissionError('read-only timestamp')
    monkeypatch.setattr(tiles.os,'utime',denied)
    assert disk.read(key)==record


def test_old_pbf_tile_stays_in_memory_until_version_changes(tmp_path):
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.proximity import Position
    from custom_components.meetup.tile_grid import destination
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90,100)
    raw=tuple(osm([a,b],[((1,2),{'maxspeed':'36'})]))
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,raw,time.time()-8*86400,'pbf','fixture'))
    class Local:
        version='fixture'
        def covers(self,bbox):return True
        def ready(self):return True
        def tile_many(self,boxes,**kw):
            for box in boxes:yield box,raw,self.version
    local=Local()
    class CountedProvider(TileProvider):
        calls=0
        def get_many(self,keys,**kw):
            if keys:self.calls+=1
            return super().get_many(keys,**kw)
    provider=CountedProvider(disk,pbf=local)
    engine=SearchEngine(provider,PreparedDisk(tmp_path))
    positions=(Position(a,'walking',1.4,0.),Position(b,'stationary',1.4,0.,True))
    assert engine.calculate(positions,[False,False],radius=1.,max_extensions=0)['route_available']
    assert provider.calls==1
    assert engine.calculate(positions,[False,False],radius=1.,max_extensions=0)['route_available']
    assert provider.calls==1
    local.version='new'
    assert engine.calculate(positions,[False,False],radius=1.,max_extensions=0)['route_available']
    assert provider.calls==2 and engine.records[key].source_version=='new'


def test_pbf_filters_only_irrelevant_restrictions_and_preserves_fail_closed(tmp_path):
    # A missing non-highway way must not invalidate a tile merely because
    # a bicycle restriction or an exempt motorcar relation references it.
    from custom_components.meetup.pbf import primitive
    from custom_components.meetup.csr_graph import car_restriction
    strings=['','highway','residential','type','restriction','restriction:bicycle','no_left_turn','except','motorcar','from','via','to','restriction:motorcar:conditional','no_left_turn @ (Mo-Fr)']
    st=b''.join(field(1,x.encode()) for x in strings)
    dense=field(1,pack([zz(1),zz(1)]))+field(8,pack([zz(5000000),zz(1000)]))+field(9,pack([zz(5000000),zz(1000)]))+field(10,b'\0\0')
    way=field(1,100)+field(2,pack([1]))+field(3,pack([2]))+field(8,pack([zz(1),zz(1)]))
    def relation(i,keys,values):
        return field(1,i)+field(2,pack(keys))+field(3,pack(values))+field(8,pack([9,10,11]))+field(9,pack([zz(100),zz(-98),zz(198)]))+field(10,pack([1,0,1]))
    bicycle=relation(300,[3,5],[4,6]);exempt=relation(301,[3,4,7],[4,6,8])
    real=relation(302,[3,12],[4,13])
    def block(rels):return field(1,st)+field(2,field(2,dense)+field(3,way)+b''.join(field(4,r) for r in rels))
    path=tmp_path/'sample.pbf';path.write_bytes(blob(b'OSMData',block([bicycle,exempt])))
    coverage=tmp_path/'sample.poly';coverage.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    idx=PBFIndex(path,tmp_path/'index.sqlite')
    assert {x['id'] for x in idx.tile((.4,.4,.6,.6))}=={1,2,100}
    assert [r['id'] for r in primitive(block([bicycle,exempt,real]),{4})]==[302]
    assert car_restriction({'type':'restriction','restriction:motor_vehicle':'only_right_turn'})
    path.write_bytes(blob(b'OSMData',block([bicycle,exempt,real])))
    with pytest.raises(ValueError,match='incomplete_restriction_members'):list(idx.tile((.4,.4,.6,.6)))


def test_way_conflict_ignores_only_nonrouting_tags():
    from custom_components.meetup.csr_graph import compile_network
    raw=osm([xy(0),xy(100)],[((1,2),{'maxspeed':'36','name':'A'})])
    way=next(x for x in raw if x['type']=='way')
    assert compile_network([*raw,{**way,'tags':{**way['tags'],'name':'B','surface':'asphalt'}}]).clean
    for tags in ({'maxspeed':'10'},{'access':'private'},{'oneway':'yes'},{'motorroad':'yes'},{'parking:left':'no_stopping'}):
        assert not compile_network([*raw,{**way,'tags':{**way['tags'],**tags}}]).clean


def test_compact_refs_coordinates_and_filtered_nodes():
    from array import array
    from custom_components.meetup.pbf import pack_refs,unpack_refs,compact_coord,coord,primitive
    refs=[1,2**62,3,2**62+9,1]
    assert unpack_refs(pack_refs(refs))==refs and unpack_refs(b'')==[]
    for v in (48.1234567,-179.1234567,48.123456789):
        assert coord(compact_coord(v))==v
    assert type(compact_coord(48.1234567)) is int
    assert type(compact_coord(48.123456789)) is float
    st=b''.join(field(1,t) for t in (b'',b'barrier',b'gate',b'name',b'private',b'access'))
    dense=field(1,pack([zz(1)]*3))+field(8,pack([0]*3))+field(9,pack([0]*3))+field(10,pack([3,4,0,1,2,0,5,4,0]))
    rows=list(primitive(field(1,st)+field(2,field(2,dense)),{2},array('q',[1])))
    assert [(r['id'],r['tags']) for r in rows]==[(1,{}),(2,{'barrier':'gate'})]


def test_compact_pbf_batch_and_source_preference(tmp_path):
    import sqlite3
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);box=(s,w,n,e)
    st=b''.join(field(1,t) for t in (b'',b'highway',b'residential',b'barrier',b'gate',b'name',b'ignored',b'construction'))
    lat=round((s+n)/2*1e7);lon=round((w+e)/2*1e7)
    dense=field(1,pack([zz(1)]*4))+field(8,pack([zz(lat),0,0,0]))+field(9,pack([zz(lon),zz(10),zz(10),zz(10)]))+field(10,pack([0,0,3,4,5,6,0,5,6,0]))
    way=field(1,100)+field(2,pack([1,5]))+field(3,pack([2,6]))+field(8,pack([zz(1),zz(1)]))
    irrelevant=field(1,101)+field(2,pack([1]))+field(3,pack([7]))+field(8,pack([zz(4),zz(1)]))
    path=tmp_path/'sample.pbf';path.write_bytes(blob(b'OSMData',field(1,st)+field(2,field(2,dense)+field(3,way)+field(3,irrelevant))))
    area=tmp_path/'sample.geojson';area.write_text(json.dumps({'type':'Polygon','coordinates':[[[w-.2,s-.2],[e+.2,s-.2],[e+.2,n+.2],[w-.2,n+.2],[w-.2,s-.2]]]}))
    idx=PBFIndex(path,tmp_path/'index.sqlite');idx.build()
    with sqlite3.connect(idx.index) as db:
        assert db.execute('select count(*) from nodes').fetchone()==(4,)
        assert db.execute('select count(*) from ways').fetchone()==(2,)
        assert db.execute('select count(*) from barrier_boxes').fetchone()==(1,)
        assert not db.execute("select 1 from sqlite_master where name in ('refs','refs_node','refs_way','nodes_coord','members_rel')").fetchone()
        assert db.execute('select tags from nodes where id=1').fetchone()==(None,)
        assert db.execute('select typeof(lat) from nodes where id=1').fetchone()==('integer',)
    expected=tuple(idx.tile(box));assert {x['id'] for x in expected}=={1,2,3,100}
    assert next(x for x in expected if x['id']==100)['tags']=={'highway':'residential'}
    second=(s,w+.000001,n,e)
    assert {b:r for b,r,_ in idx.tile_many((box,second))}=={b:tuple(idx.tile(b)) for b in (box,second)}
    disk=TileDisk(tmp_path);provider=TileProvider(disk,pbf=idx)
    for version in ('','conflict-repair'):
        old=TileRecord(key,(),time.time(),'overpass',version);disk.write(old)
        assert not provider.current(old)
        row=provider.get_many((key,))[0][1]
        assert row.source=='pbf' and row.source_version==idx.version and row.elements
    assert provider.repair(key).source=='pbf'


def test_pbf_restriction_via_node_closure(tmp_path):
    strings=['','highway','residential','type','restriction','no_left_turn','from','via','to']
    st=b''.join(field(1,t.encode()) for t in strings)
    dense=field(1,pack([zz(1)]*4))+field(8,pack([zz(5000000),100,100,100]))+field(9,pack([zz(5000000),100,100,100]))+field(10,b'\0'*4)
    def way(i,refs):
        return field(1,i)+field(2,pack([1]))+field(3,pack([2]))+field(8,pack([zz(refs[0]),zz(refs[1]-refs[0])]))
    def rel(via):
        return field(1,300)+field(2,pack([3,4]))+field(3,pack([4,5]))+field(8,pack([6,7,8]))+field(9,pack([zz(100),zz(via-100),zz(101-via)]))+field(10,pack([1,0,1]))
    path=tmp_path/'sample.pbf';area=tmp_path/'sample.poly';area.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    def write(via):path.write_bytes(blob(b'OSMData',field(1,st)+field(2,field(2,dense)+field(3,way(100,[1,2]))+field(3,way(101,[2,3]))+field(4,rel(via)))))
    write(4);idx=PBFIndex(path,tmp_path/'index.sqlite')
    assert {x['id'] for x in idx.tile((.4,.4,.6,.6))}=={1,2,3,4,100,101,300}
    write(5)
    with pytest.raises(ValueError,match='incomplete_restriction_members'):list(idx.tile((.4,.4,.6,.6)))


def test_pbf_auto_sidecar_latest_name(tmp_path):
    path=tmp_path/'bayern-latest.osm.pbf';path.write_bytes(b'')
    with pytest.raises(ValueError,match='PBF coverage sidecar missing'):PBFIndex(path,tmp_path/'index.sqlite')
    area=tmp_path/'bayern.poly';area.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    assert PBFIndex(path,tmp_path/'index.sqlite').covers((.2,.2,.3,.3))


def test_pbf_nonrouting_restriction_member_and_empty_way(tmp_path):
    strings=['','highway','residential','busway','type','restriction','no_left_turn','from','via','to']
    st=b''.join(field(1,t.encode()) for t in strings)
    dense=field(1,pack([zz(1)]*3))+field(8,pack([zz(5000000),100,100]))+field(9,pack([zz(5000000),100,100]))+field(10,b'\0'*3)
    def way(i,kind,refs):
        return field(1,i)+field(2,pack([1]))+field(3,pack([kind]))+field(8,pack(refs))
    rel=field(1,300)+field(2,pack([4,5]))+field(3,pack([5,6]))+field(8,pack([7,8,9]))+field(9,pack([zz(100),zz(2-100),zz(101-2)]))+field(10,pack([1,0,1]))
    path=tmp_path/'sample.pbf';area=tmp_path/'sample.poly';area.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    data=field(2,dense)+field(3,way(100,2,[zz(1),zz(1)]))+field(3,way(101,3,[zz(2),zz(1)]))+field(3,way(102,2,[]))+field(4,rel)
    path.write_bytes(blob(b'OSMData',field(1,st)+field(2,data)))
    idx=PBFIndex(path,tmp_path/'index.sqlite')
    assert {x['id'] for x in idx.tile((.4,.4,.6,.6))}=={1,2,3,100,101,300}
