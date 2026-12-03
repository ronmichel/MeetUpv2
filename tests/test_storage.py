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
    coverage=tmp_path/'area.geojson';coverage.write_text(json.dumps({'type':'Polygon','coordinates':polygon}))
    idx=PBFIndex(path,tmp_path/'index.sqlite',coverage);assert idx.covers((s,w,n,e))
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
        def tile(self,bbox,**kw):return []
    provider=TileProvider(TileDisk(tmp_path),Fallback(),idx)
    assert provider.get(key).source=='overpass'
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
        def tile(self,bbox,**kwargs):return []
    p=Pending();provider=TileProvider(TileDisk(tmp_path),Fallback(),p)
    assert provider.get(point_tile(xy(0))).source=='overpass'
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
    with pytest.raises(FetchDeferred,match='overpass_cooldown'):OverpassPool([url],budget).tile((0,0,1,1))


def test_pbf_cancel_and_connection_lifecycle(tmp_path,monkeypatch):
    from custom_components.meetup import pbf
    import sqlite3
    path=tmp_path/'sample.pbf';path.write_bytes(blob(b'OSMHeader',field(4,b'OsmSchema-V0.6')))
    area=tmp_path/'area.poly';area.write_text('area\n1\n0 0\n1 0\n1 1\n0 1\nEND\nEND\n')
    idx=PBFIndex(path,tmp_path/'index.sqlite',area)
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
    assert TileProvider(disk,pbf=Pending()).get(key,cache_only=True) is None
