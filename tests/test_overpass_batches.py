"""Offline regression tests for actual multi-tile Overpass requests."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO
from threading import Barrier, Lock
from urllib.error import HTTPError
import gzip
import json

import pytest

from custom_components.meetup import overpass
from custom_components.meetup.tile_grid import (
    corridor, neighbors, point_tile, tile_bbox, tile_clusters,
)
from custom_components.meetup.tiles import TileDisk, TileProvider, TileRecord

KEY = point_tile((48.0, 11.4))
Y, X = KEY
KEYS = (KEY, (Y, X+1))
URLS = ('https://first.example/api', 'https://second.example/api')


class Response(BytesIO):
    def __init__(self, data, encoding=''):
        super().__init__(data)
        self.headers = {'Content-Encoding': encoding}


def test_rectangle_and_connected_corridor():
    keys = tuple((Y+i, X+j) for i in range(3) for j in range(4))
    groups=list(tile_clusters(keys))
    assert len(groups)==3 and all(len(g)==4 for g in groups)
    assert set(k for group in groups for k in group)==set(keys)
    assert set(k for group in tile_clusters(keys+((Y, X+30),)) for k in group) == set(keys+((Y, X+30),))
    points = ((47.97, 11.35), (48.15, 11.58))
    capped=set(corridor(points,limit=8))
    assert len(capped)<=8 and {point_tile(p) for p in points}<=capped
    cells = set(corridor(points))
    reached = {point_tile(points[0])}
    todo = deque(reached)
    while todo:
        for k in neighbors(todo.popleft()):
            if k in cells and k not in reached:
                reached.add(k)
                todo.append(k)
    assert reached == cells and point_tile(points[1]) in reached


def test_slice_crossing_way_and_external_restriction_members():
    s,w,n,e = tile_bbox(KEY)
    y = (s+n)/2
    def node(i, x, tags=None):
        return dict(type='node', id=i, lat=y, lon=x, **({'tags':tags} if tags else {}))
    def way(i, ns):
        return dict(type='way', id=i, nodes=ns, tags={'highway':'residential'})
    a = node(1,w-.001); b = node(2,e+.001,{'barrier':'gate'})
    c = node(3,e+.002); d = node(4,e+.003)
    fence = node(5,w+.001,{'barrier':'bollard'})
    other = node(6,e+.004,{'barrier':'bollard'})
    wa = way(10,[1,2]); wb = way(11,[2,3]); unrelated = way(12,[3,4])
    rel = dict(type='relation',id=20,tags={'type':'restriction','restriction':'no_left_turn'},
               members=[dict(type='way',ref=10,role='from'),dict(type='node',ref=2,role='via'),dict(type='way',ref=11,role='to')])
    data = [a,b,c,d,fence,other,wa,wb,unrelated,rel]
    sliced = overpass.slice_tiles(data,KEYS)
    assert set((i['type'],i['id']) for i in sliced[KEY]) == {
        ('node',1),('node',2),('node',3),('node',5),('way',10),('way',11),('relation',20)}
    assert set((i['type'],i['id']) for i in sliced[KEYS[1]]) == {
        ('node',1),('node',2),('node',3),('node',4),('node',6),('way',10),('way',11),('way',12),('relation',20)}
    with pytest.raises(overpass.FetchDeferred,match='incomplete_overpass_response'):
        overpass.slice_tiles([i for i in data if i is not c],KEYS)
    assert TileRecord(KEY,tuple(data),0,'overpass').fingerprint == TileRecord(KEY,tuple(reversed(data)),1,'overpass').fingerprint


def test_gzip_multi_tile_fetch_and_pbf_fallback(tmp_path,monkeypatch):
    payload = gzip.compress(b'{"elements":[]}')
    calls = []
    def request(req,**kw):
        calls.append(req.full_url)
        assert req.get_header('Accept-encoding') == 'gzip'
        return Response(payload,'gzip')
    monkeypatch.setattr(overpass,'urlopen',request)
    class OutsidePBF:
        def covers(self,bbox):return False
        def ready(self):return False
    budget = overpass.Budget(tmp_path/'budget.json',5,1024)
    provider = TileProvider(TileDisk(tmp_path),overpass.OverpassPool(URLS,budget),OutsidePBF())
    rows = provider.get_many(KEYS)
    assert len(calls)==1 and all(record is not None and error is None for _,record,error in rows)
    assert all(provider.disk.read(k) is not None for k in KEYS)
    assert sum(r[1] for r in json.loads(budget.path.read_text()))==len(payload)
    assert provider.get_many(KEYS)==rows and len(calls)==1


def test_504_split_and_persist(tmp_path,monkeypatch):
    calls=[]
    def request(req,**kw):
        calls.append(req.full_url)
        if len(calls)==1:raise HTTPError(req.full_url,504,'timeout',{},BytesIO())
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',request)
    provider=TileProvider(TileDisk(tmp_path),overpass.OverpassPool(URLS[:1],overpass.Budget(tmp_path/'budget.json')))
    assert all(record is not None and error is None for _,record,error in provider.get_many(KEYS))
    assert len(calls)==3 and all(provider.disk.read(k) for k in KEYS)


def test_two_rectangles_use_distinct_hosts(tmp_path,monkeypatch):
    barrier=Barrier(2);lock=Lock();calls=[]
    budget=overpass.Budget(tmp_path/'budget.json',2,25*1024*1024)
    payload=gzip.compress(b'{"elements":[]}')
    def request(req,**kw):
        with lock:calls.append(req.full_url)
        barrier.wait(timeout=3)
        rows=json.loads(budget.path.read_text())
        assert len(rows)==2 and sum(r[1] for r in rows)<=budget.bytes_limit
        return Response(payload,'gzip')
    monkeypatch.setattr(overpass,'urlopen',request)
    provider=TileProvider(TileDisk(tmp_path),overpass.OverpassPool(URLS,budget))
    keys=KEYS+((Y,X+20),(Y,X+21))
    assert all(record is not None and error is None for _,record,error in provider.get_many(keys))
    assert sorted(calls)==sorted(URLS)
    assert sum(r[1] for r in json.loads(budget.path.read_text()))==2*len(payload)


def test_budget_reservation_releases_unused_bytes(tmp_path):
    budget=overpass.Budget(tmp_path/'budget.json',2,100)
    first=budget.reserve(60);second=budget.reserve(60)
    assert first[1]==60 and second[1]==40
    with pytest.raises(overpass.FetchDeferred,match='request_budget'):budget.reserve(1)
    budget.settle(first,20);budget.settle(second,35)
    assert sum(r[1] for r in json.loads(budget.path.read_text()))==55
    with pytest.raises(overpass.FetchDeferred,match='request_budget'):budget.reserve(1)


def test_query_filters_and_obstacle_exception(tmp_path,monkeypatch):
    from urllib.parse import parse_qs
    from custom_components.meetup.csr_graph import ROADS,FOOT,BARRIERS
    seen=[]
    def request(req,**kw):
        seen.append(parse_qs(req.data.decode())['data'][0])
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',request)
    pool=overpass.OverpassPool(URLS[:1],overpass.Budget(tmp_path/'budget.json'))
    pool.fetch_batch(KEYS)
    query=seen[0]
    assert 'rel(bw.hw)' in query and 'out body qt' in query
    assert 'way[highway](' in query and 'way[barrier](' in query and 'node[barrier]' in query
    assert 'way[highway~' not in query and 'node.n[~' not in query
    from custom_components.meetup.csr_graph import _NODE_TAGS
    assert all(f'node.n["{k}"];' in query for k in _NODE_TAGS)
    assert all(overpass.selected_way({'highway':k}) for k in set(ROADS)|FOOT)
    assert all(overpass.selected_way({'barrier':k}) for k in BARRIERS)
    assert overpass.selected_way({'highway':'construction','motorroad':'yes'})
    assert not overpass.selected_way({'highway':'construction'})
    assert not overpass.selected_way({'barrier':'bollard'})


def test_corridor_wrap_and_ranked_center_rectangle():
    points=((48.,179.97),(48.,-179.97))
    cells=set(corridor(points))
    reached={point_tile(points[0])};todo=deque(reached)
    while todo:
        for k in neighbors(todo.popleft()):
            if k in cells and k not in reached:
                reached.add(k);todo.append(k)
    assert reached==cells and point_tile(points[1]) in reached
    keys=((Y,X),(Y,X-2),(Y,X-1),(Y,X+1),(Y,X+2))
    groups=list(tile_clusters(keys))
    assert len(groups)==2 and groups[0][0]==keys[0] and set().union(*map(set,groups))==set(keys)


def test_bounded_gzip_decoded_size(tmp_path,monkeypatch):
    payload=gzip.compress(b' '*1024)
    monkeypatch.setattr(overpass,'urlopen',lambda *a,**kw:Response(payload,'gzip'))
    pool=overpass.OverpassPool(URLS[:1],overpass.Budget(tmp_path/'budget.json'))
    pool.max_response=256
    with pytest.raises(overpass.FetchDeferred,match='response_limit'):
        pool.fetch_batch((KEY,))
    assert not pool.inflight and pool._state()=={}


def test_completed_batch_survives_superseded_second_batch(tmp_path,monkeypatch):
    class Superseded(RuntimeError):pass
    calls=[]
    def request(req,**kw):
        calls.append(req.full_url)
        return Response(b'{"elements":[]}')
    def cancel():
        if len(calls)==2:raise Superseded()
    monkeypatch.setattr(overpass,'urlopen',request)
    pool=overpass.OverpassPool(URLS[:1],overpass.Budget(tmp_path/'budget.json'))
    provider=TileProvider(TileDisk(tmp_path),pool)
    distant=((Y,X+20),(Y,X+21))
    with pytest.raises(Superseded):
        provider.get_many(KEYS+distant,cancel=cancel)
    assert all(provider.disk.read(k) is not None for k in KEYS)
    assert all(provider.disk.read(k) is None for k in distant)
    assert not pool.inflight


def test_http_read_supports_large_response_with_one_reservation(tmp_path,monkeypatch):
    payload=b'{"elements":[]}'+b' '*(4*1024*1024)
    monkeypatch.setattr(overpass,'urlopen',lambda *a,**kw:Response(payload))
    budget=overpass.Budget(tmp_path/'budget.json',1,20*1024*1024)
    pool=overpass.OverpassPool(URLS[:1],budget)
    assert pool.fetch_batch((KEY,))=={KEY:()}
    rows=json.loads(budget.path.read_text())
    assert len(rows)==1 and rows[0][1]==len(payload)


def test_shared_pool_host_limit(tmp_path,monkeypatch):
    from threading import Event
    budget=overpass.Budget(tmp_path/'budget.json')
    a=overpass.OverpassPool(URLS[:1],budget)
    b=overpass.OverpassPool(URLS[:1],overpass.Budget(budget.path))
    started=Event();release=Event()
    def open_(req,**kw):
        started.set();assert release.wait(3)
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',open_)
    with ThreadPoolExecutor(max_workers=1) as executor:
        future=executor.submit(a.fetch_batch,(KEY,))
        assert started.wait(3)
        try:
            with pytest.raises(overpass.FetchDeferred,match='overpass_busy'):b.fetch_batch((KEYS[1],))
        finally:release.set()
        assert future.result()=={KEY:()}
    assert not a.inflight


def test_single_healthy_host_loads_all_tiles(tmp_path,monkeypatch):
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json',5,1024))
    pool._mark(URLS[0],120)
    seen=[]
    def open_(req,**kw):
        seen.append(req.full_url)
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',open_)
    provider=TileProvider(TileDisk(tmp_path),pool)
    keys=tuple((Y,X+20*i) for i in range(3))
    assert pool.parallelism==1
    assert all(record is not None and error is None for _,record,error in provider.get_many(keys))
    assert seen==[URLS[1]]*3


def test_peer_failure_does_not_drop_queued_tiles(tmp_path,monkeypatch):
    from threading import Event
    entered=Barrier(2);failed=Event();lock=Lock();seen=[]
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json',8,25*1024*1024))
    original=pool._mark
    def mark(endpoint,delay=None):
        original(endpoint,delay)
        if endpoint==URLS[0] and delay is not None:failed.set()
    monkeypatch.setattr(pool,'_mark',mark)
    def open_(req,**kw):
        with lock:
            seen.append(req.full_url);first=len(seen)<=2
        if first:entered.wait(timeout=3)
        if req.full_url==URLS[0]:raise HTTPError(req.full_url,429,'busy',{'Retry-After':'120'},BytesIO())
        if first:assert failed.wait(3)
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',open_)
    provider=TileProvider(TileDisk(tmp_path),pool)
    keys=tuple((Y,X+20*i) for i in range(4))
    assert all(record is not None and error is None for _,record,error in provider.get_many(keys))
    assert seen.count(URLS[0])==1 and seen.count(URLS[1])==4


def test_partial_timeout_charges_only_received_and_uncertain_block(tmp_path,monkeypatch):
    budget=overpass.Budget(tmp_path/'budget.json',5,1024*1024)
    pool=overpass.OverpassPool(URLS,budget)
    class Interrupted(Response):
        calls=0
        def read(self,size=-1):
            self.calls+=1
            if self.calls==1:return b'x'*1024
            raise TimeoutError('partial read')
    payload=b'{"elements":[]}'
    monkeypatch.setattr(overpass,'urlopen',lambda req,**kw:Interrupted(b'') if req.full_url==URLS[0] else Response(payload))
    assert pool.fetch_batch((KEY,))=={KEY:()}
    rows=json.loads(budget.path.read_text())
    assert len(rows)==2 and rows[0][1]==1024+65536 and rows[1][1]==len(payload)
    assert not pool.inflight


def test_cooldown_does_not_block_healthy_host(tmp_path,monkeypatch):
    budget=overpass.Budget(tmp_path/'budget.json',5,1024)
    pool=overpass.OverpassPool(URLS,budget);seen=[]
    def open_(req,**kw):
        seen.append(req.full_url)
        if req.full_url==URLS[0]:raise HTTPError(req.full_url,429,'busy',{'Retry-After':'120'},BytesIO())
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',open_)
    assert pool.fetch_batch((KEY,))=={KEY:()}
    assert pool.fetch_batch((KEYS[1],))=={KEYS[1]:()}
    assert seen==[URLS[0],URLS[1],URLS[1]]
    assert not pool.inflight


def test_diagonal_compact_rectangles_and_disk_only_bycatch(tmp_path,monkeypatch):
    from custom_components.meetup.tile_grid import rectangle
    keys=tuple((Y+i//2,X+(i+1)//2) for i in range(12))
    groups=list(tile_clusters(keys))
    assert len(groups)==4 and all(len(rectangle(g))<=4 for g in groups)
    cells=[set(rectangle(g)) for g in groups]
    assert sum(map(len,cells))==len(set.union(*cells))
    extras=set.union(*cells)-set(keys)
    assert extras
    disk=TileDisk(tmp_path)
    keep=sorted(extras)[:2]
    import time
    for k,source,version in zip(keep,('pbf','overpass'),('fixture','conflict-repair')):
        disk.write(TileRecord(k,(),time.time(),source,version))
    original={k:disk.path(k).read_bytes() for k in keep}
    calls=[];barrier=Barrier(2)
    def request(req,**kw):
        calls.append(req.full_url);barrier.wait(timeout=3)
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',request)
    provider=TileProvider(disk,overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json')))
    rows=provider.get_many(keys)
    assert tuple(k for k,_,_ in rows)==keys
    assert all(r is not None and error is None for _,r,error in rows)
    assert len(calls)==4
    assert all(disk.read(k) is not None for k in extras)
    assert all(disk.path(k).read_bytes()==v for k,v in original.items())
    assert all(r is not None for _,r,_ in provider.get_many(sorted(extras-set(keep))))
    assert len(calls)==4


@pytest.mark.parametrize('delta',[-1,0,1])
def test_uncompressed_unknown_length_exact_response_limit(tmp_path,monkeypatch,delta):
    limit=128
    payload=b'{"elements":[]}'+b' '*(limit+delta-len(b'{"elements":[]}'))
    monkeypatch.setattr(overpass,'urlopen',lambda *a,**kw:Response(payload))
    pool=overpass.OverpassPool(URLS[:1],overpass.Budget(tmp_path/'budget.json',5,1024))
    pool.max_response=limit
    if delta>0:
        with pytest.raises(overpass.FetchDeferred,match='response_limit'):pool.fetch_batch((KEY,))
    else:assert pool.fetch_batch((KEY,))=={KEY:()}
    assert json.loads(pool.budget.path.read_text())[0][1]==len(payload)


def test_504_healthy_mirror_avoids_repeated_timeout(tmp_path,monkeypatch):
    calls=[]
    def request(req,**kw):
        calls.append(req.full_url)
        if req.full_url==URLS[0]:raise HTTPError(req.full_url,504,'timeout',{},BytesIO())
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',request)
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json'))
    assert pool.fetch_batch(KEYS)=={k:() for k in KEYS}
    assert pool.fetch_batch(((Y,X+20),(Y,X+21)))=={(Y,X+20):(),(Y,X+21):()}
    assert calls==[URLS[0],URLS[1],URLS[1]]


def test_single_tile_504_cooldown(tmp_path,monkeypatch):
    def request(req,**kw):raise HTTPError(req.full_url,504,'timeout',{},BytesIO())
    monkeypatch.setattr(overpass,'urlopen',request)
    pool=overpass.OverpassPool(URLS[:1],overpass.Budget(tmp_path/'budget.json'))
    with pytest.raises(overpass.FetchDeferred,match='overpass_unavailable'):pool.fetch_batch((KEY,))
    with pytest.raises(overpass.FetchDeferred,match='overpass_cooldown'):pool.fetch_batch((KEY,))


def test_slicing_prefilter_keeps_dateline_and_skips_distant_segments(monkeypatch):
    from custom_components.meetup.tile_grid import N
    east=point_tile((0.01,179.99));west=(east[0],0)
    assert east[1]==N-1
    data=[dict(type='node',id=i,lat=.01,lon=x) for i,x in enumerate((179.98,-179.98,10.,11.),1)]
    data.extend([dict(type='way',id=10,nodes=[1,2],tags={'highway':'residential'}),
                 dict(type='way',id=11,nodes=[3,4],tags={'highway':'residential'})])
    calls=[];original=overpass.segment_hits_tile
    def hits(a,b,box):
        calls.append((a,b));return original(a,b,box)
    monkeypatch.setattr(overpass,'segment_hits_tile',hits)
    rows=overpass.slice_tiles(data,(east,west))
    assert all({e['id'] for e in row}=={1,2,10} for row in rows.values())
    assert not calls # inside endpoints are sufficient; distant segments are skipped


@pytest.mark.parametrize('failure',['504','remark','size'])
def test_recursive_split_to_single_with_mirror_failover(tmp_path,monkeypatch,failure):
    from urllib.parse import parse_qs
    from custom_components.meetup.tile_grid import cluster_bbox
    keys=tuple((Y,X+i) for i in range(4))
    boxes={','.join(f'{v:.10f}' for v in cluster_bbox((k,))):k for k in keys}
    calls=[]
    def request(req,**kw):
        query=parse_qs(req.data.decode())['data'][0]
        calls.append((req.full_url,query))
        if any(f'way[highway]({box})' in query for box in boxes):
            return Response(b'{"elements":[]}')
        if failure in ('502','504'):raise HTTPError(req.full_url,int(failure),'gateway',{},BytesIO())
        if failure=='timeout':raise TimeoutError('secret query')
        if failure=='remark':return Response(b'{"elements":[],"remark":"runtime error: Query timed out"}')
        if failure=='size':return Response(gzip.compress(b' '*2048),'gzip')
        return Response(b'<html>secret query</html>')
    monkeypatch.setattr(overpass,'urlopen',request)
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json'))
    pool.max_response=1024
    provider=TileProvider(TileDisk(tmp_path),pool)
    rows=provider.get_many(keys)
    assert all(r is not None and error is None for _,r,error in rows)
    assert len(calls)==(7 if failure=='size' else 10)
    assert calls[0][0]==URLS[0] and calls[1][0]==(URLS[0] if failure=='size' else URLS[1])
    assert pool._state()=={} and all(provider.disk.read(k) is not None for k in keys)
    assert not pool.inflight


def test_zero_byte_failures_release_request_reservation(tmp_path):
    budget=overpass.Budget(tmp_path/'budget.json',1,100)
    for _ in range(3):budget.settle(budget.reserve(10),0)
    assert json.loads(budget.path.read_text())==[]
    budget.settle(budget.reserve(10),5)
    with pytest.raises(overpass.FetchDeferred,match='request_budget'):budget.reserve(1)


def test_backoff_cap_and_retry_after(tmp_path,monkeypatch):
    monkeypatch.setattr(overpass.time,'time',lambda:100000.)
    pool=overpass.OverpassPool(URLS[:1],overpass.Budget(tmp_path/'budget.json'))
    for _ in range(10):pool._mark(URLS[0],30)
    assert next(iter(pool._state().values()))[0]==100300.
    pool._mark(URLS[0],600)
    assert next(iter(pool._state().values()))[0]==100600.


def test_batch_uses_remaining_deadline_without_premature_split(tmp_path,monkeypatch):
    clock=[100.]
    monkeypatch.setattr(overpass.time,'monotonic',lambda:clock[0])
    calls=[]
    def request(req,timeout):
        calls.append((req.full_url,timeout))
        if len(calls)==1:
            clock[0]+=22
            raise TimeoutError('simulated slow mirror')
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',request)
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json'))
    assert pool.fetch_batch(KEYS,deadline=145.)=={k:() for k in KEYS}
    assert calls==[(URLS[0],22),(URLS[1],22)]
    clock[0]=126.
    assert pool.fetch_batch(KEYS,deadline=145.)=={k:() for k in KEYS}
    assert calls[-1]==(URLS[1],19)
    clock[0]=143.
    with pytest.raises(overpass.FetchDeferred,match='map_time_limit'):
        pool.fetch_batch(KEYS,deadline=145.)
    assert len(calls)==3


@pytest.mark.parametrize('bad',[b'{"elements":[{"type":"way","id":10,"nodes":[1,2],"tags":{"highway":"residential"}}]}',
                               b'{"elements":[{"type":"node","id":1,"lat":48,"lon":11},{"type":"node","id":1,"lat":49,"lon":11}]}',
                               b'{"elements":[{"type":"way","id":10,"tags":{"highway":"residential"}}]}',
                               b'{"elements":[{"type":"relation","id":20,"tags":{"type":"restriction"}}]}'])
def test_invalid_closure_marks_mirrors_without_splitting(tmp_path,monkeypatch,bad):
    from urllib.parse import parse_qs
    from custom_components.meetup.tile_grid import cluster_bbox
    box=','.join(f'{v:.10f}' for v in cluster_bbox(KEYS));calls=[]
    def request(req,**kw):
        query=parse_qs(req.data.decode())['data'][0];calls.append(req.full_url)
        return Response(bad if f'way[highway]({box})' in query else b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',request)
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json'))
    provider=TileProvider(TileDisk(tmp_path),pool)
    assert all(r is None and error=='overpass_unavailable' for _,r,error in provider.get_many(KEYS))
    assert calls==list(URLS) and len(pool._state())==2


def test_incomplete_http_read_uses_other_mirror(tmp_path,monkeypatch):
    from http.client import IncompleteRead
    class Interrupted(Response):
        def read(self,size=-1):raise IncompleteRead(b'x',1)
    monkeypatch.setattr(overpass,'urlopen',lambda req,**kw:Interrupted(b'') if req.full_url==URLS[0] else Response(b'{"elements":[]}'))
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json'))
    assert pool.fetch_batch(KEYS)=={k:() for k in KEYS} and not pool.inflight


def test_sparse_split_rectangles_do_not_overlap(tmp_path,monkeypatch):
    from custom_components.meetup.tile_grid import rectangle
    keys=((Y,X+1),(Y,X),(Y+1,X+1))
    seen=[]
    class Remote:
        parallelism=1
        def fetch_batch(self,keys,**kw):
            seen.append(set(rectangle(keys)))
            if len(seen)==1:raise overpass.FetchDeferred('response_limit')
            return {k:() for k in keys}
    provider=TileProvider(TileDisk(tmp_path),Remote())
    assert all(r is not None for _,r,_ in provider.get_many(keys))
    assert len(seen)==3 and not seen[1]&seen[2]
    assert set(keys)<=seen[1]|seen[2]


def test_low_budget_caps_parallel_reservations(tmp_path,monkeypatch):
    barrier=Barrier(2)
    budget=overpass.Budget(tmp_path/'budget.json',3,100)
    pool=overpass.OverpassPool(URLS,budget)
    payload=b'{"elements":[]}'+b' '*25
    def request(req,**kw):
        barrier.wait(timeout=3)
        assert all(r[1]<=50 for r in json.loads(budget.path.read_text()))
        return Response(payload)
    monkeypatch.setattr(overpass,'urlopen',request)
    with ThreadPoolExecutor(max_workers=2) as executor:
        futures=[executor.submit(pool.fetch_batch,(key,)) for key in KEYS]
        assert [f.result() for f in futures]==[{k:()} for k in KEYS]
    assert sum(r[1] for r in json.loads(budget.path.read_text()))==2*len(payload)


@pytest.mark.parametrize('failure',['502','503','json','timeout','remark'])
def test_mirror_failure_does_not_split(tmp_path,monkeypatch,failure):
    calls=[]
    def request(req,**kw):
        calls.append(req.full_url)
        if failure in ('502','503'):raise HTTPError(req.full_url,int(failure),'private',{},BytesIO())
        if failure=='timeout':raise TimeoutError('secret')
        response=Response(b'<html>secret</html>' if failure=='json' else b'{"remark":"unknown error","elements":[]}')
        response.headers['Content-Type']='text/html; private=secret'
        return response
    monkeypatch.setattr(overpass,'urlopen',request)
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json'))
    rows=TileProvider(TileDisk(tmp_path),pool).get_many(KEYS)
    assert all(r is None and err=='overpass_unavailable' for _,r,err in rows)
    assert calls==list(URLS) and len(pool._state())==2
    attempts=pool.recent_attempts()
    assert len(attempts)==2 and all(r['tiles']==2 for r in attempts)
    assert 'secret' not in json.dumps(attempts) and 'example' not in json.dumps(attempts)
    if failure=='json':assert all(r['outcome']=='JSONDecodeError' and r['content_type']=='text/html' for r in attempts)


def test_cleanup_remote_batch_prunes_once(tmp_path,monkeypatch):
    class Pool:
        def fetch_batch(self,keys,**kwargs):return {k:() for k in keys}
    disk=TileDisk(tmp_path);calls=[]
    original=disk.prune
    def counted(*args,**kwargs):
        calls.append(1)
        return original(*args,**kwargs)
    monkeypatch.setattr(disk,'prune',counted)
    records=TileProvider(disk,Pool())._remote(KEYS)
    assert len(records)==len(KEYS) and len(calls)==1
    assert all(disk.read(k) is not None for k in KEYS)
