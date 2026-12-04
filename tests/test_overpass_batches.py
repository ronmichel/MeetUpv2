"""Offline regression tests for actual multi-tile Overpass requests."""
from collections import deque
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
    assert list(tile_clusters(keys)) == [keys]
    assert set(k for group in tile_clusters(keys+((Y, X+30),)) for k in group) == set(keys+((Y, X+30),))
    points = ((47.97, 11.35), (48.15, 11.58))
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
    def request(req,**kw):
        with lock:calls.append(req.full_url)
        barrier.wait(timeout=3)
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',request)
    provider=TileProvider(TileDisk(tmp_path),overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json')))
    keys=KEYS+((Y,X+20),(Y,X+21))
    assert all(record is not None and error is None for _,record,error in provider.get_many(keys))
    assert sorted(calls)==sorted(URLS)


def test_budget_growth_does_not_consume_request(tmp_path):
    budget=overpass.Budget(tmp_path/'budget.json',2,100)
    first=budget.reserve(40);second=budget.reserve(40)
    first=budget.reserve(40,token=first)
    assert first[1]==60
    with pytest.raises(overpass.FetchDeferred,match='download_budget'):
        budget.reserve(1,token=second)
    budget.settle(first,20)
    second=budget.reserve(30,token=second)
    budget.settle(second,55)
    assert sum(r[1] for r in json.loads(budget.path.read_text()))==75
    with pytest.raises(overpass.FetchDeferred,match='request_budget'):
        budget.reserve(1)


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
    assert '[motorroad=yes]' in query and 'node[barrier]' in query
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
    assert list(tile_clusters(keys))==[keys]


def test_bounded_gzip_decoded_size(tmp_path,monkeypatch):
    payload=gzip.compress(b' '*1024)
    monkeypatch.setattr(overpass,'urlopen',lambda *a,**kw:Response(payload,'gzip'))
    pool=overpass.OverpassPool(URLS[:1],overpass.Budget(tmp_path/'budget.json'))
    pool.max_response=256
    with pytest.raises(overpass.FetchDeferred,match='response_limit'):
        pool.tile((0,0,1,1))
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


def test_http_read_can_grow_beyond_initial_reservation(tmp_path,monkeypatch):
    payload=b'{"elements":[]}'+b' '*(4*1024*1024)
    monkeypatch.setattr(overpass,'urlopen',lambda *a,**kw:Response(payload))
    budget=overpass.Budget(tmp_path/'budget.json',1,20*1024*1024)
    pool=overpass.OverpassPool(URLS[:1],budget)
    assert pool.tile((0,0,1,1))==[]
    rows=json.loads(budget.path.read_text())
    assert len(rows)==1 and rows[0][1]==len(payload)
