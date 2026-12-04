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
    cluster_bbox, corridor, neighbors, point_tile, tile_bbox, tile_clusters,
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
