"""No real network: exercise bounded concurrency and shared wire-byte budgets."""
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO
from threading import Barrier,Lock
from urllib.error import HTTPError
import gzip,json,time
import pytest
from custom_components.meetup import overpass
from custom_components.meetup.tiles import TileDisk,TileProvider

URLS=('https://first.example/api','https://second.example/api')


class Response(BytesIO):
    def __init__(self,body,encoding=''):
        super().__init__(body)
        self.headers={'Content-Encoding':encoding}


def test_parallel_tiles_distinct_hosts_shared_budget(tmp_path,monkeypatch):
    barrier=Barrier(2);lock=Lock();seen=[];active=set()
    payload=gzip.compress(json.dumps({'elements':[]}).encode())
    def open_(req,**kwargs):
        with lock:
            assert req.full_url not in active
            active.add(req.full_url);seen.append(req.full_url)
        try:
            barrier.wait(timeout=3)
            rows=json.loads(budget.path.read_text())
            assert len(rows)==2 and sum(x[1] for x in rows)<=budget.bytes_limit
            assert req.get_header('Accept-encoding')=='gzip'
            return Response(payload,'gzip')
        finally:
            with lock:active.remove(req.full_url)
    monkeypatch.setattr(overpass,'urlopen',open_)
    budget=overpass.Budget(tmp_path/'budget.json',2,1024)
    provider=TileProvider(TileDisk(tmp_path),overpass.OverpassPool(URLS,budget))
    keys=((10000,16000),(10000,16001))
    rows=provider.get_many(keys)
    assert [r[0] for r in rows]==list(keys)
    assert all(record is not None and not error for _,record,error in rows)
    assert sorted(seen)==sorted(URLS)
    assert sum(x[1] for x in json.loads(budget.path.read_text()))==2*len(payload)
    assert provider.get_many(keys)==rows and len(seen)==2


def test_parallel_reservations_release_even_on_cancellation(tmp_path,monkeypatch):
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json'))
    class Cancelled(RuntimeError):pass
    calls=0
    def cancel():
        nonlocal calls
        calls+=1
        if calls==2:raise Cancelled
    monkeypatch.setattr(overpass,'urlopen',lambda *a,**kw:Response(b'{"elements":[]}'))
    with pytest.raises(Cancelled):pool.tile((0,0,1,1),cancel=cancel)
    assert not pool.inflight


def test_gzip_decoded_limit_and_deadline(tmp_path,monkeypatch):
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json'))
    pool.max_response=256
    raw=gzip.compress(b' '*1024)
    seen=[]
    def open_(req,**kw):
        seen.append(req.full_url)
        return Response(raw,'gzip')
    monkeypatch.setattr(overpass,'urlopen',open_)
    with pytest.raises(overpass.FetchDeferred,match='response_limit'):pool.tile((0,0,1,1))
    with pytest.raises(overpass.FetchDeferred,match='map_time_limit'):pool.tile((0,0,1,1),deadline=time.monotonic()-1)
    assert len(seen)==1 and not pool.inflight and pool._state()=={}


def test_cooldown_does_not_block_healthy_host(tmp_path,monkeypatch):
    budget=overpass.Budget(tmp_path/'budget.json',5,1024)
    pool=overpass.OverpassPool(URLS,budget);seen=[]
    def open_(req,**kw):
        seen.append(req.full_url)
        if req.full_url==URLS[0]:raise HTTPError(req.full_url,429,'busy',{'Retry-After':'120'},BytesIO())
        return Response(b'{"elements":[]}')
    monkeypatch.setattr(overpass,'urlopen',open_)
    assert pool.tile((0,0,1,1))==[]
    assert pool.tile((1,1,2,2))==[]
    assert seen==[URLS[0],URLS[1],URLS[1]]
    assert not pool.inflight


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
        future=executor.submit(a.tile,(0,0,1,1))
        assert started.wait(3)
        try:
            with pytest.raises(overpass.FetchDeferred,match='overpass_busy'):b.tile((1,1,2,2))
        finally:release.set()
        assert future.result()==[]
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
    keys=((10000,16000),(10000,16001),(10000,16002))
    assert pool.parallelism==1
    assert all(record is not None and error is None for _,record,error in provider.get_many(keys))
    assert seen==[URLS[1]]*3


def test_peer_failure_does_not_drop_queued_tiles(tmp_path,monkeypatch):
    from threading import Event
    entered=Barrier(2);failed=Event();lock=Lock();seen=[]
    pool=overpass.OverpassPool(URLS,overpass.Budget(tmp_path/'budget.json',8,4096))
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
    keys=((10000,16000),(10000,16001),(10000,16002),(10000,16003))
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
    assert pool.tile((0,0,1,1))==[]
    rows=json.loads(budget.path.read_text())
    assert len(rows)==2 and rows[0][1]==1024+65536 and rows[1][1]==len(payload)
    assert not pool.inflight
