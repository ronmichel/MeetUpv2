"""TomTom HTTP client: pinned RAM tiles, no credential-bearing diagnostics."""
from dataclasses import dataclass
from threading import RLock,Lock
from weakref import WeakValueDictionary
from hashlib import sha256
from pathlib import Path
from urllib.request import Request,build_opener,HTTPRedirectHandler
from urllib.parse import urlencode
from urllib.error import HTTPError
from time import monotonic,time
import re
from . import mvt,png
from ..overpass import FetchDeferred,Budget,retry_after

ATTRIBUTES='tags(road_category,road_subcategory,relative_speed,absolute_speed,road_closure,part_of_two_way_road,left_hand_traffic,openlr)'


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self,*args,**kwargs):return None


@dataclass(frozen=True,slots=True)
class Tile:
    payload:object
    expires:float
    created:float


class Run:
    def __init__(self,client):
        self.started=monotonic()
        self.snapshot={k:v for k,v in client.cache.items() if client.valid(k,v,self.started)}
        self.requests=0
    def get(self,kind,key):
        t=self.snapshot.get((kind,key));return t.payload if t is not None else None


class Account:
    """Shared RAM, authentication, and serialized acquisitions per API key."""
    def __init__(self,budgets,limits):
        self.budgets=budgets;self.limits=limits;self.cache={};self.lock=RLock();self.fetch_lock=Lock()
        self.disabled=False;self.backoff=0.;self.opener=build_opener(_NoRedirect())


class TrafficClient:
    _accounts=WeakValueDictionary();_lock=RLock()
    @classmethod
    def shared(cls,key,root,*,vector_limit=190000,raster_limit=190000,reset_day=1,**kwargs):
        account_id=sha256(key.encode()).hexdigest()
        directory=Path(root)/'traffic-budgets';identity=(str(directory.resolve()),account_id)
        limits=(vector_limit,raster_limit,reset_day)
        with cls._lock:
            account=cls._accounts.get(identity)
            if account is None:
                budgets={k:Budget(directory/f'{account_id}-{k}.json',limit,2**63-1,reset_day=reset_day) for k,limit in zip(('vector','raster'),limits)}
                account=Account(budgets,limits);cls._accounts[identity]=account
            elif account.limits!=limits:raise ValueError('same TomTom key requires identical monthly budget settings')
            return cls(key,account,**kwargs)
    def __init__(self,key,account,*,cache_limit=512,strategy='vector',zoom=13,ttl=300):
        self.key=key;self.account=account;self.strategy=strategy;self.zoom=int(zoom);self.ttl=int(ttl)
        self.cache_limit=cache_limit;self.cache=account.cache;self.lock=account.lock
    def valid(self,key,tile,now):
        return tile.expires>now and tile.created+self.ttl>now and (self.strategy not in ('vector','raster') or key[0]==self.strategy)
    def begin(self):
        with self.lock:return Run(self)
    def fetch(self,run,kind,tile,*,timeout=8.,cache_only=False):
        if (kind,tile) in run.snapshot:return run.get(kind,tile)
        if self.strategy in ('vector','raster') and kind!=self.strategy:raise FetchDeferred('traffic_strategy')
        start=monotonic()
        if cache_only:raise FetchDeferred('cache_only')
        if not self.account.fetch_lock.acquire(timeout=max(0.,timeout)):raise FetchDeferred('time_limit')
        try:
            remaining=timeout-(monotonic()-start)
            if remaining<=0:raise FetchDeferred('time_limit')
            return self._fetch(run,kind,tile,remaining)
        finally:self.account.fetch_lock.release()
    def _fetch(self,run,kind,tile,timeout):
        account=self.account
        with self.lock:
            entry=self.cache.get((kind,tile))
            if entry is not None and entry.created>=run.started and self.valid((kind,tile),entry,monotonic()):
                run.snapshot[kind,tile]=entry;return entry.payload
            if not self.key:raise FetchDeferred('no_api_key')
            if account.disabled:raise FetchDeferred('auth_disabled')
            if monotonic()<account.backoff:raise FetchDeferred('backoff')
            budget=account.budgets[kind];token=budget.reserve(8*1024*1024);run.requests+=1
        count=token[1]
        try:
            z,x,y=tile;params={'apiVersion':'2'}
            if kind=='vector':params['attributes']=ATTRIBUTES
            elif kind=='raster':params.update(style='light',tileSize='512')
            else:raise ValueError('invalid traffic format')
            url=f'https://api.tomtom.com/maps/orbis/traffic/flow/{kind}/tile/{z}/{x}/{y}?'+urlencode(params)
            req=Request(url,headers={'TomTom-Api-Key':self.key,'User-Agent':'MeetUpv2/0.1'})
            with account.opener.open(req,timeout=timeout) as response:
                raw=response.read(token[1]+1);count=len(raw);control=response.headers.get('Cache-Control','').lower();age=response.headers.get('Age','0')
            if count>token[1]:raise FetchDeferred('download_budget')
            if 'no-store' in control or 'no-cache' in control:raise FetchDeferred('cache_not_permitted')
            match=re.search(r'(?:^|[, ])max-age=(\d+)',control);ttl=min(300,int(match[1])) if match else 300
            ttl-=int(age) if age.isdigit() else 0
            if ttl<=0:raise FetchDeferred('cache_not_permitted')
            payload=mvt.decode(raw,tile) if kind=='vector' else png.decode(raw)
            created=monotonic();entry=Tile(payload,created+ttl,created)
            with self.lock:
                run.snapshot[kind,tile]=entry;self.cache[kind,tile]=entry
                while len(self.cache)>self.cache_limit:self.cache.pop(min(self.cache,key=lambda k:self.cache[k].expires))
            return payload
        except HTTPError as exc:
            with self.lock:
                if exc.code in (401,403):account.disabled=True
                account.backoff=monotonic()+retry_after(exc.headers.get('Retry-After'),300 if exc.code==429 else 60)
            raise FetchDeferred('http_'+str(exc.code)) from None
        except FetchDeferred:raise
        except (ValueError,TypeError,IndexError):raise FetchDeferred('invalid_traffic_payload') from None
        except OSError:raise FetchDeferred('fetch_error') from None
        finally:budget.settle(token,count)
