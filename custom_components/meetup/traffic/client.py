"""TomTom HTTP client: pinned RAM tiles, no credential-bearing diagnostics."""
from dataclasses import dataclass
from collections import OrderedDict
from types import MappingProxyType
from threading import RLock,Lock
from weakref import WeakValueDictionary
from hashlib import sha256
from pathlib import Path
from urllib.request import Request,build_opener,HTTPRedirectHandler
from urllib.parse import urlencode
from urllib.error import HTTPError
from time import monotonic,time
from datetime import datetime,timezone,date,timedelta
import re,json
from . import mvt,png
from ..overpass import FetchDeferred,retry_after
from ..flightlog import active,record,traced,error_code
from ..tiles import atomic_write,canonical

ATTRIBUTES='tags(road_category,road_subcategory,relative_speed,absolute_speed,road_closure)'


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
        history=client.account.road_history
        for k,(_,expires) in tuple(history.items()):
            if expires<=self.started:del history[k]
        self.history=MappingProxyType({k:pieces for k,(pieces,_) in history.items()})
        self._account=client.account;self.requests=0
        if active():record('traffic_cache_start',pinned=len(self.snapshot),expired=len(client.cache)-len(self.snapshot))
    def get(self,kind,key):
        t=self.snapshot.get((kind,key));return t.payload if t is not None else None

    def remember_road(self,key,pieces,tiles):
        # Only actual vector measurements, never carried data or repeated
        # matching, can extend the five-minute lifetime.
        account=self._account
        if not pieces and key not in account.road_history:return
        with account.lock:
            entries=[(k,self.snapshot['vector',k]) for k in tiles if ('vector',k) in self.snapshot]
            if not entries or any(account.cache.get(('vector',k)) is not tile for k,tile in entries):return
            expires=min(tile.created for _,tile in entries)+300.
            old=account.road_history.get(key)
            if old is not None and old[1]>expires:return
            account.road_history.pop(key,None)
            if pieces and expires>monotonic():
                account.road_history[key]=(pieces,expires)
                while len(account.road_history)>4096:account.road_history.popitem(last=False)


class Account:
    """Shared RAM, authentication and bounded daily quota buckets per key."""
    def __init__(self,ledger,limits):
        self.ledger=ledger;self.limits=limits;self.clients=WeakValueDictionary();self.cache={};self.road_history=OrderedDict();self.lock=RLock();self.fetch_lock=Lock()
        self.disabled=False;self.backoff=0.;self.opener=build_opener(_NoRedirect())
    def reserve(self,kind):
        # Called under the account lock before each HTTP attempt. One row
        # per UTC day (not per request); changing billing day retains usage.
        try:rows=json.loads(self.ledger.read_text())
        except FileNotFoundError:rows={}
        except (OSError,ValueError):raise FetchDeferred('budget_ledger_error') from None
        try:
            if not isinstance(rows,dict) or any(not isinstance(v,list) or len(v)!=2 or any(type(n) is not int or n<0 for n in v) for v in rows.values()):raise ValueError
            today=datetime.fromtimestamp(time(),timezone.utc).date();day=self.limits[2]
            cutoff=today.replace(day=day)
            if today<cutoff:cutoff=(today.replace(day=1)-timedelta(days=1)).replace(day=day)
            rows={k:v for k,v in rows.items() if date.fromisoformat(k)>=today-timedelta(days=62)}
        except (ValueError,TypeError):raise FetchDeferred('budget_ledger_error') from None
        i=('vector','raster').index(kind)
        if sum(v[i] for k,v in rows.items() if date.fromisoformat(k)>=cutoff)>=self.limits[i]:raise FetchDeferred('request_budget')
        rows.setdefault(today.isoformat(),[0,0])[i]+=1
        try:atomic_write(self.ledger,canonical(rows))
        except OSError:raise FetchDeferred('budget_ledger_error') from None


class TrafficClient:
    _accounts=WeakValueDictionary();_lock=RLock()
    @classmethod
    def shared(cls,key,root,*,vector_limit=190000,raster_limit=190000,reset_day=1,entry_id=None,cancel=None,**kwargs):
        account_id=sha256(key.encode()).hexdigest()
        directory=Path(root)/'traffic-budgets';identity=(str(directory.resolve()),account_id)
        limits=(vector_limit,raster_limit,reset_day)
        if not 1<=reset_day<=28 or min(vector_limit,raster_limit)<0:raise ValueError('invalid traffic budget')
        registration=entry_id if entry_id is not None else object()
        with cls._lock:
            account=cls._accounts.get(identity)
            if account is None:
                account=Account(directory/f'{account_id}.json',limits);cls._accounts[identity]=account
            with account.lock:
                if cancel:cancel()
                if account.limits!=limits and any(k!=registration for k in account.clients):raise ValueError('same TomTom key requires identical monthly budget settings')
                old=account.clients.get(registration)
                if old is not None:old._closed=True
                account.limits=limits
                client=cls(key,account,**kwargs);client._registration=registration;account.clients[registration]=client
                return client
    def __init__(self,key,account,*,cache_limit=512,strategy='vector',zoom=13,ttl=300,geometry_cache_mib=16):
        self.key=key;self.account=account;self.strategy=strategy;self.zoom=int(zoom);self.ttl=int(ttl);self.geometry_cache_mib=geometry_cache_mib
        self.cache_limit=cache_limit;self.cache=account.cache;self.lock=account.lock;self._closed=False;self._registration=None
    def close(self):
        with self._lock,self.lock:
            self._closed=True
            if self.account.clients.get(self._registration) is self:self.account.clients.pop(self._registration,None)
    def valid(self,key,tile,now):
        return tile.expires>now and tile.created+self.ttl>now and (self.strategy not in ('vector','raster') or key[0]==self.strategy)
    def begin(self):
        with self.lock:return Run(self)
    def clear_cache(self):
        with self.lock:self.cache.clear();self.account.road_history.clear()
    @traced('traffic_fetch')
    def fetch(self,run,kind,tile,*,timeout=8.,cache_only=False):
        record('traffic_fetch_start',kind_name=kind,tile=tile,cache_only=cache_only)
        if self._closed:raise FetchDeferred('client_closed')
        if (kind,tile) in run.snapshot:
            record('traffic_cache_hit',kind_name=kind,tile=tile,cache='snapshot');return run.get(kind,tile)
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
            if self._closed:raise FetchDeferred('client_closed')
            entry=self.cache.get((kind,tile))
            if entry is not None and entry.created>=run.started and self.valid((kind,tile),entry,monotonic()):
                record('traffic_cache_hit',kind_name=kind,tile=tile,cache='shared');run.snapshot[kind,tile]=entry;return entry.payload
            if not self.key:raise FetchDeferred('no_api_key')
            if account.disabled:raise FetchDeferred('auth_disabled')
            if monotonic()<account.backoff:raise FetchDeferred('backoff')
            account.reserve(kind);run.requests+=1
        limit=8*1024*1024;started=monotonic();raw=None;ttl=None;status=None;outcome='cancelled'
        try:
            z,x,y=tile;params={'apiVersion':'2'}
            if kind=='vector':params['attributes']=ATTRIBUTES
            elif kind=='raster':params.update(style='light',tileSize='512')
            else:raise ValueError('invalid traffic format')
            url=f'https://api.tomtom.com/maps/orbis/traffic/flow/{kind}/tile/{z}/{x}/{y}?'+urlencode(params)
            req=Request(url,headers={'TomTom-Api-Key':self.key,'User-Agent':'MeetUpv2/0.1'})
            with account.opener.open(req,timeout=timeout) as response:
                status=getattr(response,'status',200);raw=response.read(limit+1);control=response.headers.get('Cache-Control','').lower();age=response.headers.get('Age','0')
            if len(raw)>limit:raise FetchDeferred('download_budget')
            if 'no-store' in control or 'no-cache' in control:raise FetchDeferred('cache_not_permitted')
            match=re.search(r'(?:^|[, ])max-age=(\d+)',control);ttl=min(300,int(match[1])) if match else 300
            ttl-=int(age) if age.isdigit() else 0
            if ttl<=0:raise FetchDeferred('cache_not_permitted')
            payload=mvt.decode(raw,tile) if kind=='vector' else png.decode(raw)
            created=monotonic();entry=Tile(payload,created+ttl,created)
            with self.lock:
                run.snapshot[kind,tile]=entry;self.cache[kind,tile]=entry
                while len(self.cache)>self.cache_limit:self.cache.pop(min(self.cache,key=lambda k:self.cache[k].expires))
            outcome='ok';return payload
        except HTTPError as exc:
            status=exc.code;outcome='http_'+str(exc.code)
            with self.lock:
                if exc.code in (401,403):account.disabled=True
                account.backoff=monotonic()+retry_after((exc.headers or {}).get('Retry-After'),300 if exc.code==429 else 60)
            exc.close();raise FetchDeferred('http_'+str(exc.code)) from None
        except FetchDeferred as exc:outcome=error_code(exc);raise
        except (ValueError,TypeError,IndexError):outcome='invalid_traffic_payload';raise FetchDeferred('invalid_traffic_payload') from None
        except OSError:outcome='fetch_error';raise FetchDeferred('fetch_error') from None
        finally:record('traffic_request',kind_name=kind,tile=tile,status=status,bytes=len(raw) if raw is not None else 0,ttl=ttl,outcome=outcome,duration_seconds=monotonic()-started)
