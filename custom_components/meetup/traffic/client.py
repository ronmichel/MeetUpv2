"""TomTom HTTP client: pinned RAM tiles, no credential-bearing diagnostics."""
from dataclasses import dataclass
from threading import RLock
from urllib.request import Request,build_opener,HTTPRedirectHandler
from urllib.parse import urlencode
from urllib.error import HTTPError
from time import monotonic,time
import re
from . import mvt,png
from ..overpass import FetchDeferred

ATTRIBUTES='tags(road_category,road_subcategory,relative_speed,absolute_speed,road_closure,part_of_two_way_road,left_hand_traffic,openlr)'


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self,*args,**kwargs):return None


@dataclass(frozen=True,slots=True)
class Tile:
    payload:object
    expires:float


class Run:
    def __init__(self,client):
        self.snapshot={k:v for k,v in client.cache.items() if v.expires>monotonic()};self.requests=0;self.reason=None
    def get(self,kind,key):
        t=self.snapshot.get((kind,key));return t.payload if t is not None else None


class TrafficClient:
    def __init__(self,key,budget,*,cache_limit=512,strategy='vector',zoom=13):
        self.key=key;self.budget=budget;self.strategy=strategy;self.zoom=int(zoom);self.cache_limit=cache_limit;self.cache={};self.lock=RLock();self.disabled=False;self.backoff=0.;self.opener=build_opener(_NoRedirect())
    def begin(self):
        with self.lock:return Run(self)
    def fetch(self,run,kind,tile,*,timeout=8.,cache_only=False):
        with self.lock:
            if (kind,tile) in run.snapshot:return run.get(kind,tile)
            if not self.key:raise FetchDeferred('no_api_key')
            if self.disabled:raise FetchDeferred('auth_disabled')
            if cache_only:raise FetchDeferred('cache_only')
            if monotonic()<self.backoff:raise FetchDeferred('backoff')
            token=self.budget.reserve(8*1024*1024);run.requests+=1
        count=token[1]
        try:
            z,x,y=tile;params={'apiVersion':'2'}
            if kind=='vector':params['attributes']=ATTRIBUTES
            elif kind=='raster':params.update(style='light',tileSize='512')
            else:raise ValueError('invalid traffic format')
            url=f'https://api.tomtom.com/maps/orbis/traffic/flow/{kind}/tile/{z}/{x}/{y}?'+urlencode(params)
            req=Request(url,headers={'TomTom-Api-Key':self.key,'User-Agent':'MeetUpv2/0.1'})
            with self.opener.open(req,timeout=timeout) as response:
                raw=response.read(token[1]+1);count=len(raw);control=response.headers.get('Cache-Control','').lower();age=response.headers.get('Age','0')
            if count>token[1]:raise FetchDeferred('download_budget')
            if 'no-store' in control or 'no-cache' in control:raise FetchDeferred('cache_not_permitted')
            match=re.search(r'(?:^|[, ])max-age=(\d+)',control);ttl=min(300,int(match[1])) if match else 300
            ttl-=int(age) if age.isdigit() else 0
            if ttl<=0:raise FetchDeferred('cache_not_permitted')
            payload=mvt.decode(raw,tile) if kind=='vector' else png.decode(raw)
            entry=Tile(payload,monotonic()+ttl)
            with self.lock:
                run.snapshot[kind,tile]=entry;self.cache[kind,tile]=entry
                while len(self.cache)>self.cache_limit:self.cache.pop(min(self.cache,key=lambda k:self.cache[k].expires))
            return payload
        except HTTPError as exc:
            with self.lock:
                if exc.code in (401,403):self.disabled=True
                self.backoff=monotonic()+(300 if exc.code==429 else 60)
            raise FetchDeferred('http_'+str(exc.code)) from None
        except FetchDeferred:raise
        except (ValueError,TypeError,IndexError):raise FetchDeferred('invalid_traffic_payload') from None
        except OSError:raise FetchDeferred('fetch_error') from None
        finally:self.budget.settle(token,count)
