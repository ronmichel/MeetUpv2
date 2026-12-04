"""Bounded HTTP acquisition and persistent rolling 24-hour budgets."""
from pathlib import Path
from hashlib import sha256
from threading import RLock
from collections import deque
from urllib.request import Request,urlopen
from urllib.parse import urlencode,urlsplit
from urllib.error import HTTPError
from http.client import HTTPException
from email.utils import parsedate_to_datetime
from datetime import timezone
import gzip,io,json,time,zlib,logging
from .tiles import atomic_write,canonical
from .tile_grid import cluster_bbox,tile_bbox,segment_hits
from .csr_graph import HIGHWAYS,selected_way,routing_element
_LOGGER=logging.getLogger(__name__)


class FetchDeferred(ValueError):
    pass


def retry_after(value,default=30.):
    try:
        if str(value).strip().isdigit():return max(0.,float(value))
        dt=parsedate_to_datetime(value)
        if dt.tzinfo is None:dt=dt.replace(tzinfo=timezone.utc)
        return max(0.,dt.timestamp()-time.time())
    except (ValueError,TypeError,OverflowError):return default


class Budget:
    _locks={}
    def __init__(self,path,requests=60,bytes_limit=50*1024*1024,period=86400):
        self.path=Path(path);self.requests=requests;self.bytes_limit=bytes_limit;self.period=period;self.lock=self._locks.setdefault(str(self.path.resolve()),RLock())
    def _rows(self):
        try:rows=json.loads(self.path.read_text())
        except FileNotFoundError:rows=[]
        except (OSError,ValueError) as e:raise FetchDeferred('budget_ledger_error') from e
        if not isinstance(rows,list) or any(not isinstance(r,list) or len(r)!=2 or not isinstance(r[0],(int,float)) or not isinstance(r[1],int) or r[1]<0 for r in rows):raise FetchDeferred('budget_ledger_error')
        return [r for r in rows if r[0]>time.time()-self.period]
    def reserve(self,max_bytes):
        with self.lock:
            rows=self._rows()
            if len(rows)>=self.requests:raise FetchDeferred('request_budget')
            amount=min(max_bytes,self.bytes_limit-sum(r[1] for r in rows))
            if amount<=0:raise FetchDeferred('download_budget')
            stamp=max(time.time(),max((r[0] for r in rows),default=0.)+1e-6)
            row=[stamp,amount];rows.append(row);atomic_write(self.path,canonical(rows))
            return tuple(row)

    def settle(self,token,count):
        with self.lock:
            rows=self._rows()
            if count==0:rows=[row for row in rows if row[0]!=token[0]]
            else:
                for row in rows:
                    if row[0]==token[0]:row[1]=max(0,min(token[1],count));break
            atomic_write(self.path,canonical(rows))


PUBLIC_ENDPOINTS=('https://overpass-api.de/api/interpreter','https://overpass.private.coffee/api/interpreter')


def overpass_endpoints(primary=None,fallback='auto'):
    primary=primary or PUBLIC_ENDPOINTS[0]
    extra=PUBLIC_ENDPOINTS if fallback=='auto' and primary in PUBLIC_ENDPOINTS else () if fallback=='auto' else tuple(u.strip() for u in fallback.split(',') if u.strip())
    return tuple(dict.fromkeys((primary,*extra)))


class OverpassPool:
    _inflight={}
    def __init__(self,endpoints,budget,timeout=18,max_response_mib=10):
        self.endpoints=tuple(endpoints);self.budget=budget;self.timeout=timeout;self.max_response=int(max_response_mib*1024*1024);self.state_path=budget.path.with_name('overpass-backoff.json')
        if not self.endpoints or any(urlsplit(x).scheme!='https' or not urlsplit(x).hostname or urlsplit(x).username or urlsplit(x).password for x in self.endpoints):raise ValueError('HTTPS Overpass endpoints required')
        self.hosts={e:urlsplit(e).hostname for e in self.endpoints};self.attempts=deque(maxlen=20)
        with budget.lock:self.inflight=self._inflight.setdefault(str(budget.path.resolve()),set())
    def recent_attempts(self):
        with self.budget.lock:return list(self.attempts)

    def _available_hosts(self,state,now):
        return {self.hosts[e] for e in self.endpoints if self.hosts[e] not in self.inflight and state.get(sha256(e.encode()).hexdigest(),[0,0])[0]<=now}
    @property
    def parallelism(self):
        with self.budget.lock:return max(1,min(2-len(self.inflight),len(self._available_hosts(self._state(),time.time()))))
    def _state(self):
        try:
            data=json.loads(self.state_path.read_text())
            return data if isinstance(data,dict) and all(isinstance(v,list) and len(v)==2 and all(isinstance(n,(int,float)) for n in v) for v in data.values()) else {}
        except (OSError,ValueError):return {}
    def _mark(self,endpoint,delay=None):
        with self.budget.lock:
            state=self._state();endpoint=sha256(endpoint.encode()).hexdigest()
            if delay is None:state.pop(endpoint,None)
            else:
                failures=min(10,state.get(endpoint,[0,0])[1]+1)
                state[endpoint]=[time.time()+max(delay,min(300,30*2**(failures-1))),failures]
            atomic_write(self.state_path,canonical(state))
    def fetch_batch(self,keys,*,cancel=None,deadline=None):
        keys=tuple(keys);multi=len(keys)>1
        box=','.join(f'{x:.10f}' for x in cluster_bbox(keys))
        # Full way + all node references, and all turn relations touching
        # selected ways. Include restriction member ways and barriers.
        query=(
               f'way[highway]({box})->.hw;'
               f'way[barrier]({box})->.bar;'
               'rel(bw.hw)[type~"^restriction(:motorcar|:motor_vehicle)?$"]->.r;'
               '(.hw;.bar;.r;way(r.r););out body qt;>;node._->.n;'
               f'(node.n[barrier];node.n[access];node.n[foot];node.n[motorcar];node.n[motor_vehicle];node.n[vehicle];node.n[kerb];node[barrier]({box});)->.tagged;'
               '.tagged out body qt;(.n;- .tagged;);out skel qt;')
        failed=busy=oversized=False;attempted=set();timed_out=[]
        for endpoint in self.endpoints:
            if cancel:cancel()
            timeout=self.timeout+4
            if deadline is not None:timeout=min(timeout,deadline-time.monotonic())
            if timeout<3:raise FetchDeferred('map_time_limit')
            host=self.hosts[endpoint]
            if host in attempted:continue
            with self.budget.lock:
                state=self._state();now=time.time()
                if state.get(sha256(endpoint.encode()).hexdigest(),[0,0])[0]>now:continue
                if host in self.inflight or len(self.inflight)>=2:busy=True;continue
                allowance=self.max_response+65537
                if self.inflight or len(self._available_hosts(state,now))>1:allowance=min(allowance,max(1,self.budget.bytes_limit//2))
                try:reservation=self.budget.reserve(allowance)
                except FetchDeferred as exc:
                    if str(exc) in ('request_budget','download_budget') and self.inflight:raise FetchDeferred('overpass_busy') from None
                    raise
                if self.inflight and reservation[1]<allowance:
                    self.budget.settle(reservation,0);raise FetchDeferred('overpass_busy')
                self.inflight.add(host);attempted.add(host)
            count=0;started=time.monotonic();outcome='cancelled';content_type='unknown'
            try:
                q=f'[out:json][timeout:{min(self.timeout,max(1,int(timeout)-2))}];'+query
                req=Request(endpoint,data=urlencode({'data':q}).encode(),headers={'User-Agent':'MeetUpv2/0.1','Accept':'application/json','Accept-Encoding':'gzip'})
                with urlopen(req,timeout=timeout) as r:
                    raw=bytearray()
                    headers=getattr(r,'headers',{})
                    mime=headers.get('Content-Type','').split(';',1)[0].strip().lower()
                    content_type=mime if mime in ('application/json','text/html','text/plain','application/xml','text/xml','application/octet-stream') else 'other' if mime else 'unknown'
                    encoding=headers.get('Content-Encoding','').lower()
                    length=headers.get('Content-Length')
                    length=int(length) if length and length.isdigit() else None
                    wire_limit=self.max_response+(65536 if encoding=='gzip' else 0)
                    if length is not None and length>wire_limit:raise FetchDeferred('response_limit')
                    limit=min(reservation[1],length if length is not None else wire_limit+1)
                    while length is None or len(raw)<length:
                        if cancel:cancel()
                        if deadline is not None and time.monotonic()>=deadline:raise FetchDeferred('map_time_limit')
                        size=min(65536,limit-len(raw))
                        if size<=0:raise FetchDeferred('response_limit' if len(raw)>wire_limit else 'download_budget')
                        # Only the current unread block is uncertain on a
                        # socket error, not the entire remaining reservation.
                        count=len(raw)+size
                        block=r.read(size)
                        raw.extend(block);count=len(raw)
                        if count>wire_limit:raise FetchDeferred('response_limit')
                        if not block:break
                    if length is not None and count!=length:raise ValueError('incomplete_overpass_response')
                if encoding=='gzip':
                    with gzip.GzipFile(fileobj=io.BytesIO(raw)) as stream:raw=stream.read(self.max_response+1)
                elif encoding not in ('','identity'):raise ValueError('unsupported_response_encoding')
                if len(raw)>self.max_response:raise FetchDeferred('response_limit')
                body=json.loads(raw)
                if isinstance(body,dict) and body.get('remark'):
                    remark=str(body['remark']).lower()
                    if any(x in remark for x in ('timed out','timeout','out of memory','memory limit','run out of memory')):
                        outcome='resource_remark'
                        if multi:oversized=True;timed_out.append(endpoint);continue
                    else:outcome='remark'
                    raise ValueError('incomplete_overpass_response')
                if not isinstance(body,dict) or not isinstance(body.get('elements'),list):raise FetchDeferred('incomplete_overpass_response')
                # A successful HTTP exchange is not enough: validate closure first.
                result=slice_tiles(body['elements'],keys)
                for peer in timed_out:self._mark(peer,30)
                self._mark(endpoint);outcome='ok';return result
            except HTTPError as exc:
                code=exc.code;outcome=f'http_{code}'
                retry=(exc.headers or {}).get('Retry-After')
                if code==400:
                    exc.close();raise FetchDeferred('overpass_query_error') from exc
                if code==504 and not retry and multi:
                    oversized=True;timed_out.append(endpoint)
                else:self._mark(endpoint,retry_after(retry))
                failed=True;exc.close()
            except FetchDeferred as exc:
                outcome=str(exc)
                if outcome in ('response_limit','request_budget','download_budget','overpass_busy','map_time_limit','budget_ledger_error'):raise
                self._mark(endpoint,30);failed=True
            except (OSError,ValueError,EOFError,zlib.error,HTTPException,KeyError,TypeError) as exc:
                if outcome=='cancelled':outcome=type(exc).__name__
                if deadline is not None and time.monotonic()>=deadline:raise FetchDeferred('map_time_limit') from exc
                self._mark(endpoint,30);failed=True
            finally:
                with self.budget.lock:
                    try:self.budget.settle(reservation,count)
                    finally:self.inflight.discard(host)
                    elapsed=time.monotonic()-started
                    self.attempts.append(dict(mirror=self.endpoints.index(endpoint)+1,outcome=outcome,content_type=content_type,wire_bytes=count,seconds=round(elapsed,3),tiles=len(keys)))
                if outcome not in ('ok','cancelled','map_time_limit','download_budget','overpass_busy'):
                    _LOGGER.warning('Overpass request: mirror=%d, outcome=%s, content_type=%s, wire_bytes=%d, seconds=%.3f',self.endpoints.index(endpoint)+1,outcome,content_type,count,elapsed)
        raise FetchDeferred('response_limit' if oversized else 'overpass_busy' if busy else 'overpass_unavailable' if failed else 'overpass_cooldown')


def slice_tiles(elements,keys):
    """Select complete ways, touching restrictions, and their full node closure."""
    nodes={};ways={};relations={}
    for element in elements:
        if not isinstance(element,dict):raise FetchDeferred('incomplete_overpass_response')
        table={'node':nodes,'way':ways,'relation':relations}.get(element.get('type'))
        if table is None:raise FetchDeferred('incomplete_overpass_response')
        k=element['id'];old=table.get(k)
        if old is not None and routing_element(old)!=routing_element(element):raise FetchDeferred('conflicting_batch_element')
        table[k]=element
    if any(not isinstance(way.get('nodes'),list) for way in ways.values()) or any(not isinstance(r.get('members'),list) for r in relations.values()):raise FetchDeferred('incomplete_overpass_response')
    coords={i:(n['lon'],n['lat']) for i,n in nodes.items()}
    try:geometry={i:tuple(coords[n] for n in way.get('nodes',())) for i,way in ways.items()}
    except KeyError as exc:raise FetchDeferred('incomplete_overpass_response') from exc
    # Index relation member ways once; every tile uses the same closure rule.
    members={i:{m['ref'] for m in r.get('members',()) if m['type']=='way'} for i,r in relations.items()}
    if any(not ids<=ways.keys() for ids in members.values()):raise FetchDeferred('incomplete_overpass_response')
    candidates={}
    for i,points in geometry.items():
        if points and selected_way(ways[i].get('tags',{})):
            xs,ys=zip(*points);candidates[i]=(min(xs),max(xs),min(ys),max(ys))
    barrier_nodes=[(i,coords[i]) for i,node in nodes.items() if 'barrier' in node.get('tags',{})]
    output={}
    for key in keys:
        box=tile_bbox(key);s,w,n,e=box
        def inside(p):return w<=p[0]<=e and s<=p[1]<=n
        def hits(a,b):
            if abs(a[0]-b[0])<=180:return segment_hits(a,b,box)
            if a[0]>b[0]:a,b=b,a
            return segment_hits((a[0]+360,a[1]),b,box) or segment_hits(a,(b[0]-360,b[1]),box)
        selected=set()
        for i,(lo,hi,bot,top) in candidates.items():
            if top<s or bot>n or (hi-lo<=180 and (hi<w or lo>e)):continue
            points=geometry[i]
            if any(map(inside,points)) or any(hits(a,b) for a,b in zip(points,points[1:])):selected.add(i)
        highways={i for i in selected if ways[i].get('tags',{}).get('highway') in HIGHWAYS}
        rels={i for i,ids in members.items() if ids&highways}
        refs={m['ref'] for i in rels for m in relations[i].get('members',()) if m['type']=='node'}
        selected.update(*(members[i] for i in rels))
        refs.update(n for i in selected for n in ways[i].get('nodes',()))
        refs.update(i for i,p in barrier_nodes if inside(p))
        if not refs<=nodes.keys():raise FetchDeferred('incomplete_overpass_response')
        output[key]=tuple([nodes[i] for i in refs]+[ways[i] for i in selected]+[relations[i] for i in rels])
    return output
