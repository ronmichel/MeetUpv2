"""Bounded HTTP acquisition and persistent rolling 24-hour budgets."""
from pathlib import Path
from hashlib import sha256
from threading import RLock
from urllib.request import Request,urlopen
from urllib.parse import urlencode,urlsplit
from urllib.error import HTTPError
from email.utils import parsedate_to_datetime
from datetime import timezone
import gzip,io,json,time,zlib
from .tiles import atomic_write,canonical
from .tile_grid import cluster_bbox,tile_bbox,segment_hits
from .csr_graph import ROADS,FOOT,BARRIERS

HIGHWAYS=frozenset(ROADS)|FOOT
HIGHWAY_RE='|'.join(sorted(HIGHWAYS))
BARRIER_RE='|'.join(sorted(BARRIERS))


def selected_way(tags):
    return (tags.get('highway') in HIGHWAYS or tags.get('barrier') in BARRIERS
            or tags.get('motorroad')=='yes' and ('highway' in tags or 'barrier' in tags))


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
    def __init__(self,path,requests=24,bytes_limit=50*1024*1024,period=86400):
        self.path=Path(path);self.requests=requests;self.bytes_limit=bytes_limit;self.period=period;self.lock=self._locks.setdefault(str(self.path.resolve()),RLock())
    def _rows(self):
        try:rows=json.loads(self.path.read_text())
        except FileNotFoundError:rows=[]
        except (OSError,ValueError) as e:raise FetchDeferred('budget_ledger_error') from e
        if not isinstance(rows,list) or any(not isinstance(r,list) or len(r)!=2 or not isinstance(r[0],(int,float)) or not isinstance(r[1],int) or r[1]<0 for r in rows):raise FetchDeferred('budget_ledger_error')
        return [r for r in rows if r[0]>time.time()-self.period]
    def reserve(self,max_bytes,share=1):
        with self.lock:
            rows=self._rows();remaining=self.bytes_limit-sum(r[1] for r in rows)
            if len(rows)>=self.requests:raise FetchDeferred('request_budget')
            if remaining<=0:raise FetchDeferred('download_budget')
            amount=min(max_bytes,remaining//share)
            if amount<=0:raise FetchDeferred('download_budget')
            stamp=max(time.time(),max((r[0] for r in rows),default=0.)+1e-6)
            rows.append([stamp,amount]);atomic_write(self.path,canonical(rows))
            return stamp,amount
    def grow(self,token,max_bytes):
        """Extend an existing request reservation without consuming another request."""
        with self.lock:
            rows=self._rows()
            extra=min(max_bytes,self.bytes_limit-sum(r[1] for r in rows))
            if extra<=0:raise FetchDeferred('download_budget')
            for row in rows:
                if row[0]==token[0]:
                    row[1]+=extra;atomic_write(self.path,canonical(rows))
                    return token[0],row[1]
            raise FetchDeferred('budget_ledger_error')

    def settle(self,token,count):
        with self.lock:
            rows=self._rows()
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
    def __init__(self,endpoints,budget,timeout=12,max_response_mib=10):
        self.endpoints=tuple(endpoints);self.budget=budget;self.timeout=timeout;self.max_response=int(max_response_mib*1024*1024);self.state_path=budget.path.with_name('overpass-backoff.json')
        if not self.endpoints or any(urlsplit(x).scheme!='https' or not urlsplit(x).hostname or urlsplit(x).username or urlsplit(x).password for x in self.endpoints):raise ValueError('HTTPS Overpass endpoints required')
        self.hosts={e:urlsplit(e).hostname for e in self.endpoints}
        with budget.lock:self.inflight=self._inflight.setdefault(str(budget.path.resolve()),set())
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
                state[endpoint]=[time.time()+max(delay,min(3600,30*2**(failures-1))),failures]
            atomic_write(self.state_path,canonical(state))
    def tile(self,bbox,*,cancel=None,parallel=False,deadline=None):
        box=','.join(f'{x:.10f}' for x in bbox)
        # Full way + all node references, and all turn relations touching
        # selected ways. Include restriction member ways and barriers.
        query=(f'[out:json][timeout:{self.timeout}];'
               f'(way[highway~"^({HIGHWAY_RE})$"]({box});)->.hw;'
               f'(way[barrier~"^({BARRIER_RE})$"]({box});way[highway][motorroad=yes]({box});way[barrier][motorroad=yes]({box});)->.bar;'
               'rel(bw.hw)[type~"^restriction(:motorcar|:motor_vehicle)?$"]->.r;'
               '(.hw;.bar;.r;way(r.r););out body qt;>;node._->.n;'
               f'(node.n[~"^(barrier|access|foot|motorcar|motor_vehicle|vehicle|kerb)$"~".*"];node[barrier]({box});)->.tagged;'
               '.tagged out body qt;(.n;- .tagged;);out skel qt;')
        errors=[];busy=False;attempted=set();oversized=False
        for endpoint in self.endpoints:
            if cancel:cancel()
            if deadline is not None and time.monotonic()>=deadline:raise FetchDeferred('map_time_limit')
            host=self.hosts[endpoint]
            if host in attempted:continue
            with self.budget.lock:
                state=self._state();now=time.time()
                if state.get(sha256(endpoint.encode()).hexdigest(),[0,0])[0]>now:continue
                if host in self.inflight or len(self.inflight)>=2:busy=True;continue
                # Divide the remaining byte budget only when another host
                # can work concurrently. Reservations remain atomic.
                free=self._available_hosts(state,now)
                share=min(2-len(self.inflight),len(free)) if parallel else 1
                try:reservation=self.budget.reserve(min(self.max_response,4*1024*1024),share)
                except FetchDeferred as exc:
                    if str(exc)=='download_budget' and self.inflight:raise FetchDeferred('overpass_busy') from None
                    raise
                self.inflight.add(host);attempted.add(host)
            count=0
            try:
                req=Request(endpoint,data=urlencode({'data':query}).encode(),headers={'User-Agent':'MeetUpv2/0.1','Accept':'application/json','Accept-Encoding':'gzip'})
                with urlopen(req,timeout=min(self.timeout+3,max(.1,deadline-time.monotonic())) if deadline is not None else self.timeout+3) as r:
                    raw=bytearray()
                    headers=getattr(r,'headers',{})
                    encoding=headers.get('Content-Encoding','').lower()
                    length=headers.get('Content-Length')
                    length=int(length) if length and length.isdigit() else None
                    wire_limit=self.max_response+(65536 if encoding=='gzip' else 0)
                    if length is not None and length>wire_limit:raise FetchDeferred('response_limit')
                    while True:
                        if cancel:cancel()
                        if length is not None and len(raw)==length:break
                        if deadline is not None and time.monotonic()>=deadline:raise FetchDeferred('map_time_limit')
                        if len(raw)==reservation[1]:
                            if len(raw)>=wire_limit:raise FetchDeferred('response_limit')
                            try:reservation=self.budget.grow(reservation,min(4*1024*1024,wire_limit-len(raw)))
                            except FetchDeferred as exc:
                                if str(exc)=='download_budget':
                                    with self.budget.lock:
                                        if len(self.inflight)>1:raise FetchDeferred('overpass_busy') from None
                                raise
                        size=min(65536,reservation[1]-len(raw),wire_limit-len(raw))
                        if size<=0:raise FetchDeferred('response_limit')
                        if length is not None:size=min(size,length-len(raw))
                        # Only the current unread block is uncertain on a
                        # socket error, not the entire remaining reservation.
                        count=len(raw)+size
                        block=r.read(size)
                        raw.extend(block);count=len(raw)
                        if not block:break
                    if length is not None and count!=length:raise ValueError('incomplete_overpass_response')
                if encoding=='gzip':
                    with gzip.GzipFile(fileobj=io.BytesIO(raw)) as stream:raw=stream.read(self.max_response+1)
                elif encoding not in ('','identity'):raise ValueError('unsupported_response_encoding')
                if len(raw)>self.max_response:raise FetchDeferred('response_limit')
                body=json.loads(raw)
                if not isinstance(body,dict) or body.get('remark') or not isinstance(body.get('elements'),list):raise ValueError('incomplete_overpass_response')
                self._mark(endpoint);return body['elements']
            except HTTPError as exc:
                code=exc.code
                if code==400:
                    exc.close();raise FetchDeferred('overpass_query_error') from exc
                if code==504:oversized=True
                else:self._mark(endpoint,retry_after((exc.headers or {}).get('Retry-After')))
                errors.append('http');exc.close()
            except FetchDeferred:raise
            except (OSError,ValueError,EOFError,zlib.error) as exc:
                if deadline is not None and time.monotonic()>=deadline:raise FetchDeferred('map_time_limit') from exc
                self._mark(endpoint,30);errors.append(type(exc).__name__)
            finally:
                with self.budget.lock:
                    try:self.budget.settle(reservation,count)
                    finally:self.inflight.discard(host)
        raise FetchDeferred('overpass_busy' if busy else 'response_limit' if oversized else 'overpass_unavailable' if errors else 'overpass_cooldown')

    def fetch_batch(self,keys,*,cancel=None,parallel=False,deadline=None):
        data=self.tile(cluster_bbox(keys),cancel=cancel,parallel=parallel,deadline=deadline)
        try:return slice_tiles(data,keys)
        except (KeyError,TypeError) as exc:raise FetchDeferred('incomplete_overpass_response') from exc


def slice_tiles(elements,keys):
    """Select complete ways, touching restrictions, and their full node closure."""
    nodes={};ways={};relations={}
    for element in elements:
        table={'node':nodes,'way':ways,'relation':relations}.get(element.get('type'))
        if table is None:continue
        k=element['id'];old=table.get(k)
        if old is not None and old!=element:raise FetchDeferred('conflicting_batch_element')
        table[k]=element
    coords={i:(n['lon'],n['lat']) for i,n in nodes.items()}
    geometry={}
    for i,way in ways.items():
        try:geometry[i]=tuple(coords[n] for n in way['nodes'])
        except KeyError as exc:raise FetchDeferred('incomplete_overpass_response') from exc
    memberships={i:set() for i in ways}
    for i,relation in relations.items():
        for m in relation['members']:
            if m['type']=='way':
                if m['ref'] not in ways:raise FetchDeferred('incomplete_overpass_response')
                memberships[m['ref']].add(i)
    output={}
    for key in keys:
        box=tile_bbox(key);s,w,n,e=box
        def inside(p):return w<=p[0]<=e and s<=p[1]<=n
        def hits(a,b):
            if abs(a[0]-b[0])<=180:return segment_hits(a,b,box)
            if a[0]>b[0]:a,b=b,a
            return segment_hits((a[0]+360,a[1]),b,box) or segment_hits(a,(b[0]-360,b[1]),box)
        selected={i for i,points in geometry.items()
                  if selected_way(ways[i].get('tags',{}))
                  and (any(map(inside,points)) or any(hits(a,b) for a,b in zip(points,points[1:])))}
        rels=set().union(*(memberships[i] for i in selected if ways[i].get('tags',{}).get('highway') in HIGHWAYS))
        refs={m['ref'] for i in rels for m in relations[i]['members'] if m['type']=='node'}
        selected.update(m['ref'] for i in rels for m in relations[i]['members'] if m['type']=='way')
        refs.update(n for i in selected for n in ways[i]['nodes'])
        refs.update(i for i,p in coords.items() if inside(p) and 'barrier' in nodes[i].get('tags',{}))
        if not refs<=nodes.keys():raise FetchDeferred('incomplete_overpass_response')
        output[key]=tuple([nodes[i] for i in sorted(refs)]+[ways[i] for i in sorted(selected)]+[relations[i] for i in sorted(rels)])
    return output
