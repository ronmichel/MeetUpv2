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
    def __init__(self,path,requests=24,bytes_limit=10*1024*1024,period=86400):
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
    def __init__(self,endpoints,budget,timeout=15,max_response_mib=10):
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
        query=f'[out:json][timeout:{self.timeout}];(way[highway]({box});way[barrier]({box});)->.w;rel(bw.w)[type~"^restriction(:motorcar|:motor_vehicle)?$"]->.r;(.w;.r;way(r.r););out body qt;>;node._->.n;(node.n[barrier];node.n[access];node.n[foot];node.n[motorcar];node.n[motor_vehicle];node.n[vehicle];node.n[kerb];node[barrier]({box});)->.tagged;.tagged out body qt;(.n;- .tagged;);out skel qt;'
        errors=[];busy=False;attempted=set()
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
                try:reservation=self.budget.reserve(self.max_response,share)
                except FetchDeferred as exc:
                    if str(exc)=='download_budget' and self.inflight:raise FetchDeferred('overpass_busy') from None
                    raise
                self.inflight.add(host);attempted.add(host)
            count=0
            try:
                req=Request(endpoint,data=urlencode({'data':query}).encode(),headers={'User-Agent':'MeetUpv2/0.1','Accept':'application/json','Accept-Encoding':'gzip'})
                with urlopen(req,timeout=self.timeout+5) as r:
                    raw=bytearray()
                    while len(raw)<=reservation[1]:
                        if cancel:cancel()
                        size=min(65536,reservation[1]+1-len(raw))
                        # Only the current unread block is uncertain on a
                        # socket error, not the entire remaining reservation.
                        count=len(raw)+size
                        block=r.read(size)
                        raw.extend(block);count=len(raw)
                        if not block:break
                    encoding=getattr(r,'headers',{}).get('Content-Encoding','').lower()
                if count>reservation[1]:raise FetchDeferred('download_budget')
                if encoding=='gzip':
                    with gzip.GzipFile(fileobj=io.BytesIO(raw)) as stream:raw=stream.read(self.max_response+1)
                elif encoding not in ('','identity'):raise ValueError('unsupported_response_encoding')
                if len(raw)>self.max_response:raise FetchDeferred('response_limit')
                body=json.loads(raw)
                if not isinstance(body,dict) or body.get('remark') or not isinstance(body.get('elements'),list):raise ValueError('incomplete_overpass_response')
                if cancel:cancel()
                self._mark(endpoint);return body['elements']
            except HTTPError as exc:
                self._mark(endpoint,retry_after((exc.headers or {}).get('Retry-After')));errors.append('http');exc.close()
            except FetchDeferred:raise
            except (OSError,ValueError,EOFError,zlib.error) as exc:
                self._mark(endpoint,30);errors.append(type(exc).__name__)
            finally:
                with self.budget.lock:
                    try:self.budget.settle(reservation,count)
                    finally:self.inflight.discard(host)
        raise FetchDeferred('overpass_busy' if busy else 'overpass_unavailable' if errors else 'overpass_cooldown')
