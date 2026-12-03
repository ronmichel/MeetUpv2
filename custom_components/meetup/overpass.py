"""Bounded HTTP acquisition and persistent rolling 24-hour budgets."""
from pathlib import Path
from threading import RLock
from urllib.request import Request,urlopen
from urllib.parse import urlencode,urlsplit
from urllib.error import HTTPError
from email.utils import parsedate_to_datetime
from datetime import datetime,timezone
import json,time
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
    def __init__(self,path,requests=24,bytes_limit=10*1024*1024,period=86400,reset_day=None):
        self.path=Path(path);self.requests=requests;self.bytes_limit=bytes_limit;self.period=period;self.reset_day=reset_day
        if reset_day is not None and not 1<=reset_day<=28:raise ValueError('invalid billing day')
        self.lock=self._locks.setdefault(str(self.path.resolve()),RLock())
    def _rows(self):
        try:rows=json.loads(self.path.read_text())
        except FileNotFoundError:rows=[]
        except (OSError,ValueError) as e:raise FetchDeferred('budget_ledger_error') from e
        if not isinstance(rows,list) or any(not isinstance(r,list) or len(r)!=2 or not isinstance(r[0],(int,float)) or not isinstance(r[1],int) or r[1]<0 for r in rows):raise FetchDeferred('budget_ledger_error')
        return [r for r in rows if r[0]>time.time()-(62*86400 if self.reset_day else self.period)]
    def _cutoff(self):
        if self.reset_day is None:return time.time()-self.period
        now=datetime.fromtimestamp(time.time(),timezone.utc)
        year,month=now.year,now.month
        if now.day<self.reset_day:
            year,month=(year-1,12) if month==1 else (year,month-1)
        return datetime(year,month,self.reset_day,tzinfo=timezone.utc).timestamp()
    def reserve(self,max_bytes):
        with self.lock:
            rows=self._rows();cutoff=self._cutoff();current=[r for r in rows if r[0]>=cutoff];remaining=self.bytes_limit-sum(r[1] for r in current)
            if len(current)>=self.requests:raise FetchDeferred('request_budget')
            if remaining<=0:raise FetchDeferred('download_budget')
            amount=min(max_bytes,remaining);stamp=max(time.time(),max((r[0] for r in rows),default=0.)+1e-6)
            rows.append([stamp,amount]);atomic_write(self.path,canonical(rows))
            return stamp,amount
    def settle(self,token,count):
        with self.lock:
            rows=self._rows()
            for row in rows:
                if row[0]==token[0]:row[1]=max(0,min(token[1],count));break
            atomic_write(self.path,canonical(rows))


class OverpassPool:
    def __init__(self,endpoints,budget,timeout=30,max_response_mib=10):
        self.endpoints=tuple(endpoints);self.budget=budget;self.timeout=timeout;self.max_response=int(max_response_mib*1024*1024);self.state_path=budget.path.with_name('overpass-backoff.json')
        if not self.endpoints or any(urlsplit(x).scheme!='https' or not urlsplit(x).hostname or urlsplit(x).username or urlsplit(x).password for x in self.endpoints):raise ValueError('HTTPS Overpass endpoints required')
    def _state(self):
        try:return json.loads(self.state_path.read_text())
        except (OSError,ValueError):return {}
    def _mark(self,endpoint,delay=None):
        with self.budget.lock:
            state=self._state()
            if delay is None:state.pop(endpoint,None)
            else:
                failures=min(10,state.get(endpoint,[0,0])[1]+1)
                state[endpoint]=[time.time()+max(delay,min(3600,30*2**(failures-1))),failures]
            atomic_write(self.state_path,canonical(state))
    def tile(self,bbox,*,cancel=None):
        box=','.join(f'{x:.10f}' for x in bbox)
        # Full way + all node references, and all turn relations touching
        # selected ways. Include restriction member ways and barriers.
        query=f'[out:json][timeout:{self.timeout}];(way[highway]({box});way[barrier]({box});)->.w;rel(bw.w)[type~"^restriction(:motorcar|:motor_vehicle)?$"]->.r;(.w;.r;way(r.r););out body;>;node._->.n;(node.n[barrier];node.n[access];node.n[foot];node.n[motorcar];node.n[motor_vehicle];node.n[vehicle];node.n[kerb];node[barrier]({box});)->.tagged;.tagged out body;(.n;- .tagged;);out skel;'
        errors=[]
        for endpoint in self.endpoints:
            if cancel:cancel()
            with self.budget.lock:
                if self._state().get(endpoint,[0,0])[0]>time.time():continue
            reservation=self.budget.reserve(self.max_response);count=reservation[1]
            try:
                req=Request(endpoint,data=urlencode({'data':query}).encode(),headers={'User-Agent':'MeetUpv2/0.1','Accept':'application/json'})
                with urlopen(req,timeout=self.timeout+5) as r:
                    raw=r.read(reservation[1]+1);count=len(raw)
                if count>reservation[1]:raise FetchDeferred('download_budget')
                body=json.loads(raw)
                if body.get('remark') or not isinstance(body.get('elements'),list):raise ValueError('incomplete_overpass_response')
                if cancel:cancel()
                self._mark(endpoint);return body['elements']
            except HTTPError as exc:
                self._mark(endpoint,retry_after(exc.headers.get('Retry-After')));errors.append('http')
            except (OSError,ValueError) as exc:
                self._mark(endpoint,30);errors.append(type(exc).__name__)
            finally:self.budget.settle(reservation,count)
        raise FetchDeferred('overpass_unavailable' if errors else 'overpass_cooldown')
