"""Bounded HTTP acquisition and persistent rolling 24-hour budgets."""
from pathlib import Path
from threading import RLock
from urllib.request import Request,urlopen
from urllib.parse import urlencode,urlsplit
import json,time
from .tiles import atomic_write,canonical


class FetchDeferred(ValueError):
    pass


class Budget:
    _locks={}
    def __init__(self,path,requests=100,bytes_limit=100_000_000,period=86400):
        self.path=Path(path);self.requests=requests;self.bytes_limit=bytes_limit;self.period=period;self.lock=self._locks.setdefault(str(self.path.resolve()),RLock())
    def _rows(self):
        try:rows=json.loads(self.path.read_text())
        except FileNotFoundError:rows=[]
        except (OSError,ValueError) as e:raise FetchDeferred('budget_ledger_error') from e
        if not isinstance(rows,list) or any(not isinstance(r,list) or len(r)!=2 or not isinstance(r[0],(int,float)) or not isinstance(r[1],int) or r[1]<0 for r in rows):raise FetchDeferred('budget_ledger_error')
        return [r for r in rows if r[0]>time.time()-self.period]
    def reserve(self,max_bytes):
        with self.lock:
            rows=self._rows();remaining=self.bytes_limit-sum(r[1] for r in rows)
            if len(rows)>=self.requests:raise FetchDeferred('request_budget')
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
    def __init__(self,endpoints,budget,timeout=30):
        self.endpoints=tuple(endpoints);self.budget=budget;self.timeout=timeout;self.cooldown={}
        if not self.endpoints or any(urlsplit(x).scheme!='https' for x in self.endpoints):raise ValueError('HTTPS Overpass endpoints required')
    def tile(self,bbox,*,cancel=None):
        box=','.join(f'{x:.10f}' for x in bbox)
        # Full way + all node references, and all turn relations touching
        # selected ways. Include restriction member ways and barriers.
        query=f'[out:json][timeout:{self.timeout}];(way[highway]({box});way[barrier]({box});)->.w;rel(bw.w)[type~"^restriction(:motorcar|:motor_vehicle)?$"]->.r;(.w;.r;way(r.r););out body;>;node._->.n;(node.n[barrier];node.n[access];node.n[foot];node.n[motorcar];node.n[motor_vehicle];node.n[vehicle];node.n[kerb];node[barrier]({box});)->.tagged;.tagged out body;(.n;- .tagged;);out skel;'
        errors=[]
        for endpoint in self.endpoints:
            if cancel:cancel()
            if self.cooldown.get(endpoint,0)>time.time():continue
            reservation=self.budget.reserve(32*1024*1024);count=reservation[1]
            try:
                req=Request(endpoint,data=urlencode({'data':query}).encode(),headers={'User-Agent':'MeetUpv2/0.1','Accept':'application/json'})
                with urlopen(req,timeout=self.timeout+5) as r:
                    raw=r.read(reservation[1]+1);count=len(raw)
                if count>reservation[1]:raise FetchDeferred('download_budget')
                body=json.loads(raw)
                if body.get('remark') or not isinstance(body.get('elements'),list):raise ValueError('incomplete_overpass_response')
                if cancel:cancel()
                return body['elements']
            except (OSError,ValueError) as exc:
                self.cooldown[endpoint]=time.time()+30;errors.append(type(exc).__name__)
            finally:self.budget.settle(reservation,count)
        raise FetchDeferred('overpass_unavailable' if errors else 'overpass_cooldown')
