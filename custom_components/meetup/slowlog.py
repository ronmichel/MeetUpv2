"""Optional run-local timing; never records input coordinates, paths or exceptions."""
from contextvars import ContextVar
from datetime import datetime,timezone
from time import monotonic,time
from pathlib import Path
from threading import Lock
from tempfile import NamedTemporaryFile
from uuid import uuid4
import json,logging

from .diagnostics import safe_result,_PBF_STATES

_LOGGER=logging.getLogger(__name__)
_TRACE=ContextVar('meetup_trace',default=None)
_LOCK=Lock()
_MEDIA=Path('/media/meetup/slow-logs')


def mark(phase):
    trace=_TRACE.get()
    if trace is not None:trace.mark(phase)


class Trace:
    def __init__(self):
        self.started=self.last=monotonic();self.phase='setup';self.phases={}
    def mark(self,phase):
        now=monotonic();row=self.phases.setdefault(self.phase,{'seconds':0.,'calls':0})
        row['seconds']+=now-self.last;row['calls']+=1
        self.last=now;self.phase=phase


def _save(directory,report):
    with _LOCK:
        directory.mkdir(parents=True,exist_ok=True)
        blocked=report['outcome']=='blocked'
        prefix='meetup-blocked-' if blocked else 'meetup-slow-'
        paths=sorted(directory.glob(prefix+'*.json'),reverse=True)
        signature='-'.join(report['result'].get(k,'') for k in ('status','map_reason','traffic_reason','reason','uncertainty_status')) if blocked else uuid4().hex[:8]
        if blocked and any(p.name.endswith('-'+signature+'.json') and time()-p.stat().st_mtime<300 for p in paths):return
        path=directory/(prefix+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')+'-'+signature+'.json')
        temporary=None
        try:
            with NamedTemporaryFile(mode='w',encoding='utf-8',dir=directory,prefix='.slow-',delete=False) as f:
                temporary=Path(f.name);json.dump(report,f,allow_nan=False,indent=2)
            temporary.replace(path)
        finally:
            if temporary is not None:temporary.unlink(missing_ok=True)
        for old in paths[(9 if blocked else 19):]:old.unlink(missing_ok=True)


def run_logged(fallback,calculate,*args,threshold=30.,pbf_state=None,details=None,**kwargs):
    if threshold<=0:return calculate(*args,**kwargs)
    trace=Trace();token=_TRACE.set(trace);result=None;outcome='completed'
    try:
        result=calculate(*args,**kwargs);return result
    except Exception as exc:
        outcome='cancelled' if type(exc).__name__=='SearchSuperseded' else 'error'
        raise
    finally:
        trace.mark('finished');_TRACE.reset(token);elapsed=trace.last-trace.started
        if isinstance(result,dict) and 'route_available' in result and (not result['route_available'] or result.get('status') not in ('optimal_model','within_tolerance','co_located') or not result.get('within_tolerance')):outcome='blocked'
        if elapsed>=threshold or outcome=='blocked':
            if elapsed>=threshold:_LOGGER.warning('Slow MeetUp calculation: %.1f s (%s)',elapsed,outcome)
            try:
                report={'elapsed_seconds':elapsed,'outcome':outcome,'phases':trace.phases,'result':safe_result(result)}
                if details is not None:report.update(details())
                if pbf_state is not None:
                    state=pbf_state()
                    if state in _PBF_STATES:report['pbf_status']=state
                if _MEDIA.parents[1].is_dir():
                    try:_save(_MEDIA,report);saved=True
                    except OSError:saved=False
                else:saved=False
                if not saved:_save(Path(fallback()),report)
            except Exception:_LOGGER.warning('Could not write MeetUp slow log')
