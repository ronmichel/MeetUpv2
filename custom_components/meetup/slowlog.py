"""Optional run-local timing; never records input coordinates, paths or exceptions."""
from contextvars import ContextVar
from datetime import datetime,timezone
from time import monotonic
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
        path=directory/('meetup-slow-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')+'-'+uuid4().hex[:8]+'.json')
        temporary=None
        try:
            with NamedTemporaryFile(mode='w',encoding='utf-8',dir=directory,prefix='.slow-',delete=False) as f:
                temporary=Path(f.name);json.dump(report,f,allow_nan=False,indent=2)
            temporary.replace(path)
        finally:
            if temporary is not None:temporary.unlink(missing_ok=True)
        for old in sorted(directory.glob('meetup-slow-*.json'),reverse=True)[20:]:old.unlink(missing_ok=True)


def run_logged(fallback,calculate,*args,threshold=30.,pbf_state=None,failure_state=None,**kwargs):
    if threshold<=0:return calculate(*args,**kwargs)
    trace=Trace();token=_TRACE.set(trace);result=None;outcome='completed'
    try:
        result=calculate(*args,**kwargs);return result
    except Exception as exc:
        outcome='cancelled' if type(exc).__name__=='SearchSuperseded' else 'error'
        raise
    finally:
        trace.mark('finished');_TRACE.reset(token);elapsed=trace.last-trace.started
        safe=safe_result(result)
        failed=outcome=='error' or (safe.get('route_available') is False and safe.get('status') not in ('stationary_conflict','unsupported_geography'))
        if failed and outcome=='completed':outcome='blocked'
        signature=(outcome,safe.get('status'),safe.get('map_reason') or safe.get('reason'),safe.get('traffic_reason'),tuple(safe.get('map_issues',())))
        first_failure=failed and (failure_state is None or failure_state.get('signature')!=signature or trace.last-failure_state.get('time',0)>=300)
        if not failed and outcome=='completed' and failure_state is not None:failure_state.clear()
        if first_failure or elapsed>=threshold:
            if first_failure:
                _LOGGER.warning('MeetUp calculation blocked: %s (%s), route_available=%s',safe.get('status',outcome),safe.get('map_reason') or safe.get('reason') or safe.get('traffic_reason'),safe.get('route_available'))
                if failure_state is not None:failure_state.update(signature=signature,time=trace.last)
            else:_LOGGER.warning('Slow MeetUp calculation: %.1f s (%s)',elapsed,outcome)
            try:
                report={'elapsed_seconds':elapsed,'outcome':outcome,'phases':trace.phases,'result':safe}
                if pbf_state is not None:
                    state=pbf_state()
                    if state in _PBF_STATES:report['pbf_status']=state
                if _MEDIA.parents[1].is_dir():
                    try:_save(_MEDIA,report);saved=True
                    except OSError:saved=False
                else:saved=False
                if not saved:_save(Path(fallback()),report)
            except Exception:_LOGGER.warning('Could not write MeetUp slow log')
