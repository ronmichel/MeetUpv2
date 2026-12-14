"""Bounded run-local diagnostics; persistence is best effort, only on trigger."""
from collections import deque
from contextvars import ContextVar
from datetime import datetime,timezone
from functools import wraps
from math import isfinite
from pathlib import Path
from threading import RLock
from time import monotonic
from tempfile import NamedTemporaryFile
from uuid import uuid4
import json,logging,re

_LOGGER=logging.getLogger(__name__)
_TRACE=ContextVar('meetup_flight',default=None)
_STEP=ContextVar('meetup_flight_step',default='calculate')
_MEDIA=Path('/media/meetup/logs')
_LOCK=RLock()
MAX_EVENTS=2000
MAX_FILES=25
COOLDOWN=300.
_SKIP={'waiting_for_sources','waiting_for_gps','stationary_conflict'}


def active():return _TRACE.get() is not None


def error_code(exc):
    # Arbitrary exception text can contain credentials, paths or HTTP bodies.
    from .diagnostics import _REASONS
    # Preserve the safe exception class, never its URL or response body.
    from urllib.error import URLError
    from http.client import IncompleteRead
    if isinstance(exc,(URLError,IncompleteRead)):return type(exc).__name__
    try:message=str(exc)
    except Exception:return '[redacted]'
    return message if message in _REASONS or message in ('incomplete_extract','incomplete_restriction_members','PBF index pending','PBF changed during tile read','PBF index unavailable','graph_delta_conflict') or re.fullmatch(r'http_[1-5][0-9]{2}',message) else '[redacted]'


def _clean(value,secret):
    if isinstance(value,dict):
        return {k:_clean(v,secret) for k,v in value.items() if not re.search(r'password|secret|api.?key|token|authorization|cookie|tomtom_key',k,re.I)}
    if isinstance(value,(tuple,list)):return [_clean(v,secret) for v in value[:256]]
    if isinstance(value,str):
        if secret:value=value.replace(secret,'[redacted]')
        return re.sub(r'https?://\S+','[redacted URL]',value,flags=re.I)[:512]
    if isinstance(value,float) and not isfinite(value):return None
    return value if value is None or isinstance(value,(int,float,bool)) else None


class Trace:
    def __init__(self,inputs):
        self.started=monotonic();self.inputs=inputs() if inputs else {};self.first=self.static=self.optimal=None
        self.head=[];self.tail=deque(maxlen=MAX_EVENTS-200);self.dropped=0;self.phases={};self.solves={}
        self.lock=RLock();self.failure=None
    def add(self,kind,data,dt=None):
        with self.lock:
            row=dict(t=monotonic()-self.started,kind=kind,**data)
            if dt is not None:
                row['dt']=dt;p=self.phases.setdefault(kind,{'seconds':0.,'calls':0});p['seconds']+=dt;p['calls']+=1
                if kind in ('solve','simple_free','fixed_car_batch','fixed_taxi_batch'):
                    context=data.get('context','calculate');self.solves[context]=self.solves.get(context,0)+1
            if len(self.head)<200:self.head.append(row)
            else:
                self.dropped+=int(len(self.tail)==self.tail.maxlen);self.tail.append(row)
    def milestone(self,kind,data):
        if getattr(self,kind) is None:
            setattr(self,kind,monotonic()-self.started);self.add({'static':'first_static_route','first':'first_route','optimal':'optimal_route'}[kind],data)


def record(kind,**data):
    trace=_TRACE.get()
    if trace is not None:trace.add(kind,data)


def route_summary(result):
    if result is None:return {'found':False}
    if not hasattr(result,'routes'):return {'count':len(result)} if isinstance(result,(tuple,list)) else {}
    return dict(found=True,seconds=result.seconds,individual_seconds=result.individual_seconds,meeting_point=result.point,
                settled_phase1=result.settled_phase1,settled_phase2=result.settled_phase2,grid_cells=result.grid_cells)


def snap_summary(src):
    roots=src.roots if hasattr(src,'roots') else src.attachments
    return dict(point=src.point,mode=getattr(src,'mode','target'),root_count=len(roots),roots=[
        dict(graph=a.graph,edge=a.edge,fraction=a.fraction,point=a.point,meters=a.meters,seconds=a.seconds) for a in roots[:64]],
        recovered=src.recovered,uncertain=getattr(src,'position_assumption_uncertain',getattr(src,'air_fallback',False)))


def mark_route(result,*,static=False,optimal=False,tiles=None):
    trace=_TRACE.get()
    if trace is None or result is None:return
    kind='static' if static else 'first'
    if getattr(trace,kind) is not None and (not optimal or trace.optimal is not None):return
    data=dict(seconds=result.seconds,meeting_point=result.point,loaded_tiles=tiles)
    trace.milestone(kind,data)
    if optimal:trace.milestone('optimal',data)


def traced(kind,summary=None):
    """Measure existing call boundaries, never inner routing loops."""
    def decorate(fn):
        @wraps(fn)
        def run(*args,**kwargs):
            trace=_TRACE.get()
            if trace is None:return fn(*args,**kwargs)
            parent=_STEP.get();token=_STEP.set(kind);start=monotonic();data={'context':parent}
            if kind=='solve':
                role=next((v.kind for v in kwargs.get('cost_views') or () if v is not None),None)
                if role:data['context']='traffic_'+role
                if kwargs.get('_proof_boarding'):data['context']='continuous_relaxation'
            try:
                result=fn(*args,**kwargs)
                if summary:
                    try:data.update(summary(result))
                    except Exception:data['summary_unavailable']=True
                trace.failure=None
                return result
            except BaseException as exc:
                if trace.failure is None or trace.failure[0]!=id(exc):trace.failure=(id(exc),kind)
                data.update(error_type=type(exc).__name__,error_message=error_code(exc));raise
            finally:
                _STEP.reset(token);trace.add(kind,data,monotonic()-start)
        return run
    return decorate


def capture_inputs(engine,settings,source_ids,snapshot,cache_only,traffic_cache_only):
    from .diagnostics import _SETTINGS
    positions,flags=snapshot
    return dict(settings={k:v for k,v in settings.items() if k in _SETTINGS and type(v) in (int,float,bool) or k=='traffic_strategy' and v in ('vector','hybrid','raster_first','raster')},
        cache_only=cache_only,traffic_cache_only=traffic_cache_only,
        pbf_configured=bool(settings.get('pbf_path') or getattr(getattr(engine,'provider',None),'pbf',None)),traffic_key_configured=bool(settings.get('tomtom_key')),
        loaded_tiles=[dict(key=k,fingerprint=r.fingerprint.hex(),source=r.source,source_version=r.source_version)
                      for k,r in getattr(engine,'records',{}).items()],
        map_span=getattr(engine,'map_span',None),previous_point=getattr(engine,'previous_point',None),
        participants=[dict(slot=i+1,entity_id=source_ids[i],point=p.point,mode=p.mode,walking_kmh=p.walking_mps*3.6,
                           gps_accuracy_m=p.accuracy,zone=p.zone,traffic_enabled=f) for i,(p,f) in enumerate(zip(positions,flags))])


def _save(directory,report):
    with _LOCK:
        directory.mkdir(parents=True,exist_ok=True)
        meta=report['meta'];name=f"meetup-{meta['timestamp_utc']}-{'-'.join(meta['triggers'])}-{meta['elapsed_seconds']:.2f}s-{uuid4().hex[:8]}.json"
        path=directory/name;temporary=None
        try:
            with NamedTemporaryFile(mode='w',encoding='utf-8',dir=directory,prefix='.flight-',delete=False) as f:
                temporary=Path(f.name);json.dump(report,f,allow_nan=False,indent=2)
            temporary.replace(path)
        finally:
            if temporary is not None:
                try:temporary.unlink(missing_ok=True)
                except OSError:pass
        for old in sorted(directory.glob('meetup-*.json'),reverse=True)[MAX_FILES:]:
            try:old.unlink(missing_ok=True)
            except OSError:pass
        return path


def run_recorded(fallback,calculate,*args,limits=(15.,45.),inputs=None,secret='',state=None,identity=None,same_inputs=None,
                 manual=False,details=None,**kwargs):
    if not any(x>0 for x in limits):return calculate(*args,**kwargs)
    try:trace=Trace(inputs)
    except Exception: return calculate(*args,**kwargs)
    token=_TRACE.set(trace);result=None;outcome='completed';error=None
    try:
        result=calculate(*args,**kwargs);return result
    except BaseException as exc:
        outcome='cancelled' if type(exc).__name__ in ('SearchSuperseded','CancelledError') else 'error'
        error=dict(type=type(exc).__name__,message=error_code(exc),
                   active_step=trace.failure[1] if trace.failure and trace.failure[0]==id(exc) else _STEP.get())
        raise
    finally:
        _TRACE.reset(token);elapsed=monotonic()-trace.started
        try:
            final=result if isinstance(result,dict) else {}
            if outcome=='completed' and not final:outcome='error';error=dict(type='InvalidResult',message='empty result',active_step='calculate')
            available=bool(final.get('route_available'));optimal=available and (final.get('within_tolerance') or final.get('status')=='co_located')
            if available:trace.milestone('first',{})
            if optimal:trace.milestone('optimal',{})
            triggers=[]
            if final.get('status') not in _SKIP:
                for kind,limit,stamp,valid in (('first_route',limits[0],trace.first,available),('optimal_route',limits[1],trace.optimal,optimal)):
                    if limit<=0:continue
                    if stamp is not None and stamp>limit:triggers.append(kind+'_timeout')
                    elif outcome=='cancelled':
                        if stamp is None and elapsed>=limit:triggers.append(kind+'_timeout')
                    elif not valid:triggers.append('no_route' if kind=='first_route' else 'not_optimal')
            if triggers:
                signature=(tuple(triggers),outcome,final.get('status'),final.get('map_reason'),final.get('traffic_reason'),final.get('uncertainty_status'),
                           error and error['type'],error and error['active_step'])
                prior=state.get('last') if state is not None else None
                duplicate=not manual and prior and monotonic()-prior[0]<COOLDOWN and prior[1]==signature and (
                    same_inputs(prior[2],identity) if same_inputs else prior[2]==identity)
                if not duplicate:
                    from .diagnostics import safe_result
                    summary=safe_result(final)
                    summary.update({k:final[k] for k in ('latitude','longitude','path_km','target_parking_walk_meters','snap_recovered','traffic_gps_recovery_sources','held_previous_point') if k in final})
                    meta=dict(timestamp_utc=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ'),version=json.loads(Path(__file__).with_name('manifest.json').read_text())['version'],
                              triggers=triggers,elapsed_seconds=elapsed,first_route_seconds=trace.first,first_static_route_seconds=trace.static,optimal_seconds=trace.optimal,
                              outcome=outcome,error=error,dropped_events=trace.dropped,route_lost_after_first_result=trace.first is not None and not available and outcome=='completed',static_route_lost=trace.static is not None and not available and outcome=='completed')
                    if details:
                        try:meta.update(details())
                        except Exception:meta['details_unavailable']=True
                    report=_clean(dict(meta=meta,inputs=trace.inputs,phases=trace.phases,
                                       solver_calls_by_context=trace.solves,final_result=summary),secret)
                    # Preserve the event cap independently of per-field list caps.
                    report['timeline']=[_clean(row,secret) for row in trace.head+list(trace.tail)]
                    path=None
                    if _MEDIA.parents[1].is_dir():
                        try:path=_save(_MEDIA,report)
                        except OSError:pass
                    if path is None:path=_save(Path(fallback()),report)
                    if state is not None:state['last']=(monotonic(),signature,identity)
                    _LOGGER.warning('MeetUp flight log %s: %s, %.2f s, %s',path.name,','.join(triggers),elapsed,summary.get('status',outcome))
        except Exception:_LOGGER.warning('Could not write MeetUp flight log')
