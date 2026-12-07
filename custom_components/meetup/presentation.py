"""Result/status contract and relative/absolute departure schedule."""
from datetime import datetime,timezone,timedelta
from math import isfinite

SLOTS=4
UNASSIGNED='__unassigned__'


def slot_settings(settings):
    out=dict(settings);out['source_count']=int(out.get('source_count',max(2,len(out.get('sources',())))))
    if not 2<=out['source_count']<=SLOTS:raise ValueError('invalid participant count')
    for key,default in (('sources',UNASSIGNED),('modes','walking'),('speeds',5.),('traffic',False)):
        out[key]=(list(out.get(key,()))+[default]*SLOTS)[:SLOTS]
    assigned=[s for s in out['sources'] if s!=UNASSIGNED]
    if len(assigned)!=len(set(assigned)):raise ValueError('duplicate sources')
    return out


def pending_data(status='gps_changed_recalculating',**attrs):
    return dict(status=status,route_available=False,search_pending=True,**attrs)

TRAFFIC_ERRORS={'no_api_key':'traffic_api_key_missing','auth_disabled':'traffic_auth_failed','http_401':'traffic_auth_failed','http_403':'traffic_auth_failed','request_budget':'waiting_for_traffic_budget','download_budget':'waiting_for_traffic_budget','backoff':'waiting_for_traffic_retry','http_429':'waiting_for_traffic_retry','cache_only':'waiting_for_traffic_cache','refresh_limit':'waiting_for_traffic_limit','budget_ledger_error':'traffic_budget_error','fetch_error':'traffic_download_failed','invalid_traffic_payload':'traffic_download_failed','cache_not_permitted':'traffic_cache_not_permitted'}
STATUS_OPTIONS=sorted(set(TRAFFIC_ERRORS.values())|{'optimal_model','within_tolerance','estimate','co_located','stationary_conflict','unsupported_geography','waiting_for_sources','waiting_for_gps','gps_changed_recalculating','waiting_for_osm_tiles','waiting_for_osm_budget','traffic_route_unavailable','search_area_exhausted','no_common_path','traffic_data_incomplete'})


def schedule(data,stationary,previous=None,now=None):
    data={k:v for k,v in data.items() if k not in ('schedule_reference_timestamp','meeting_timestamp','departure_timestamps')}
    times=data.get('individual_seconds');n=len(stationary)
    if (data.get('route_available') is False or data.get('status') in {'stationary_conflict','unsupported_geography','waiting_for_sources','waiting_for_gps','gps_changed_recalculating','traffic_route_unavailable','search_area_exhausted','no_common_path'} or not isinstance(times,(list,tuple)) or not n or len(times)!=n or any(type(t) not in (int,float) or not isfinite(t) or t<0 for t in times)):return {**data,'departure_statuses':[None]*n,'departure_delays_seconds':[None]*n}
    U=max(times);delays=[None if s else max(0.,U-t) for s,t in zip(stationary,times)]
    statuses=['stationary' if s else 'already_together' if data.get('status')=='co_located' else 'leave_now' if d<=60 else 'wait' for s,d in zip(stationary,delays)]
    out={**data,'departure_statuses':statuses,'departure_delays_seconds':[0 if x=='leave_now' or x=='already_together' else d for x,d in zip(statuses,delays)]}
    if U<=60 or data.get('status')=='co_located':return out
    now=now or datetime.now(timezone.utc);reference=now
    if previous and previous.get('individual_seconds')==times and previous.get('latitude')==data.get('latitude') and previous.get('longitude')==data.get('longitude'):
        try:
            p=datetime.fromisoformat(previous['schedule_reference_timestamp'])
            if 0<=(now-p).total_seconds()<300 and now<p+timedelta(seconds=min([U]+[d for d,s in zip(delays,statuses) if s=='wait'])):reference=p
        except (ValueError,TypeError,KeyError):pass
    out['schedule_reference_timestamp']=reference.isoformat();out['meeting_timestamp']=(reference+timedelta(seconds=U)).isoformat()
    out['departure_timestamps']=[(reference+timedelta(seconds=d)).isoformat() if s=='wait' else None for s,d in zip(statuses,delays)]
    return out


def publish(result,positions,mobile,proof,traffic=None):
    times=[0.]*len(positions);paths=[None]*len(positions);lengths=[0.]*len(positions)
    for i,r in zip(mobile,result.routes):times[i]=r.seconds;paths[i]=r.geojson;lengths[i]=r.meters/1000
    out={k:v for k,v in proof.items() if k not in ('frontier_scores','frontier_hints','target_frontier','target_frontier_tiles')}
    certified=bool(proof.get('within_tolerance'))
    status=('optimal_model' if (proof.get('conditional_gap_seconds') or 0.)<=1e-8 else 'within_tolerance') if certified else 'estimate'
    out.update(status=status,route_available=True,estimate=not certified,latitude=result.point[0],longitude=result.point[1],travel_seconds=result.seconds,
               individual_seconds=times,paths=paths,path_km=lengths,settled_phase1=result.settled_phase1,settled_phase2=result.settled_phase2,grid_cells=result.grid_cells)
    if traffic:
        reason=traffic.reason;out.update(traffic_reason=reason,traffic_data_incomplete=traffic.incomplete,traffic_requests=traffic.requests,
                traffic_lower_seconds=traffic.lower.seconds if traffic.lower else None,traffic_upper_seconds=traffic.upper.seconds if traffic.upper else None)
        if traffic.nominal and any(v and any(v.states.get(a)=='raster_green' for a in r.arcs) for v,r in zip(getattr(traffic,'nominal_views',()),result.routes)):
            out['traffic_green_nominal_individual_seconds']=times
        out['traffic_model_within_tolerance']=False
        if traffic.lower and traffic.upper:
            gap=max(0.,traffic.upper.seconds-traffic.lower.seconds);out['traffic_model_gap_seconds']=gap
            out['traffic_model_within_tolerance']=reason=='local_within_tolerance'
        if reason in TRAFFIC_ERRORS:out['status']=TRAFFIC_ERRORS[reason]
        elif reason=='time_limit':out['status']='estimate'
        elif traffic.incomplete:out['status']='traffic_data_incomplete'
        if traffic.incomplete or reason in TRAFFIC_ERRORS or reason=='time_limit':out.update(within_tolerance=False,estimate=True)
    return out
