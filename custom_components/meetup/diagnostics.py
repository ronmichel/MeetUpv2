"""Strict diagnostic allowlist. No source IDs, coordinates, keys, URLs or paths."""
from math import isfinite
from .presentation import TRAFFIC_ERRORS,STATUS_OPTIONS

_NUMBERS=frozenset(('travel_seconds','lower_bound_seconds','conditional_lower_seconds','conditional_gap_seconds','optimality_gap_seconds','traffic_lower_seconds','traffic_upper_seconds','traffic_model_gap_seconds','traffic_verified_alternative_gap_seconds','traffic_requests','loaded_tiles','missing_tiles','search_area_km2','settled_phase1','settled_phase2','grid_cells','uncertainty_scenarios','uncertainty_solves','time_uncertainty_seconds','meeting_accuracy_m','grouped_route_gap_seconds','graph_outside_lower_seconds','outside_lower_seconds','optimal_time_uncertainty_seconds'))
_FLAGS=frozenset(('route_available','estimate','within_tolerance','conditional_map_within_tolerance','snap_covered','graph_outside_complete','target_snap_sealed','search_pending','clean','map_cache_expired','traffic_data_incomplete','traffic_model_within_tolerance','traffic_gps_recovery_assumed','gps_snapshot_superseded','position_assumption_uncertain','target_air_fallback','target_recovered','grouped_route_approximation','held_previous_point','outside_infinite','global_certified','traffic_map_deferred','map_deferred'))
_STATUS=frozenset(STATUS_OPTIONS)
_REASONS=set(TRAFFIC_ERRORS)|{'proof_stalled','sealed_unreachable_conditional','fixed_point_estimated','local_within_tolerance','unobserved_or_ambiguous_path','no_tile_progress','traffic_validation_limit','conditional_map_bound','traffic_map_bound','traffic_map_deferred','area_limit_or_no_frontier','connection_memory_limit','retained_route','map_step_limit','osm_unavailable','estimated','accuracy_unknown','incomplete_scenarios','nominal_mismatch','map_incomplete','position_assumption_uncertain','not_applicable','no_route','optimality_unproven','traffic_no_route','overpass_unavailable','overpass_cooldown','overpass_busy','response_limit','map_time_limit','overpass_query_error','conflicting_batch_element','incomplete_overpass_response','budget_ledger_error','request_budget','download_budget','meeting_not_exactly_on_graph','time_limit','scenario_limit','no_public_vehicle_snap','no_safe_walk_snap','no_target_snap','client_closed','traffic_strategy'}
_MAP_ISSUES=frozenset(('conflicting_node','conflicting_way','conflicting_relation','missing_node','destination_access_approximated','conditional_restriction_conservative','conditional_restriction_ignored','unsupported_restriction'))
_PBF_STATES=('ready','building','pending','disabled')
_SETTINGS=frozenset(('source_count','max_snap','car_gps_recovery_m','target_recovery_m','optimization_tolerance','max_area','refresh_seconds','movement_m','max_gps_age_seconds','cache_days','cache_max_mib','max_response_mib','overpass_requests','overpass_mib','traffic_zoom','traffic_ttl','traffic_vector_limit','traffic_raster_limit','traffic_reset_day','traffic_refresh_stationary','traffic_geometry_cache_mib','slow_log_seconds'))


def _number(value):
    try:return type(value) in (int,float) and isfinite(value)
    except OverflowError:return False


def pbf_status(engine,configured):
    if not configured:return 'disabled'
    index=engine.provider.pbf if engine is not None else None
    if index is None:return 'pending'
    try:return index.status()
    except (OSError,ValueError):return 'pending'


def safe_result(data):
    data=data if isinstance(data,dict) else {}
    out={k:v for k,v in data.items() if k in _NUMBERS and (v is None or _number(v)) or k in _FLAGS and type(v) is bool}
    for key in ('status','traffic_reason','map_reason','uncertainty_status','optimal_uncertainty_status','reason'):
        value=data.get(key)
        if isinstance(value,str) and value in (_STATUS if key=='status' else _REASONS):out[key]=value
    issues=data.get('map_issues')
    if isinstance(issues,(list,tuple)):
        known=sorted({x for x in issues if isinstance(x,str) and x in _MAP_ISSUES})
        if known:out['map_issues']=known
    scope=data.get('proof_scope')
    if scope in ('physical_lower_only','conditional_stable_snap_full_way','conditional_stable_snap_restriction_model','conditional_stable_snap_traffic','conditional_stable_snap_traffic_restriction_model','traffic_gps_recovery_assumed'):out['proof_scope']=scope
    for key in ('individual_seconds','traffic_green_nominal_individual_seconds'):
        v=data.get(key)
        if isinstance(v,(list,tuple)) and len(v)<=4 and all(_number(x) for x in v):out[key]=list(v)
    return out


def acquisition_details(engine):
    provider=getattr(engine,'provider',None);pool=getattr(provider,'overpass',None);disk=getattr(provider,'disk',None)
    return {'cached_tiles':sum(1 for _ in disk.root.glob('*.json.gz')) if disk is not None else 0,'overpass_attempts':pool.recent_attempts() if hasattr(pool,'recent_attempts') else []}


async def async_get_config_entry_diagnostics(hass,entry):
    coordinator=entry.runtime_data;settings=coordinator.settings
    config={k:v for k,v in settings.items() if k in _SETTINGS and (_number(v) or type(v) is bool)}
    strategy=settings.get('traffic_strategy')
    if strategy in ('vector','hybrid','raster_first','raster'):config['traffic_strategy']=strategy
    config['local_pbf_configured']=bool(settings.get('pbf_path'))
    config['traffic_key_configured']=bool(settings.get('tomtom_key'))
    engine=getattr(coordinator,'_engine',None)
    configured=config['local_pbf_configured']
    state=await hass.async_add_executor_job(pbf_status,engine,configured) if configured and engine is not None else pbf_status(None,configured)
    details=await hass.async_add_executor_job(acquisition_details,engine) if engine is not None else acquisition_details(None)
    return {'configuration':config,'result':safe_result(coordinator.data),'pbf_status':state,**details}
