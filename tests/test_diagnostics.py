import asyncio,json
from types import SimpleNamespace
import pytest
from custom_components.meetup.diagnostics import safe_result,async_get_config_entry_diagnostics


def test_diagnostics_allowlist_never_exports_sensitive_fields():
    secret='https://private.example/?key=secret-test-token'
    raw=dict(status='estimate',traffic_reason=secret,map_reason='overpass_unavailable',travel_seconds=12.3,latitude=48.,longitude=11.,individual_seconds=[4.,12.3],paths=[secret],source_points=[(48.,11.)],source_entity_id='person.private',gps_stale_sources=['person.private'],map_issues=[secret],lower_bound_seconds=float('inf'),estimate=True,conditional_gap_seconds=2.,unexpected=secret)
    settings=dict(source_count=2,log_first_route_seconds=15,log_optimal_route_seconds=45,traffic_strategy='vector',tomtom_key=secret,pbf_path='/private/test.pbf',overpass_url=secret,sources=['person.private'],pbf_index_dir='/private')
    entry=SimpleNamespace(runtime_data=SimpleNamespace(settings=settings,data=raw))
    report=asyncio.run(async_get_config_entry_diagnostics(None,entry))
    assert report['pbf_status']=='pending'
    assert report['result']==dict(status='estimate',map_reason='overpass_unavailable',travel_seconds=12.3,individual_seconds=[4.,12.3],estimate=True,conditional_gap_seconds=2.)
    assert report['configuration']==dict(source_count=2,log_first_route_seconds=15,log_optimal_route_seconds=45,traffic_strategy='vector',local_pbf_configured=True,traffic_key_configured=True)
    text=json.dumps(report,allow_nan=False)
    for value in (secret,'person.private','/private','latitude','longitude','source_points'):assert value not in text
    assert safe_result({'status':secret,'travel_seconds':secret,'individual_seconds':[secret],'route_available':'yes'})=={}


@pytest.mark.parametrize('reason',['no_public_vehicle_snap','no_safe_walk_snap','no_target_snap','client_closed','traffic_strategy'])
def test_diagnostics_known_reasons_and_map_issues(reason):
    report=safe_result({'map_reason':reason,'traffic_reason':reason,'reason':reason,'map_issues':['missing_node','conflicting_way','missing_node','https://secret.example',{'latitude':48.}]})
    assert report==dict(map_reason=reason,traffic_reason=reason,reason=reason,map_issues=['conflicting_way','missing_node'])


def test_pbf_status_live_diagnostics(tmp_path,monkeypatch):
    from custom_components.meetup.pbf import PBFIndex
    from custom_components.meetup.diagnostics import pbf_status
    index=PBFIndex.__new__(PBFIndex);index.index=tmp_path/'private.sqlite'
    engine=SimpleNamespace(provider=SimpleNamespace(pbf=index))
    assert pbf_status(None,False)=='disabled'
    assert pbf_status(engine,False)=='pending'
    assert pbf_status(None,True)=='pending'
    assert pbf_status(engine,True)=='pending'
    key=str(index.index.resolve())
    with index._lock:index._building.add(key)
    try:assert pbf_status(engine,True)=='building'
    finally:
        with index._lock:index._building.discard(key)
    index.ready=lambda:True
    assert pbf_status(engine,True)==pbf_status(engine,False)=='ready'
    entry=SimpleNamespace(runtime_data=SimpleNamespace(_engine=engine,settings={'pbf_path':'/secret'},data={}))
    async def executor(fn,*args):return fn(*args)
    assert asyncio.run(async_get_config_entry_diagnostics(SimpleNamespace(async_add_executor_job=executor),entry))['pbf_status']=='ready'
    index.ready=lambda:(_ for _ in ()).throw(FileNotFoundError('/secret'))
    assert pbf_status(engine,True)=='pending'
