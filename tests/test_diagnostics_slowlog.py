import asyncio,json,logging
from types import SimpleNamespace
import pytest
from custom_components.meetup import slowlog
from custom_components.meetup.diagnostics import safe_result,async_get_config_entry_diagnostics


def test_diagnostics_allowlist_never_exports_sensitive_fields():
    secret='https://private.example/?key=secret-test-token'
    raw=dict(status='estimate',traffic_reason=secret,map_reason='overpass_unavailable',travel_seconds=12.3,latitude=48.,longitude=11.,individual_seconds=[4.,12.3],paths=[secret],source_points=[(48.,11.)],source_entity_id='person.private',gps_stale_sources=['person.private'],map_issues=[secret],lower_bound_seconds=float('inf'),estimate=True,conditional_gap_seconds=2.,unexpected=secret)
    settings=dict(source_count=2,slow_log_seconds=30,traffic_strategy='vector',tomtom_key=secret,pbf_path='/private/test.pbf',pbf_coverage='/private/area.poly',overpass_url=secret,sources=['person.private'],pbf_index_dir='/private')
    entry=SimpleNamespace(runtime_data=SimpleNamespace(settings=settings,data=raw))
    report=asyncio.run(async_get_config_entry_diagnostics(None,entry))
    assert report['pbf_status']=='pending'
    assert report['result']==dict(status='estimate',map_reason='overpass_unavailable',travel_seconds=12.3,individual_seconds=[4.,12.3],estimate=True,conditional_gap_seconds=2.)
    assert report['configuration']==dict(source_count=2,slow_log_seconds=30,traffic_strategy='vector',local_pbf_configured=True,traffic_key_configured=True)
    text=json.dumps(report,allow_nan=False)
    for value in (secret,'person.private','/private','latitude','longitude','source_points'):assert value not in text
    assert safe_result({'status':secret,'travel_seconds':secret,'individual_seconds':[secret],'route_available':'yes'})=={}


def test_fast_and_disabled_run_never_resolve_log_path(tmp_path,monkeypatch):
    def forbidden():raise AssertionError('resolved log path for fast run')
    result={'status':'estimate'}
    assert slowlog.run_logged(forbidden,lambda:result,threshold=30.) is result
    assert slowlog.run_logged(forbidden,lambda:result,threshold=0.,pbf_state=forbidden) is result
    assert slowlog.run_logged(forbidden,lambda:result,threshold=30.,pbf_state=forbidden) is result
    assert slowlog._TRACE.get() is None


def test_slowlog_records_phase_totals_and_rotates_atomically(tmp_path,monkeypatch):
    monkeypatch.setattr(slowlog,'_MEDIA',tmp_path/'absent'/'meetup'/'slow-logs')
    clock=[0.]
    monkeypatch.setattr(slowlog,'monotonic',lambda:clock[0])
    directory=tmp_path/'logs'
    def calculate():
        slowlog.mark('static_routing');clock[0]+=12
        slowlog.mark('traffic_fetch');clock[0]+=20
        slowlog.mark('static_routing');clock[0]+=1
        return {'status':'estimate','travel_seconds':42,'traffic_requests':1,'conditional_gap_seconds':3,'latitude':48.,'reason':'secret-url'}
    for _ in range(22):assert slowlog.run_logged(lambda:directory,calculate)['travel_seconds']==42
    logs=list(directory.glob('meetup-slow-*.json'));assert len(logs)==20
    assert not list(directory.glob('.slow-*'))
    report=json.loads(logs[0].read_text())
    assert report['elapsed_seconds']==33. and report['phases']['static_routing']=={'seconds':13.,'calls':2}
    assert report['phases']['traffic_fetch']['seconds']==20.
    assert report['result']==dict(status='estimate',travel_seconds=42,traffic_requests=1,conditional_gap_seconds=3)
    assert 'secret-url' not in logs[0].read_text()
    assert slowlog._TRACE.get() is None


def test_failed_log_write_and_routing_error_do_not_leak_or_mask(tmp_path,monkeypatch,caplog):
    monkeypatch.setattr(slowlog,'_MEDIA',tmp_path/'absent'/'meetup'/'slow-logs')
    clock=[0.];monkeypatch.setattr(slowlog,'monotonic',lambda:clock[0])
    def denied(*a):raise PermissionError('https://secret.example')
    monkeypatch.setattr(slowlog,'_save',denied)
    def calculate():
        clock[0]+=31
        raise RuntimeError('private-token')
    with caplog.at_level(logging.WARNING):
        with pytest.raises(RuntimeError,match='private-token'):slowlog.run_logged(lambda:tmp_path,calculate)
    assert 'private-token' not in caplog.text and 'secret.example' not in caplog.text
    assert slowlog._TRACE.get() is None


def test_media_failure_uses_config_fallback(tmp_path,monkeypatch):
    media=tmp_path/'media';media.mkdir()
    monkeypatch.setattr(slowlog,'_MEDIA',media/'meetup'/'slow-logs')
    clock=[0.];monkeypatch.setattr(slowlog,'monotonic',lambda:clock[0])
    saved=[]
    def save(path,report):
        if path==slowlog._MEDIA:raise PermissionError
        saved.append(path)
    monkeypatch.setattr(slowlog,'_save',save)
    def calculate():clock[0]+=31;return {}
    slowlog.run_logged(lambda:tmp_path/'fallback',calculate)
    assert saved==[tmp_path/'fallback']


@pytest.mark.parametrize('reason',['no_public_vehicle_snap','no_safe_walk_snap','no_target_snap','client_closed','traffic_strategy'])
def test_diagnostics_known_reasons_and_map_issues(reason):
    report=safe_result({'map_reason':reason,'traffic_reason':reason,'reason':reason,'map_issues':['missing_node','conflicting_way','missing_node','https://secret.example',{'latitude':48.}]})
    assert report==dict(map_reason=reason,traffic_reason=reason,reason=reason,map_issues=['conflicting_way','missing_node'])


def test_pbf_status_live_diagnostics_and_slowlog(tmp_path,monkeypatch):
    from custom_components.meetup.pbf import PBFIndex
    from custom_components.meetup.diagnostics import pbf_status
    index=PBFIndex.__new__(PBFIndex);index.index=tmp_path/'private.sqlite'
    engine=SimpleNamespace(provider=SimpleNamespace(pbf=index))
    assert pbf_status(engine,False)=='disabled'
    assert pbf_status(None,True)=='pending'
    assert pbf_status(engine,True)=='pending'
    key=str(index.index.resolve())
    with index._lock:index._building.add(key)
    try:assert pbf_status(engine,True)=='building'
    finally:
        with index._lock:index._building.discard(key)
    index.ready=lambda:True
    assert pbf_status(engine,True)=='ready'
    entry=SimpleNamespace(runtime_data=SimpleNamespace(_engine=engine,settings={'pbf_path':'/secret'},data={}))
    async def executor(fn,*args):return fn(*args)
    assert asyncio.run(async_get_config_entry_diagnostics(SimpleNamespace(async_add_executor_job=executor),entry))['pbf_status']=='ready'
    monkeypatch.setattr(slowlog,'_MEDIA',tmp_path/'absent'/'meetup'/'slow-logs')
    clock=[0.];monkeypatch.setattr(slowlog,'monotonic',lambda:clock[0])
    def calculate():clock[0]+=31;return {'map_issues':['missing_node','/secret']}
    directory=tmp_path/'logs'
    slowlog.run_logged(lambda:directory,calculate,pbf_state=lambda:pbf_status(engine,True))
    report=json.loads(next(directory.glob('*.json')).read_text())
    assert report['pbf_status']=='ready' and report['result']['map_issues']==['missing_node']
    assert 'private.sqlite' not in json.dumps(report) and '/secret' not in json.dumps(report)
    index.ready=lambda:(_ for _ in ()).throw(FileNotFoundError('/secret'))
    assert pbf_status(engine,True)=='pending'


def test_fast_blocked_calculation_logs_without_spam(tmp_path,monkeypatch,caplog):
    monkeypatch.setattr(slowlog,'_MEDIA',tmp_path/'absent'/'meetup'/'slow-logs')
    clock=[100.]
    monkeypatch.setattr(slowlog,'monotonic',lambda:clock[0])
    state={};directory=tmp_path/'logs'
    result=dict(status='waiting_for_osm_budget',route_available=False,search_pending=True,map_reason='request_budget',overpass_requests_used=24,overpass_request_limit=24)
    def calculate():
        clock[0]+=.2;return result
    for _ in range(3):slowlog.run_logged(lambda:directory,calculate,threshold=30.,failure_state=state)
    logs=list(directory.glob('*.json'))
    assert len(logs)==1
    report=json.loads(logs[0].read_text())
    assert report['outcome']=='blocked' and report['elapsed_seconds']<1.
    assert report['result']==result
    assert 'route_available=False' in caplog.text
    result.update(map_reason='download_budget')
    slowlog.run_logged(lambda:directory,calculate,failure_state=state)
    assert len(list(directory.glob('*.json')))==2
    clock[0]+=301
    slowlog.run_logged(lambda:directory,calculate,failure_state=state)
    assert len(list(directory.glob('*.json')))==3
    slowlog.run_logged(lambda:directory,lambda:dict(route_available=True),failure_state=state)
    assert not state
