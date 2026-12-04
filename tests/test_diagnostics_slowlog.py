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
    assert report['result']==dict(status='estimate',map_reason='overpass_unavailable',travel_seconds=12.3,individual_seconds=[4.,12.3],estimate=True,conditional_gap_seconds=2.)
    assert report['configuration']==dict(source_count=2,slow_log_seconds=30,traffic_strategy='vector',local_pbf_configured=True,traffic_key_configured=True)
    text=json.dumps(report,allow_nan=False)
    for value in (secret,'person.private','/private','latitude','longitude','source_points'):assert value not in text
    assert safe_result({'status':secret,'travel_seconds':secret,'individual_seconds':[secret],'route_available':'yes'})=={}


def test_fast_and_disabled_run_never_resolve_log_path(tmp_path,monkeypatch):
    def forbidden():raise AssertionError('resolved log path for fast run')
    result={'status':'estimate'}
    assert slowlog.run_logged(forbidden,lambda:result,threshold=30.) is result
    assert slowlog.run_logged(forbidden,lambda:result,threshold=0.) is result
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
