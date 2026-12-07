"""Flight recorder contract: timing, cancellation, privacy and bounded storage."""
import asyncio,json,logging
from concurrent.futures import ThreadPoolExecutor
from contextvars import copy_context
from types import SimpleNamespace
import pytest
from custom_components.meetup import flightlog as f


@pytest.fixture
def clock(tmp_path,monkeypatch):
    monkeypatch.setattr(f,'_MEDIA',tmp_path/'absent'/'meetup'/'logs')
    now=[0.];monkeypatch.setattr(f,'monotonic',lambda:now[0])
    return now


def route():
    return SimpleNamespace(seconds=20.,point=(48.,11.))


def run(tmp_path,fn,**kw):
    return f.run_recorded(lambda:tmp_path,fn,**kw)


def reports(path):
    return [json.loads(p.read_text()) for p in path.glob('meetup-*.json')]


def test_fast_optimal_and_disabled_no_io(tmp_path,clock,monkeypatch):
    def forbidden(*args,**kwargs):pytest.fail('disabled or fast run performed disk I/O')
    monkeypatch.setattr(f,'_save',forbidden)
    def calculate():
        f.mark_route(route());clock[0]+=5
        f.mark_route(route(),optimal=True)
        return dict(route_available=True,within_tolerance=True)
    assert f.run_recorded(forbidden,calculate)['within_tolerance']
    assert f.run_recorded(forbidden,calculate,limits=(0.,0.),inputs=forbidden,details=forbidden)['within_tolerance']
    assert not f.active() and not reports(tmp_path)


@pytest.mark.parametrize('first,optimal,expected',[(20.,25.,['first_route_timeout']),
    (3.,50.,['optimal_route_timeout']),(2.,None,['not_optimal']),(None,None,['no_route','not_optimal'])])
def test_route_milestones_and_independent_triggers(tmp_path,clock,first,optimal,expected):
    def calculate():
        if first is not None:
            clock[0]=1.;f.mark_route(route(),static=True)
            clock[0]=first;f.mark_route(route())
        if optimal is not None:clock[0]=optimal;f.mark_route(route(),optimal=True)
        return dict(route_available=first is not None,within_tolerance=optimal is not None,status='estimate')
    result=run(tmp_path,calculate)
    report=reports(tmp_path)[0];meta=report['meta']
    assert meta['triggers']==expected and meta['first_route_seconds']==first and meta['optimal_seconds']==optimal
    assert report['final_result']['route_available']==result['route_available']
    assert meta['outcome']=='completed'


@pytest.mark.parametrize('elapsed,expected',[(3.,[]),(15.,['first_route_timeout']),(46.,['first_route_timeout','optimal_route_timeout'])])
def test_cancel_is_not_completed(tmp_path,clock,elapsed,expected):
    @f.traced('static_routing')
    def calculate():
        clock[0]=elapsed;raise asyncio.CancelledError('private token')
    with pytest.raises(asyncio.CancelledError):run(tmp_path,calculate)
    rows=reports(tmp_path)
    assert bool(rows)==bool(expected) and not f.active()
    if rows:
        meta=rows[0]['meta'];assert meta['triggers']==expected and meta['outcome']=='cancelled'
        assert meta['error']['active_step']=='static_routing' and meta['error']['type']=='CancelledError'
        assert 'private token' not in json.dumps(rows)


def test_error_and_secret_redaction(tmp_path,clock,caplog):
    token='secret-test-token'
    @f.traced('overpass')
    def calculate():
        f.record('request',host='example.org',url='https://user:pass@example.org/?key='+token,api_key=token,diagnostic=token)
        raise RuntimeError('https://user:pass@example.org/?key='+token)
    with caplog.at_level(logging.WARNING),pytest.raises(RuntimeError):
        run(tmp_path,calculate,secret=token,inputs=lambda:dict(tomtom_key=token,participants=[dict(point=(48.,11.),entity_id='person.a')]))
    report=reports(tmp_path)[0];text=json.dumps(report)
    for value in (token,'user:pass','tomtom_key','api_key'):assert value not in text and value not in caplog.text
    assert report['meta']['outcome']=='error' and report['meta']['error']['active_step']=='overpass'
    assert report['inputs']['participants'][0]['entity_id']=='person.a'
    assert sum('MeetUp flight log' in x.message for x in caplog.records)==1


def test_event_cap_includes_first_and_last_and_parallel_events(tmp_path,clock):
    def calculate():
        for i in range(2200):f.record('test',index=i)
        with ThreadPoolExecutor(max_workers=2) as pool:
            list(pool.map(lambda ctx:ctx.run(f.record,'parallel',index=2200),[copy_context(),copy_context()]))
        return dict(route_available=False)
    run(tmp_path,calculate)
    row=reports(tmp_path)[0];events=row['timeline']
    assert len(events)==2000 and row['meta']['dropped_events']==202
    assert events[0]['index']==0 and events[199]['index']==199
    assert events[-1]['kind']=='parallel' and events[-2]['kind']=='parallel'


def test_rotation_dedup_manual_and_disabled(tmp_path,clock):
    state={}
    def calculate():return dict(route_available=False,status='waiting_for_osm_tiles')
    for _ in range(3):run(tmp_path,calculate,state=state,identity='same')
    assert len(reports(tmp_path))==1
    run(tmp_path,calculate,state=state,identity='changed')
    assert len(reports(tmp_path))==2
    for _ in range(30):run(tmp_path,calculate,state=state,identity='changed',manual=True)
    assert len(reports(tmp_path))==25 and not list(tmp_path.glob('.flight-*'))
    run(tmp_path,calculate,state=state,identity='changed',manual=True,limits=(0.,0.))
    assert len(reports(tmp_path))==25


def test_write_failure_does_not_change_routing_result(tmp_path,clock,monkeypatch):
    def fail(*args):raise PermissionError('secret')
    monkeypatch.setattr(f,'_save',fail)
    result=dict(route_available=False)
    assert run(tmp_path,lambda:result) is result
    assert not f.active()


@pytest.mark.parametrize('status',['waiting_for_sources','waiting_for_gps','stationary_conflict'])
def test_normal_early_exit_is_not_logged(tmp_path,clock,status):
    run(tmp_path,lambda:dict(status=status,route_available=False))
    assert not reports(tmp_path)


def test_input_capture_and_details_error_are_best_effort(tmp_path,clock):
    from custom_components.meetup.proximity import Position
    snapshot=((Position((48.,11.),'walking',1.4,5.),), (False,))
    engine=SimpleNamespace(records={},map_span=42.,previous_point=(48.,11.))
    settings=dict(max_snap=100,tomtom_key='secret-key',overpass_url='https://private.example')
    inputs=f.capture_inputs(engine,settings,('person.a',),snapshot,False,False)
    assert inputs['settings']=={'max_snap':100}
    assert inputs['participants'][0]['point']==(48.,11.)
    def broken():raise OSError('secret-key')
    run(tmp_path,lambda:dict(route_available=False),inputs=lambda:inputs,details=broken)
    assert reports(tmp_path)[0]['meta']['details_unavailable']


def test_handled_errors_do_not_keep_exception_objects(tmp_path,clock):
    @f.traced('failed_solve')
    def bad():raise ValueError('private')
    @f.traced('outer')
    def calculate():
        try:bad()
        except ValueError:pass
        trace=f._TRACE.get()
        assert isinstance(trace.failure[0],int)
        return dict(route_available=False)
    run(tmp_path,calculate)
    assert reports(tmp_path)[0]['meta']['outcome']=='completed'


def test_unknown_provider_error_text_redacted():
    assert f.error_code('permission denied: private-password')=='[redacted]'
    assert f.error_code('incomplete_extract')=='incomplete_extract'
    assert f.error_code('http_503')=='http_503'


def test_map_proof_trace_contains_actual_bounds(tmp_path,clock):
    from test_core import xy,osm,src
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.bounds import OpenIndex,proof,snap_metadata
    from custom_components.meetup.tile_grid import Coverage,point_tile
    from custom_components.meetup.solver import solve
    a,b=xy(0),xy(100)
    n=compile_network(osm([a,b],[((1,2),{})]))
    sources=(src(n,a,'walking'),src(n,b,'walking'))
    result=solve(n,sources)
    coverage=Coverage(frozenset((point_tile(a),point_tile(b))))
    index=OpenIndex.build(n,coverage)
    def calculate():
        snap_metadata(n,index,sources,None,result,coverage,(10.,10.))
        proof(n,index,sources,None,result,coverage,(10.,10.),1.)
        return dict(route_available=True,within_tolerance=False)
    run(tmp_path,calculate)
    report=reports(tmp_path)[0]
    events=[e for e in report['timeline'] if e['kind']=='map_proof']
    assert len(events)==1
    assert 'conditional_lower_seconds' in events[0] and 'conditional_gap_seconds' in events[0] and 'outside_lower_seconds' in events[0]
