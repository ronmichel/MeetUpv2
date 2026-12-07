import json
from pathlib import Path
from datetime import datetime,timezone,timedelta
import pytest
from custom_components.meetup.presentation import slot_settings,schedule,pending_data,UNASSIGNED,TRAFFIC_ERRORS

def test_draft_slots_and_schedule_does_not_keep_stale_timestamps():
    data=slot_settings({'sources':[],'source_count':3})
    assert data['sources']==[UNASSIGNED]*4 and data['source_count']==3
    previous=schedule({'individual_seconds':[120,10],'latitude':48.,'longitude':11.},[False,False])
    assert previous['meeting_timestamp']
    short=schedule({**previous,'individual_seconds':[20,10]},[False,False])
    assert 'meeting_timestamp' not in short and 'departure_timestamps' not in short
    assert pending_data('waiting_for_sources')['route_available'] is False

def test_enum_translations_cover_every_status():
    root=Path(__file__).resolve().parents[1]/'custom_components/meetup'
    expected=set(TRAFFIC_ERRORS.values())|{'optimal_model','within_tolerance','estimate','co_located','stationary_conflict','unsupported_geography','waiting_for_sources','waiting_for_gps','gps_changed_recalculating','waiting_for_osm_tiles','waiting_for_osm_budget','traffic_route_unavailable','search_area_exhausted','no_common_path','traffic_data_incomplete'}
    for path in (root/'strings.json',root/'translations/en.json',root/'translations/de.json'):
        sensor=json.loads(path.read_text())['entity']['sensor']
        assert set(sensor['meeting_status']['state'])==expected
        assert set(sensor['departure_status']['state'])=={'stationary','already_together','leave_now','wait'}
        assert set(sensor['position_quality']['state'])=={'good','low','unknown'}


@pytest.mark.parametrize('bad',[{'route_available':False},{'status':'waiting_for_gps'},{'status':'stationary_conflict'},{'individual_seconds':[120,-1]},{'individual_seconds':[120,True]},{'individual_seconds':[120,float('nan')]},{'individual_seconds':'bad'},{'individual_seconds':[120]}])
def test_legacy_invalid_departure_plan_clears_stale_state(bad):
    previous=schedule({'individual_seconds':[120,10],'route_available':True,'status':'optimal_model'},[False,False])
    result=schedule({**previous,**bad},[False,False],previous)
    assert result['departure_statuses']==[None,None]
    assert result['departure_delays_seconds']==[None,None]
    assert not {'meeting_timestamp','departure_timestamps','schedule_reference_timestamp'}&result.keys()


@pytest.mark.parametrize('delay,expected',[(59.999,'leave_now'),(60,'leave_now'),(60.001,'wait')])
def test_legacy_departure_threshold(delay,expected):
    now=datetime(2026,1,1,tzinfo=timezone.utc)
    result=schedule({'individual_seconds':[120+delay,120,0]},[False,False,True],now=now)
    assert result['departure_statuses']==['leave_now',expected,'stationary']
    assert result['departure_delays_seconds'][2] is None
    assert datetime.fromisoformat(result['meeting_timestamp'])==now+timedelta(seconds=120+delay)


def test_legacy_schedule_reuse_and_clock_rollback():
    now=datetime(2026,1,1,tzinfo=timezone.utc)
    data={'individual_seconds':[900,1500,1470,0],'latitude':48.,'longitude':11.}
    flags=[False,False,False,True]
    first=schedule(data,flags,now=now)
    assert first['departure_statuses']==['wait','leave_now','leave_now','stationary']
    assert first['departure_delays_seconds']==[600,0,0,None]
    assert schedule(data,flags,first,now+timedelta(seconds=30))['meeting_timestamp']==first['meeting_timestamp']
    assert schedule(data,flags,first,now-timedelta(seconds=1))['schedule_reference_timestamp']!=(first['schedule_reference_timestamp'])
    together=schedule({**first,'status':'co_located'},flags)
    assert together['departure_statuses']==['already_together']*3+['stationary']
    assert 'meeting_timestamp' not in together


def test_cleanup_frontier_ranking_not_published():
    from custom_components.meetup.presentation import publish
    from custom_components.meetup.solver import Result,Route
    result=Result((48.,11.),(Route(10.,()),),0,0,None)
    out=publish(result,[None],[0],{'frontier_scores':{(1,2):3.},'frontier_hints':{(1,2):4.},'target_frontier':(), 'target_frontier_tiles':()})
    assert not {'frontier_scores','frontier_hints','target_frontier','target_frontier_tiles'} & out.keys()
    json.dumps(out,allow_nan=False)


def test_time_limit_is_estimate_not_request_limit():
    from types import SimpleNamespace
    from custom_components.meetup.presentation import publish
    route=SimpleNamespace(seconds=20.,geojson={},meters=100.)
    result=SimpleNamespace(routes=(route,),point=(48.,11.),seconds=20.,settled_phase1=0,settled_phase2=0,grid_cells=None)
    traffic=SimpleNamespace(reason='time_limit',incomplete=True,requests=3,lower=None,upper=None,nominal=result,nominal_views=())
    out=publish(result,(None,),(0,),dict(within_tolerance=False),traffic)
    assert out['status']=='estimate' and out['traffic_reason']=='time_limit' and out['route_available'] and not out['within_tolerance']
    traffic.reason='refresh_limit'
    assert publish(result,(None,),(0,),dict(within_tolerance=False),traffic)['status']=='waiting_for_traffic_limit'
