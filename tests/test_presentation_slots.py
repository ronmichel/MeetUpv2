import json
from pathlib import Path
from datetime import datetime,timezone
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
    expected=set(TRAFFIC_ERRORS.values())|{'optimal_model','within_tolerance','estimate','co_located','stationary_conflict','unsupported_geography','waiting_for_sources','waiting_for_gps','gps_changed_recalculating','waiting_for_osm_tiles','waiting_for_osm_budget','map_data_conflict','traffic_route_unavailable','search_area_exhausted','no_common_path','traffic_data_incomplete'}
    for path in (root/'strings.json',root/'translations/en.json',root/'translations/de.json'):
        sensor=json.loads(path.read_text())['entity']['sensor']
        assert set(sensor['meeting_status']['state'])==expected
        assert set(sensor['departure_status']['state'])=={'stationary','already_together','leave_now','wait'}
        assert set(sensor['position_quality']['state'])=={'good','low','unknown'}
