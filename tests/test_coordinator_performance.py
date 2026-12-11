"""Offline lifecycle/performance contract, without requiring Home Assistant."""
import asyncio,importlib.util,sys
from pathlib import Path
from threading import RLock
from time import monotonic,perf_counter
from types import ModuleType,SimpleNamespace

from custom_components.meetup.proximity import Position
from test_core import xy


def load_coordinator(monkeypatch):
    # Load the actual coordinator with only the HA base classes stubbed.
    modules={}
    for name in ('homeassistant','homeassistant.helpers','homeassistant.helpers.update_coordinator','homeassistant.helpers.event','homeassistant.core'):
        modules[name]=ModuleType(name);monkeypatch.setitem(sys.modules,name,modules[name])
    uc=modules['homeassistant.helpers.update_coordinator']
    uc.DataUpdateCoordinator=object;uc.UpdateFailed=RuntimeError
    modules['homeassistant.helpers.event'].async_track_state_change_event=lambda *a:None
    modules['homeassistant.core'].callback=lambda fn:fn
    path=Path(__file__).resolve().parents[1]/'custom_components/meetup/coordinator.py'
    spec=importlib.util.spec_from_file_location('custom_components.meetup._offline_coordinator',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def test_stationary_shortcut_and_jitter_without_executor(monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    snapshot=((Position(xy(0),'car',1.4,5.),Position(xy(100),'taxi',1.4,5.)),(True,True))
    c._last_input=snapshot;c._last_calculated=monotonic();c._generation=0;c._closed=False;c.slots=('a','b');c.count=2
    c._engine_lock=RLock();c.settings={'movement_m':5.,'traffic_refresh_stationary':False}
    c.data=dict(route_available=True,search_pending=False,travel_seconds=100.,individual_seconds=[100.,80.],latitude=48.,longitude=11.)
    calls=[]
    async def executor(fn,*args):
        calls.append(fn.__name__);return fn(*args)
    def forbidden(*args,**kw):raise AssertionError('unexpected routing or traffic acquisition')
    c._engine=SimpleNamespace(calculate=forbidden,map_current=lambda:True)
    c.hass=SimpleNamespace(async_add_executor_job=executor,async_create_task=forbidden)
    c.snapshot=lambda:((Position(xy(1),'car',1.4,5.),snapshot[0][1]),snapshot[1])
    c._source_changed(None)
    async def run():
        start=perf_counter();data=await c._async_update_data();elapsed=perf_counter()-start
        assert data['travel_seconds']==100. and not calls
        print(f'stationary_shortcut_ms={elapsed*1000:.3f}')
        c._last_calculated-=61
        data=await c._async_update_data()
        assert data['travel_seconds']==100. and calls==['check_map']
    asyncio.run(run())


def test_dynamic_slots_invalidate_before_publishing_and_preserve_preferences(monkeypatch):
    from custom_components.meetup.presentation import slot_settings,UNASSIGNED
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    settings=slot_settings(dict(sources=['person.a','person.b','person.c','person.d'],source_count=2,modes=['walking','car','taxi','stationary'],speeds=[5,4,3,2],traffic=[False,True,True,False]))
    c.entry=SimpleNamespace(data=settings,options={},entry_id='entry')
    c.settings=settings;c.slots=tuple(settings['sources']);c.count=2;c.modes=tuple(settings['modes']);c.speeds=tuple(settings['speeds']);c.traffic=tuple(settings['traffic'])
    c.data={'route_available':True,'paths':['old a','old b'],'individual_seconds':[1,2]}
    c._last_input='old';c._generation=0;c._event=module.Event();c._closed=False;c._engine=object()
    events=[]
    c.bind_sources=lambda:events.append('bind')
    c.sync_visibility=lambda:events.append('visibility')
    def publish(data):
        assert c.count in (2,4)
        assert not data['route_available'] and 'paths' not in data and 'individual_seconds' not in data
        c.data=data;events.append('publish')
    c.async_set_updated_data=publish
    async def refresh():events.append('refresh')
    c.async_request_refresh=refresh
    def persist(entry,options):entry.options=options;events.append('persist')
    c.hass=SimpleNamespace(config_entries=SimpleNamespace(async_update_entry=persist))
    async def run():
        await c.update_count(4)
        assert c.count==4 and c.modes[2:] == ('taxi','stationary') and c.speeds[2:]==(3,2)
        assert events==['publish','bind','visibility','persist','refresh']
        await c.update_count(2);await c.update_count(4)
        assert c.traffic[2] and c.slots[3]=='person.d'
        await c.update_slot('sources',2,UNASSIGNED)
        assert c.data['status']=='waiting_for_sources'
        assert c._last_input is None
        await c.update_slot('modes',0,'taxi')
        assert c.modes[0]=='taxi' and not c.data['route_available']
    asyncio.run(run())


def test_gps_age_zone_and_draft_snapshot(monkeypatch):
    from datetime import datetime,timezone,timedelta
    from custom_components.meetup.presentation import UNASSIGNED
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    old=datetime.now(timezone.utc)-timedelta(seconds=100)
    states={k:SimpleNamespace(state='home',attributes={'latitude':48.,'longitude':11.,'gps_accuracy':5},last_updated=old,last_reported=old) for k in ('person.a','zone.home')}
    c.hass=SimpleNamespace(states=SimpleNamespace(get=states.get))
    c.count=2;c.slots=('person.a','zone.home',UNASSIGNED,UNASSIGNED);c.modes=('walking',)*4;c.speeds=(5.,)*4;c.traffic=(False,)*4
    c.settings={'max_gps_age_seconds':60}
    assert c.source_position(0) is not None and c.source_position(0,check_age=True) is None
    states['person.a'].last_reported=None
    assert c.source_position(0,check_age=True) is None
    states['person.a'].last_updated=datetime.now(timezone.utc)
    assert c.source_position(0,check_age=True) is not None
    states['person.a'].last_updated=old
    assert c.source_position(1,check_age=True).stationary
    assert c.snapshot() is None and c.waiting()['gps_stale_sources']==['person.a']
    c.settings['max_gps_age_seconds']=0
    assert len(c.snapshot()[0])==2
    c.slots=(UNASSIGNED,*c.slots[1:])
    assert c.snapshot() is None and c.waiting()['status']=='waiting_for_sources'


def test_old_refresh_cannot_publish_after_mode_change(monkeypatch):
    from custom_components.meetup.presentation import slot_settings
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    settings=slot_settings(dict(sources=['person.a','person.b'],source_count=2))
    c.settings=settings;c.slots=tuple(settings['sources']);c.count=2;c.modes=tuple(settings['modes']);c.speeds=tuple(settings['speeds']);c.traffic=tuple(settings['traffic'])
    c._last_input=None;c._generation=0;c._event=module.Event();c._closed=False;c._engine_lock=RLock()
    c.data={'route_available':True,'paths':['old','old']}
    c.snapshot=lambda:((Position(xy(0),c.modes[0],1.4,5.),Position(xy(100),c.modes[1],1.4,5.)),c.traffic[:c.count])
    c.async_set_updated_data=lambda data:setattr(c,'data',data)
    c._engine=SimpleNamespace(calculate=lambda *a,**kw:{'route_available':True,'paths':['old','old']})
    async def executor(fn,*args):
        data=fn(*args)
        c.apply_slots({**settings,'modes':['car','walking','walking','walking']})
        return data
    c.hass=SimpleNamespace(async_add_executor_job=executor)
    data=asyncio.run(c._async_update_data())
    assert c.modes[0]=='car' and data is c.data and not data['route_available'] and 'paths' not in data


def test_registry_hides_only_inactive_slots_and_preserves_user_choice(monkeypatch):
    module=load_coordinator(monkeypatch)
    from enum import StrEnum
    class Hider(StrEnum):
        INTEGRATION='integration'
        USER='user'
    rows=[SimpleNamespace(platform='meetup',unique_id=f'entry_path_{i}',entity_id=f'sensor.path_{i}',hidden_by=None) for i in range(1,5)]
    rows[1].hidden_by=Hider.USER
    def update(entity_id,hidden_by):
        next(r for r in rows if r.entity_id==entity_id).hidden_by=hidden_by
    registry=SimpleNamespace(async_update_entity=update)
    er=ModuleType('homeassistant.helpers.entity_registry')
    er.RegistryEntryHider=Hider;er.async_get=lambda hass:registry;er.async_entries_for_config_entry=lambda r,e:rows
    monkeypatch.setitem(sys.modules,er.__name__,er)
    monkeypatch.setattr(sys.modules['homeassistant.helpers'],'entity_registry',er,raising=False)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    c.hass=object();c.entry=SimpleNamespace(entry_id='entry');c.count=2
    c.sync_visibility()
    assert [r.hidden_by for r in rows]==[None,Hider.USER,Hider.INTEGRATION,Hider.INTEGRATION]
    c.count=4;c.sync_visibility()
    assert [r.hidden_by for r in rows]==[None,Hider.USER,None,None]


def test_source_tracker_is_live_without_routing_and_rebinds(monkeypatch):
    module=load_coordinator(monkeypatch)
    from datetime import datetime,timezone
    from custom_components.meetup.presentation import UNASSIGNED
    class CoordinatorEntity:
        def __init__(self,c):self.coordinator=c;self.removers=[];self.writes=0
        @property
        def available(self):return False
        async def async_added_to_hass(self):pass
        def async_on_remove(self,fn):self.removers.append(fn)
        def async_write_ha_state(self):self.writes+=1
        def _handle_coordinator_update(self):self.async_write_ha_state()
    sys.modules['homeassistant.helpers.update_coordinator'].CoordinatorEntity=CoordinatorEntity
    listeners={}
    def track(hass,sources,callback):
        key=sources[0];listeners[key]=callback
        return lambda:listeners.pop(key,None)
    sys.modules['homeassistant.helpers.event'].async_track_state_change_event=track
    names={
        'homeassistant.components':{},
        'homeassistant.components.sensor':{'SensorEntity':type('SensorEntity',(),{}),'SensorDeviceClass':SimpleNamespace(ENUM='enum',TIMESTAMP='timestamp',DURATION='duration')},
        'homeassistant.components.select':{'SelectEntity':type('SelectEntity',(),{})},
        'homeassistant.components.number':{'NumberEntity':type('NumberEntity',(),{})},
        'homeassistant.components.switch':{'SwitchEntity':type('SwitchEntity',(),{})},
        'homeassistant.components.device_tracker':{},
        'homeassistant.components.device_tracker.config_entry':{'TrackerEntity':type('TrackerEntity',(),{})},
        'homeassistant.components.device_tracker.const':{'SourceType':SimpleNamespace(GPS='gps')},
        'homeassistant.const':{'UnitOfTime':SimpleNamespace(SECONDS='s'),'UnitOfLength':SimpleNamespace(METERS='m',KILOMETERS='km'),'UnitOfSpeed':SimpleNamespace(KILOMETERS_PER_HOUR='km/h'),'MATCH_ALL':'*'},
        'homeassistant.helpers.device_registry':{'DeviceInfo':dict},
        'homeassistant.helpers.entity_registry':{},
    }
    for name,attrs in names.items():
        m=ModuleType(name);m.__dict__.update(attrs);monkeypatch.setitem(sys.modules,name,m)
    monkeypatch.setattr(sys.modules['homeassistant.helpers'],'entity_registry',sys.modules['homeassistant.helpers.entity_registry'],raising=False)
    path=Path(__file__).resolve().parents[1]/'custom_components/meetup/entities.py'
    spec=importlib.util.spec_from_file_location('custom_components.meetup._offline_entities',path)
    entities=importlib.util.module_from_spec(spec);spec.loader.exec_module(entities)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    stamp=datetime.now(timezone.utc)
    def state(name,lat,picture):return SimpleNamespace(state='home',name=name,attributes={'latitude':lat,'longitude':11.,'gps_accuracy':5,'entity_picture':picture},last_updated=stamp,last_reported=stamp)
    states={'person.a':state('A',48.,'/a.png'),'person.b':state('B',49.,'/b.png')}
    c.entry=SimpleNamespace(entry_id='entry');c.hass=SimpleNamespace(states=SimpleNamespace(get=states.get))
    c.count=2;c.slots=('person.a','person.b',UNASSIGNED,UNASSIGNED);c.modes=('walking','car','taxi','stationary');c.speeds=(5.,)*4;c.settings={}
    c.data={'status':'waiting_for_gps','route_available':False}
    tracker=entities.Location(c,0);tracker.hass=c.hass
    asyncio.run(tracker.async_added_to_hass())
    assert tracker.available and tracker.latitude==48. and tracker.entity_picture=='/a.png'
    assert tracker.name=='Coordinate source A' and tracker.icon=='mdi:walk'
    metrics=[e for e in entities.sensors(c) if e.i==0]
    controls=[entities.SlotSelect(c,0,'sources'),entities.SlotSelect(c,0,'modes'),entities.SpeedNumber(c,0),entities.TrafficSwitch(c,0),tracker]
    all_slots=metrics+controls
    ids=[e.entity_id for e in all_slots]
    uids=[e._attr_unique_id for e in all_slots]
    assert all(x.split('.')[1].startswith('meetup_') and x.endswith('_1') for x in ids)
    assert {x.split('.')[0] for x in ids}=={'sensor','select','number','switch','device_tracker'}
    delay=next(e for e in metrics if e.entity_id=='sensor.meetup_departure_delay_1')
    assert delay.name=='Departure delay A'
    assert entities.SlotSelect(c,2,'sources').name=='Coordinate source 3'
    states['person.a']=state('A',48.001,'/new.png')
    listeners['person.a'](None)
    assert tracker.latitude==48.001 and tracker.entity_picture=='/new.png' and tracker.writes==1
    uid=tracker._attr_unique_id
    c.slots=('person.b','person.a',UNASSIGNED,UNASSIGNED)
    tracker._handle_coordinator_update()
    assert set(listeners)=={'person.b'} and tracker.latitude==49. and tracker.name.endswith('B')
    assert tracker._attr_unique_id==uid
    assert delay.name=='Departure delay B'
    assert [e.entity_id for e in all_slots]==ids
    assert [e._attr_unique_id for e in all_slots]==uids
    assert all(e.name.endswith(' B') for e in all_slots)
    for fn in tracker.removers:fn()
    assert not listeners
    states['person.c']=state('C',50.,'/c.png')
    for key,value in states.items():value.entity_id=key;value.domain='person'
    c.slots=('person.a','person.b','person.c',UNASSIGNED)
    c.hass.states.async_all=lambda:list(states.values())
    entities.er.async_get=lambda hass:SimpleNamespace(async_get=lambda key:None)
    source=entities.SlotSelect(c,0,'sources')
    assert 'person.c' in source.options and 'person.b' not in source.options
    c.count=3
    assert 'person.c' not in source.options


def test_stationary_incomplete_traffic_resumes_acquisition(monkeypatch):
    # Reuse the lightweight HA fixture without an actual HTTP client.
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    snap=((Position(xy(0),'car',1.4,5.),Position(xy(100),'taxi',1.4,5.)),(True,True))
    c._last_input=snap;c._last_calculated=monotonic();c._generation=0;c._closed=False;c.slots=('a','b');c.count=2
    c._engine_lock=RLock();c.settings={'traffic_refresh_stationary':False}
    c.snapshot=lambda:snap
    calls=[]
    def calculate(*args,**kw):
        calls.append(kw['traffic_cache_only'])
        return dict(route_available=True,search_pending=False,travel_seconds=100.,individual_seconds=[100.,80.],latitude=48.,longitude=11.)
    async def executor(fn,*args):return fn(*args)
    c.hass=SimpleNamespace(async_add_executor_job=executor)
    c._engine=SimpleNamespace(calculate=calculate)
    async def run():
        for reason,incomplete in [('local_within_tolerance',True),('refresh_limit',False),('cache_only',False),('backoff',False)]:
            c.data=dict(route_available=True,search_pending=False,traffic_reason=reason,traffic_data_incomplete=incomplete)
            await c._async_update_data()
        assert calls==[False]*4
    asyncio.run(run())


def test_active_slot_claims_inactive_source_without_losing_preferences(monkeypatch):
    from custom_components.meetup.presentation import slot_settings,UNASSIGNED
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    settings=slot_settings(dict(sources=['person.a','person.b','person.c','person.d'],source_count=2,modes=['walking','car','taxi','stationary'],speeds=[5,4,3,2],traffic=[False,True,True,False]))
    c.entry=SimpleNamespace(data=settings,options={},entry_id='entry')
    c.settings=settings;c.slots=tuple(settings['sources']);c.count=2;c.modes=tuple(settings['modes']);c.speeds=tuple(settings['speeds']);c.traffic=tuple(settings['traffic'])
    c._last_input=None;c._generation=0;c._event=module.Event();c._closed=False
    c.bind_sources=lambda:None;c.sync_visibility=lambda:None
    c.async_set_updated_data=lambda data:setattr(c,'data',data)
    async def refresh():pass
    c.async_request_refresh=refresh
    def persist(entry,options):entry.options=options
    c.hass=SimpleNamespace(config_entries=SimpleNamespace(async_update_entry=persist))
    er=ModuleType('homeassistant.helpers.entity_registry')
    er.async_get=lambda hass:SimpleNamespace(async_get=lambda key:None)
    monkeypatch.setitem(sys.modules,er.__name__,er)
    monkeypatch.setattr(sys.modules['homeassistant.helpers'],'entity_registry',er,raising=False)
    async def run():
        await c.update_slot('sources',1,'person.c')
        assert c.slots==('person.a','person.c',UNASSIGNED,'person.d')
        assert c.entry.options['sources']==list(c.slots)
        assert c.modes[2]=='taxi' and c.speeds[2]==3 and c.traffic[2]
        await c.update_count(4)
        assert c.data['status']=='waiting_for_sources'
        assert c.slots[2]==UNASSIGNED and c.slots[3]=='person.d'
        import pytest
        with pytest.raises(ValueError):await c.update_slot('sources',0,'person.c')
        assert c.slots==('person.a','person.c',UNASSIGNED,'person.d')
    asyncio.run(run())


def test_idle_refresh_ignores_dormant_traffic_switches(monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    snapshot=((Position(xy(0),'walking',1.4,5.),Position(xy(100),'stationary',1.4,0.,True)),(True,True))
    c._last_input=snapshot;c._last_calculated=monotonic();c._generation=0;c._closed=False;c.slots=('a','b');c.count=2
    c._engine_lock=RLock();c.settings={'traffic_refresh_stationary':True}
    c.data=dict(route_available=True,search_pending=False,travel_seconds=100.,individual_seconds=[100.,0.],traffic_data_incomplete=True)
    c.snapshot=lambda:snapshot
    def forbidden(*args,**kw):raise AssertionError('dormant traffic triggered a calculation')
    c._engine=SimpleNamespace(calculate=forbidden)
    c.hass=SimpleNamespace(async_add_executor_job=forbidden)
    assert asyncio.run(c._async_update_data())['travel_seconds']==100.


def test_setup_counts_only_selected_sources(monkeypatch):
    load_coordinator(monkeypatch)
    class ConfigFlow:
        def __init_subclass__(cls,**kwargs):super().__init_subclass__()
    ce=ModuleType('homeassistant.config_entries')
    ce.ConfigFlow=ConfigFlow;ce.OptionsFlow=object
    for name,value in [('homeassistant.config_entries',ce),('voluptuous',ModuleType('voluptuous')),('homeassistant.helpers.selector',ModuleType('homeassistant.helpers.selector')),('homeassistant.helpers.entity_registry',ModuleType('homeassistant.helpers.entity_registry'))]:
        monkeypatch.setitem(sys.modules,name,value)
    monkeypatch.setattr(sys.modules['homeassistant'],'config_entries',ce,raising=False)
    for name in ('selector','entity_registry'):
        monkeypatch.setattr(sys.modules['homeassistant.helpers'],name,sys.modules['homeassistant.helpers.'+name],raising=False)
    path=Path(__file__).resolve().parents[1]/'custom_components/meetup/config_flow.py'
    spec=importlib.util.spec_from_file_location('custom_components.meetup._offline_config_flow',path)
    flow_module=importlib.util.module_from_spec(spec);spec.loader.exec_module(flow_module)
    flow_module.error=lambda *args:None
    flow=flow_module.MeetUpConfigFlow();flow.hass=object()
    flow.async_create_entry=lambda **kw:kw['data']
    for sources,expected in [([],2),(['person.a',None,''],2),(['person.a','person.b',None,'person.c'],3),(['person.a','person.b','person.c','person.d'],4),(['person.a','__unassigned__',None],2)]:
        result=asyncio.run(flow.async_step_user({'sources':sources}))
        assert result['source_count']==expected and len(result['sources'])==4
        assert [x for x in result['sources'] if x!='__unassigned__']==[x for x in sources if x and x!='__unassigned__']


def test_overpass_budget_setting_is_mib(tmp_path,monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    c._closed=False;c.entry=SimpleNamespace(entry_id='test')
    c.hass=SimpleNamespace(config=SimpleNamespace(path=lambda name:str(tmp_path/name)))
    for settings,expected in [({},50),({'overpass_mib':17},17)]:
        c.settings=settings
        engine=c._build()
        assert engine.provider.overpass.budget.bytes_limit==expected*1024*1024


def test_progress_and_followup_guard_against_superseded_snapshots(monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    snap=((Position(xy(0),'walking',1.4,0.),Position(xy(100),'walking',1.4,0.)),(False,False))
    c._last_input=None;c._generation=0;c._closed=False;c.slots=('a','b');c.count=2;c._engine_lock=RLock()
    c.settings={'log_first_route_seconds':0,'log_optimal_route_seconds':0}
    c.data=None;c.snapshot=lambda:snap
    updates=[]
    c.async_set_updated_data=lambda data:updates.append(data)
    def calculate(*args,**kw):
        kw['on_progress'](dict(status='estimate',route_available=True,search_pending=True,individual_seconds=[50.,50.]))
        return dict(status='estimate',route_available=True,search_pending=True,individual_seconds=[50.,50.],travel_seconds=50.)
    c._engine=SimpleNamespace(calculate=calculate)
    async def executor(fn,*args):
        data=fn(*args);await asyncio.sleep(0);return data
    c.hass=SimpleNamespace(async_add_executor_job=executor,async_create_task=lambda task:task.close())
    async def run():
        result=await c._async_update_data()
        assert updates and updates[0]['source_points']==[p.point for p in snap[0]]
        assert result['search_pending'] and c._followup is not None
        c._cancel_followup();c._plan_followup(result,snap,0,asyncio.get_running_loop())
        assert c._followup is None  # no tight loop without a changed result
        async def superseded(fn,*args):
            data=fn(*args);c.cancel();await asyncio.sleep(0);return data
        c.hass.async_add_executor_job=superseded
        await c._async_update_data()
        assert len(updates)==1
    asyncio.run(run())


def test_followup_uses_evidence_content_not_tile_count(monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    snap=((Position(xy(0),'walking',1.4,0.),Position(xy(100),'walking',1.4,0.)),(False,False))
    result=dict(route_available=True,search_pending=True,travel_seconds=100.,graph_evidence='a',traffic_evidence=1)
    async def run():
        loop=asyncio.get_running_loop()
        c._plan_followup(result,snap,0,loop)
        assert c._followup is not None
        c._cancel_followup();c._plan_followup(result,snap,0,loop)
        assert c._followup is None
        c._plan_followup(dict(result,graph_evidence='b'),snap,0,loop)
        assert c._followup is not None
        c._cancel_followup()
        c._plan_followup(dict(result,graph_evidence='b',traffic_evidence=2),snap,0,loop)
        assert c._followup is not None
        c._cancel_followup()
        c._plan_followup(dict(result,within_tolerance=True),snap,0,loop)
        assert c._followup is None
    asyncio.run(run())


def test_progressive_coordinator_followup_reaches_certificate(monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    snap=((Position(xy(0),'walking',1.4,0.),Position(xy(100),'walking',1.4,0.)),(False,False))
    c._last_input=None;c._generation=0;c._closed=False;c.slots=('a','b');c.count=2;c._engine_lock=RLock()
    c.settings={'log_first_route_seconds':0,'log_optimal_route_seconds':0};c.data=None;c.snapshot=lambda:snap
    from threading import Event
    updates=[];calls=[];ack=Event()
    def publish(data):c.data=data;updates.append(data);ack.set()
    c.async_set_updated_data=publish
    def calculate(*args,**kw):
        calls.append(1)
        if len(calls)==1:
            for eta in (100.,80.):
                ack.clear()
                kw['on_progress'](dict(status='estimate',route_available=True,search_pending=True,travel_seconds=eta,individual_seconds=[eta,eta]))
                assert ack.wait(2.),'preview was not delivered on the HA event loop'
            return dict(status='estimate',route_available=True,search_pending=True,travel_seconds=80.,individual_seconds=[80.,80.],graph_evidence='a')
        return dict(status='optimal_model',route_available=True,search_pending=False,within_tolerance=True,travel_seconds=70.,individual_seconds=[70.,70.],graph_evidence='b')
    c._engine=SimpleNamespace(calculate=calculate)
    async def executor(fn,*args):return await asyncio.to_thread(fn,*args)
    async def refresh():publish(await c._async_update_data())
    c.async_request_refresh=refresh
    async def run():
        c.hass=SimpleNamespace(async_add_executor_job=executor,async_create_task=asyncio.create_task)
        await refresh()
        assert [x['travel_seconds'] for x in updates[:2]]==[100.,80.]
        assert c._followup is not None
        await asyncio.sleep(2.1)
        assert len(calls)==2 and c.data['status']=='optimal_model' and c._followup is None
    asyncio.run(run())


def test_accuracy_jitter_and_quality_changes(monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator);c.data=None;c.settings={'movement_m':5.}
    def snap(a):
        return ((Position(xy(0),'car',1.4,a),Position(xy(1000),'walking',1.4,5.)),(True,False))
    assert not c.changed(snap(10.),snap(12.))
    assert not c.changed(snap(12.),snap(10.))
    assert c.changed(snap(10.),snap(16.))
    assert c.changed(snap(None),snap(10.))
    assert c.changed(snap(10.),snap(None))
    assert c.changed(snap(34.),snap(35.))


def test_gps_followup_refreshes_traffic_but_not_osm(monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    first=((Position(xy(0),'car',1.4,10.),Position(xy(1000),'walking',1.4,5.)),(True,False))
    later=((Position(xy(20),'car',1.4,10.),first[0][1]),first[1])
    c._last_input=None;c._generation=0;c._closed=False;c.slots=('a','b');c.count=2;c._engine_lock=RLock()
    c.settings={'log_first_route_seconds':0,'log_optimal_route_seconds':0};c.data=None
    state=[first];c.snapshot=lambda:state[0];calls=[]
    def calculate(*args,**kw):
        calls.append((kw['cache_only'],kw['traffic_cache_only']))
        state[0]=later
        return dict(route_available=True,search_pending=False,travel_seconds=100.,individual_seconds=[100.,80.])
    c._engine=SimpleNamespace(calculate=calculate)
    async def executor(fn,*args):return fn(*args)
    c.hass=SimpleNamespace(async_add_executor_job=executor)
    asyncio.run(c._async_update_data())
    assert calls==[(False,False),(True,False)]


def test_stationary_expired_map_does_not_pause_traffic(monkeypatch):
    module=load_coordinator(monkeypatch)
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    snap=((Position(xy(0),'car',1.4,5.),Position(xy(100),'taxi',1.4,5.)),(True,True))
    c._last_input=snap;c._last_calculated=monotonic();c._generation=0;c._closed=False;c.slots=('a','b');c.count=2
    c._engine_lock=RLock();c.settings={'traffic_refresh_stationary':False};c.snapshot=lambda:snap
    c.data=dict(route_available=True,search_pending=False,traffic_data_incomplete=False,map_cache_expired=True,traffic_reason='local_within_tolerance')
    calls=[]
    def calculate(*args,**kw):
        calls.append(kw['traffic_cache_only'])
        return dict(route_available=True,search_pending=False,travel_seconds=100.,individual_seconds=[100.,80.])
    async def executor(fn,*args):return fn(*args)
    c.hass=SimpleNamespace(async_add_executor_job=executor);c._engine=SimpleNamespace(calculate=calculate)
    asyncio.run(c._async_update_data())
    assert calls==[False]


def test_traffic_first_ablation(pytestconfig):
    """Paired routing-core experiment; no production changes."""
    import json
    from statistics import median
    import pytest
    if pytestconfig.getoption('capture')!='no':
        pytest.skip('explicit timing experiment: run with -s')
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.connector import ConnectorGuard
    from custom_components.meetup.solver import solve
    from custom_components.meetup.snapping import make_source
    from custom_components.meetup.zone_approach import prepare_target
    from custom_components.meetup.tile_grid import destination,point_tile
    from custom_components.meetup.traffic import scheduler
    from custom_components.meetup.traffic.matching import Matcher
    from custom_components.meetup.traffic.mvt import Feature
    from test_core import osm
    from test_traffic import FakeClient

    # Compile two versions of the same scheduler, changing ONLY its initial
    # acquisition witness. The direct optimistic solution is never treated
    # as a free-flow lower bound or as a publishable checked route.
    code=Path(scheduler.__file__).read_text()
    code=code[code.index('def evaluate('):]
    begin=code.index('    # The initial physical optimum')
    end=code.index('    first=True;',begin)
    direct=code[:begin]+"""    static=None
    refresh()
    candidate=route(views('optimistic'),'optimistic')
    if strategy!='vector':
        seen.update(arcs_of(candidate));refresh()
"""+code[end:]

    def fixture(side):
        points=[xy(j*125,i*125) for i in range(side) for j in range(side)]
        ways=[((i*side+j+1,b),{'maxspeed':str(50 if (i+j)%7==0 else 30)})
              for i in range(side) for j in range(side)
              for b in ([i*side+j+2] if j+1<side else [])+([i*side+j+side+1] if i+1<side else [])]
        payloads={}
        for (a,b),tags in ways:
            if a%97:continue
            p,q=points[a-1],points[b-1]
            for y,x in {point_tile(p),point_tile(q)}:
                payloads.setdefault((13,x,y),[]).extend((Feature((p,q),'residential',.5,15.,False),Feature((q,p),'residential',.5,15.,False)))
        lo=side//5;hi=side-1-lo
        starts=[points[i*side+j] for i,j in ((lo,lo),(lo,hi),(hi,hi),(hi,lo))]
        return osm(points,ways),starts,{k:tuple(v) for k,v in payloads.items()}

    def run(raw,points,payloads,modes,cache,variant,repeat):
        network=compile_network(raw);guard=ConnectorGuard(network)
        if cache!='cold':
            points=[destination(points[0],65.,12.),*points[1:]]
        fixed=modes[-1]=='stationary'
        coords=points[:len(modes)] if len(modes)!=2 else (points[0],points[2])
        sources=tuple(make_source(network,guard,p,m,1.4,100.,500.) for p,m in zip(coords,modes) if m!='stationary')
        target=prepare_target(network,guard,coords[-1],100.,taxi='taxi' in modes) if fixed else None
        flags=tuple(s.mode!='walking' for s in sources)
        client=FakeClient();matcher=Matcher.shared(network,client)
        keys=sorted({k for a in range(len(network.car.arc_edge)) for k in matcher.tiles(a)})
        loaded=keys if cache=='full' else keys[::2] if cache=='partial' else ()
        if cache!='cold':
            client.run.snapshot.update({('vector',k):payloads.get(k,()) for k in loaded})
            matcher.bulk(client.run)
        def fetch(run,kind,k,**kwargs):
            if (kind,k) not in run.snapshot:
                run.requests+=1;run.snapshot[kind,k]=payloads.get(k,())
            return run.snapshot[kind,k]
        client.fetch=fetch
        calls=[];previews=[]
        def measured(*args,**kwargs):
            start=perf_counter();r=solve(*args,**kwargs)
            calls.append(dict(kind=next((v.kind for v in kwargs.get('cost_views',()) if v is not None),'static'),
                              seconds=perf_counter()-start,states=r.settled_phase1+r.settled_phase2 if r else None))
            return r
        env=dict(vars(scheduler),solve=measured)
        exec(compile(direct if variant=='direct' else code,'<traffic-first-ablation>','exec'),env)
        def publish(tr):
            assert tr.nominal and not tr.incomplete
            assert all(not f or v.complete(r.arcs) for f,v,r in zip(flags,tr.nominal_views,tr.nominal.routes))
            previews.append(perf_counter()-start)
        start=perf_counter()
        out=env['evaluate'](network,sources,target,flags,client,tolerance=10.,max_requests=20,on_validated=publish)
        elapsed=perf_counter()-start
        if out.nominal:
            assert not out.incomplete
            assert all(not f or v.complete(r.arcs) for f,v,r in zip(flags,out.nominal_views,out.nominal.routes))
        return dict(seconds=elapsed,first=previews[0] if previews else None,calls=calls,requests=client.run.requests,
                    initial_tiles=len(loaded),final_tiles=len(client.run.snapshot),eta=out.nominal.seconds if out.nominal else None,
                    lower=out.lower.seconds if out.lower else None,upper=out.upper.seconds if out.upper else None,reason=out.reason)

    for side,modes in ((11,('car','car')),(11,('taxi','taxi')),(41,('car','car')),
                       (41,('walking','taxi','taxi','taxi')),(41,('car','stationary')),
                       (81,('walking','taxi','taxi','taxi'))):
        raw,points,payloads=fixture(side)
        for cache in ('cold','partial','full'):
            pairs=[]
            for i in range(3):
                pair={}
                for variant in ('static','direct') if i%2==0 else ('direct','static'):
                    pair[variant]=run(raw,points,payloads,modes,cache,variant,i)
                pairs.append(pair)
            def stats(variant):
                rows=[p[variant] for p in pairs]
                return dict(seconds=median(r['seconds'] for r in rows),
                            first=median(r['first'] for r in rows) if all(r['first'] is not None for r in rows) else None,
                            calls=median(len(r['calls']) for r in rows),states=median(sum(c['states'] or 0 for c in r['calls']) for r in rows),
                            requests=median(r['requests'] for r in rows),eta=[r['eta'] for r in rows],reason=[r['reason'] for r in rows])
            print('TRAFFIC_FIRST '+json.dumps(dict(side=side,modes=modes,cache=cache,static=stats('static'),direct=stats('direct'),pairs=pairs)),flush=True)
