"""Offline lifecycle/performance contract, without requiring Home Assistant."""
import asyncio,importlib.util,sys
from pathlib import Path
from threading import RLock
from time import monotonic,perf_counter
from types import ModuleType,SimpleNamespace

from custom_components.meetup.proximity import Position
from test_core import xy


def test_stationary_shortcut_and_jitter_without_executor(monkeypatch):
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
    c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
    snapshot=((Position(xy(0),'car',1.4,5.),Position(xy(100),'taxi',1.4,5.)),(True,True))
    c._last_input=snapshot;c._last_calculated=monotonic();c._generation=0;c._closed=False;c.slots=('a','b')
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


def test_stationary_incomplete_traffic_resumes_acquisition(monkeypatch):
    # Reuse the lightweight HA fixture without an actual HTTP client.
    modules={}
    for name in ('homeassistant','homeassistant.helpers','homeassistant.helpers.update_coordinator','homeassistant.helpers.event','homeassistant.core'):
        modules[name]=ModuleType(name);monkeypatch.setitem(sys.modules,name,modules[name])
    uc=modules['homeassistant.helpers.update_coordinator'];uc.DataUpdateCoordinator=object;uc.UpdateFailed=RuntimeError
    modules['homeassistant.helpers.event'].async_track_state_change_event=lambda *a:None
    modules['homeassistant.core'].callback=lambda fn:fn
    path=Path(__file__).resolve().parents[1]/'custom_components/meetup/coordinator.py'
    spec=importlib.util.spec_from_file_location('custom_components.meetup._offline_coordinator',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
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
