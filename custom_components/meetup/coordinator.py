"""Home Assistant lifecycle; a frozen input snapshot crosses the executor boundary."""
from datetime import timedelta
from pathlib import Path
from threading import Event,RLock
from math import isfinite
from time import monotonic
import logging
from hashlib import sha256
from homeassistant.helpers.update_coordinator import DataUpdateCoordinator,UpdateFailed
from homeassistant.helpers.event import async_track_state_change_event
from homeassistant.core import callback
from .tile_grid import distance
from .proximity import Position,classify,nearby_groups
from .presentation import schedule
from .tiles import TileDisk,TileProvider
from .prepared import PreparedDisk
from .pbf import PBFIndex
from .overpass import Budget,OverpassPool,overpass_endpoints
from .traffic.client import TrafficClient
from .search import SearchEngine

_LOGGER=logging.getLogger(__name__)


class SearchSuperseded(RuntimeError):pass


class MeetingCoordinator(DataUpdateCoordinator):
    def __init__(self,hass,entry):
        self.entry=entry;self.settings={**entry.data,**entry.options};self.slots=tuple(self.settings['sources']);self.count=len(self.slots)
        self.modes=tuple(self.settings.get('modes',['walking']*self.count));self.speeds=tuple(self.settings.get('speeds',[5.]*self.count));self.traffic=tuple(self.settings.get('traffic',[False]*self.count))
        self._closed=False;self._event=Event();self._engine=None;self._generation=0;self._last_input=None;self._last_calculated=0.;self._engine_lock=RLock();self._unsub_sources=None
        super().__init__(hass,_LOGGER,name='MeetUpv2',update_interval=timedelta(seconds=max(5,int(self.settings.get('refresh_seconds',15)))),config_entry=entry)
    def cancel(self):self._generation+=1;self._event.set()
    @callback
    def _source_changed(self,event):
        if not self._closed and self.changed(self._last_input,self.snapshot()):self.hass.async_create_task(self.async_request_refresh())
    def bind_sources(self):
        if self._unsub_sources:self._unsub_sources()
        self._unsub_sources=async_track_state_change_event(self.hass,list(self.slots),self._source_changed)
    def close(self):
        self._closed=True;self.cancel()
        engine,self._engine=self._engine,None
        if engine:self._close_engine(engine)

        if self._unsub_sources:self._unsub_sources();self._unsub_sources=None
    @staticmethod
    def _close_engine(engine):
        if engine.client:engine.client.close()
        if engine.provider.pbf:engine.provider.pbf.close()
    @callback
    def apply_slots(self,settings):
        old=self.slots;self.cancel();self._last_input=None;self.settings=settings
        self.slots=tuple(settings['sources']);self.modes=tuple(settings['modes']);self.speeds=tuple(settings['speeds']);self.traffic=tuple(settings['traffic'])
        if old!=self.slots:self.bind_sources()
        self.async_update_listeners()
    async def recalculate(self,clear=False):
        self.cancel();self._last_input=None
        if clear:
            def purge():
                with self._engine_lock:
                    if self._engine is not None:
                        self._engine.clear()
                        if self._engine.client:
                            with self._engine.client.lock:self._engine.client.cache.clear()
            await self.hass.async_add_executor_job(purge)
        await self.async_request_refresh()
    def _build(self):
        def check_open():
            if self._closed:raise SearchSuperseded
        check_open()
        root=Path(self.hass.config.path('meetupv2'));entry_root=root/self.entry.entry_id
        pbf=None
        if self.settings.get('pbf_path'):
            def resolve(path):return Path(path) if Path(path).is_absolute() else Path(self.hass.config.path(path))
            try:
                path=resolve(self.settings['pbf_path']);coverage=resolve(self.settings['pbf_coverage']) if self.settings.get('pbf_coverage') else None
                default='/media/meetup' if Path('/media').is_dir() else self.hass.config.path('meetup_cache')
                directory=resolve(self.settings.get('pbf_index_dir') or default)
                name=sha256((str(path.resolve())+'\0'+str(coverage.resolve() if coverage else '')).encode()).hexdigest()[:16]
                pbf=PBFIndex(path,directory/f'pbf-{name}.sqlite',coverage);pbf.start()
            except (OSError,ValueError):_LOGGER.warning('Local PBF unavailable; using Overpass fallback')
        endpoints=overpass_endpoints(self.settings.get('overpass_url'),self.settings.get('overpass_fallbacks','auto'))
        pool=OverpassPool(endpoints,Budget(root/'overpass-budget.json',int(self.settings.get('overpass_requests',24)),int(self.settings.get('overpass_bytes',10*1024*1024))),max_response_mib=self.settings.get('max_response_mib',10))
        try:
            client=TrafficClient.shared(self.settings['tomtom_key'],root,entry_id=self.entry.entry_id,cancel=check_open,vector_limit=int(self.settings.get('traffic_vector_limit',190000)),raster_limit=int(self.settings.get('traffic_raster_limit',190000)),reset_day=int(self.settings.get('traffic_reset_day',1)),strategy=self.settings.get('traffic_strategy','vector'),zoom=int(self.settings.get('traffic_zoom',13)),ttl=int(self.settings.get('traffic_ttl',300)),geometry_cache_mib=int(self.settings.get('traffic_geometry_cache_mib',16))) if self.settings.get('tomtom_key') else None
        except BaseException:
            if pbf:pbf.close()
            raise
        engine=SearchEngine(TileProvider(TileDisk(root,self.settings.get('cache_max_mib',256)),pool,pbf,self.settings.get('cache_days',7)*86400),PreparedDisk(entry_root),client)
        if self._closed:self._close_engine(engine)
        return engine
    def snapshot(self):
        positions=[]
        for i,entity in enumerate(self.slots):
            state=self.hass.states.get(entity)
            if state is None or state.state in ('unknown','unavailable'):return None
            a=state.attributes
            try:p=(float(a['latitude']),float(a['longitude']))
            except (KeyError,ValueError,TypeError):return None
            if not all(map(isfinite,p)) or not -90<=p[0]<=90 or not -180<=p[1]<=180:return None
            zone=entity.startswith('zone.')
            accuracy=0. if zone else a.get('gps_accuracy')
            try:accuracy=float(accuracy) if accuracy is not None else None
            except (ValueError,TypeError):accuracy=None
            if accuracy is not None and (not isfinite(accuracy) or accuracy<0):accuracy=None
            mode='stationary' if zone else self.modes[i]
            positions.append(Position(p,mode,self.speeds[i]/3.6,accuracy,zone))
        return tuple(positions),tuple(self.traffic)
    def changed(self,a,b):
        if a is None or b is None:return a is not b
        together=bool(self.data and self.data.get('status')=='co_located')
        return (a[1]!=b[1] or len(a[0])!=len(b[0]) or classify(a[0],together)!=classify(b[0],together)
                or nearby_groups(a[0],a[1],(self.data or {}).get('near_groups',()))!=nearby_groups(b[0],b[1],(self.data or {}).get('near_groups',()))
                or any(x.mode!=y.mode or x.zone!=y.zone or x.walking_mps!=y.walking_mps or x.accuracy!=y.accuracy or distance(x.point,y.point)>float(self.settings.get('movement_m',5)) for x,y in zip(a[0],b[0])))
    async def _async_update_data(self):
        if self._closed:return dict(status='gps_changed_recalculating',route_available=False)
        snap=self.snapshot()
        if snap is None:
            self._last_input=None;return dict(status='waiting_for_gps',route_available=False)
        generation=self._generation;source_ids=self.slots;self._event=Event();event=self._event
        def check():
            if event.is_set():raise SearchSuperseded
        if self._engine is None:
            try:engine=await self.hass.async_add_executor_job(self._build)
            except SearchSuperseded:return dict(status='gps_changed_recalculating',route_available=False)
            except (OSError,ValueError) as exc:raise UpdateFailed(type(exc).__name__) from None
            if self._closed:
                self._close_engine(engine)
                return dict(status='gps_changed_recalculating',route_available=False)
            self._engine=engine
        engine=self._engine
        def calculate(snapshot,cache_only,traffic_cache_only=False):
            with self._engine_lock:return engine.calculate(*snapshot,radius=float(self.settings.get('max_snap',100)),car_recovery=float(self.settings.get('car_gps_recovery_m',500)),target_recovery=float(self.settings.get('target_recovery_m',500)),max_area=float(self.settings.get('max_area',400)),tolerance=float(self.settings.get('optimization_tolerance',10)),cache_only=cache_only,cancel=check,source_ids=source_ids,traffic_cache_only=traffic_cache_only)
        try:
            stationary=self._last_input is not None and not self.changed(self._last_input,snap)
            pause=not self.settings.get('traffic_refresh_stationary',False)
            completed=stationary and self.data and self.data.get('route_available') and not self.data.get('search_pending')
            if completed and any(f and p.mode in ('car','taxi') for p,f in zip(*snap)):
                completed=not self.data.get('traffic_data_incomplete') and self.data.get('traffic_reason') not in ('refresh_limit','time_limit','backoff','http_429','fetch_error','osm_first','cache_only','no_tile_progress','traffic_validation_limit','request_budget','budget_ledger_error','download_budget','auth_disabled','no_api_key','http_401','http_403')
            if stationary:snap=self._last_input
            if completed and (pause or not any(snap[1])):
                current=not self.data.get('map_cache_expired')
                if current and monotonic()-self._last_calculated>=60:
                    def check_map():
                        with self._engine_lock:return engine.map_current()
                    current=await self.hass.async_add_executor_job(check_map);check()
                    latest=self.snapshot()
                    if self.changed(snap,latest):
                        if latest is None:return dict(status='waiting_for_gps',route_available=False)
                        snap=latest;completed=False;current=False
                    self._last_calculated=monotonic()
                if current:return schedule(self.data,[p.stationary for p in snap[0]],self.data)
            result=await self.hass.async_add_executor_job(calculate,snap,False,bool(completed and pause));check();latest=self.snapshot()
            if generation!=self._generation:raise SearchSuperseded
            if self.changed(snap,latest):
                if latest is None:return dict(status='waiting_for_gps',route_available=False)
                snap=latest;result=await self.hass.async_add_executor_job(calculate,snap,True);check()
                if generation!=self._generation or self.changed(snap,self.snapshot()):raise SearchSuperseded
            self._last_input=snap;self._last_calculated=monotonic()
            result['source_points']=[p.point for p in snap[0]];result['travel_modes']=[p.mode for p in snap[0]]
            result['traffic_enabled']=list(snap[1]);result['gps_accuracy_m']=[p.accuracy for p in snap[0]]
            return schedule(result,[p.stationary for p in snap[0]],self.data)
        except SearchSuperseded:return dict(status='gps_changed_recalculating',route_available=False)
        except (OSError,ValueError) as exc:raise UpdateFailed(type(exc).__name__) from None
    async def update_slot(self,key,i,value):
        if not 0<=i<self.count:raise ValueError('invalid slot')
        opts=dict(self.entry.options);values=list(getattr(self,{'sources':'slots','modes':'modes','speeds':'speeds','traffic':'traffic'}[key]));values[i]=value;opts[key]=values
        settings={**self.entry.data,**opts}
        # Apply in memory before notifying config-entry listeners.
        self.apply_slots(settings)
        self.hass.config_entries.async_update_entry(self.entry,options=opts)
        await self.async_request_refresh()
