"""Home Assistant lifecycle; a frozen input snapshot crosses the executor boundary."""
from asyncio import CancelledError,get_running_loop
from datetime import timedelta,datetime,timezone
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
from .presentation import schedule,slot_settings,pending_data,UNASSIGNED,SLOTS,TRAFFIC_ERRORS
from .tiles import TileDisk,TileProvider
from .prepared import PreparedDisk
from .pbf import PBFIndex
from .overpass import Budget,OverpassPool,overpass_endpoints
from .traffic.client import TrafficClient
from .search import SearchEngine
from .flightlog import run_recorded,capture_inputs
from .diagnostics import pbf_status,_SETTINGS

_LOGGER=logging.getLogger(__name__)


class SearchSuperseded(RuntimeError):pass


class MeetingCoordinator(DataUpdateCoordinator):
    def __init__(self,hass,entry):
        self.entry=entry;self.settings=slot_settings({**entry.data,**entry.options});self.slots=tuple(self.settings['sources']);self.count=self.settings['source_count']
        self.modes=tuple(self.settings['modes']);self.speeds=tuple(self.settings['speeds']);self.traffic=tuple(self.settings['traffic'])
        self._closed=False;self._event=Event();self._engine=None;self._generation=0;self._last_input=None;self._last_calculated=0.;self._engine_lock=RLock();self._unsub_sources=None
        super().__init__(hass,_LOGGER,name='MeetUpv2',update_interval=timedelta(seconds=max(5,int(self.settings.get('refresh_seconds',15)))),config_entry=entry)
    def _cancel_followup(self):
        handle=getattr(self,'_followup',None)
        if handle is not None:handle.cancel();self._followup=None
    def cancel(self):
        self._generation+=1;self._event.set();self._cancel_followup();self._followup_key=None
    @callback
    def _source_changed(self,event):
        if not self._closed and (self._last_input is None or self.changed(self._last_input,self.snapshot())):self.hass.async_create_task(self.async_request_refresh())
    def bind_sources(self):
        if self._unsub_sources:self._unsub_sources()
        sources=[s for s in self.slots[:self.count] if s!=UNASSIGNED]
        self._unsub_sources=async_track_state_change_event(self.hass,sources,self._source_changed) if sources else None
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
        settings=slot_settings(settings);old=(self.slots,self.count);self.cancel();self._last_input=None;self.settings=settings
        self.slots=tuple(settings['sources']);self.count=settings['source_count'];self.modes=tuple(settings['modes']);self.speeds=tuple(settings['speeds']);self.traffic=tuple(settings['traffic'])
        self.async_set_updated_data(pending_data('waiting_for_sources' if UNASSIGNED in self.slots[:self.count] else 'gps_changed_recalculating'))
        if old!=(self.slots,self.count):self.bind_sources();self.sync_visibility()
    @callback
    def sync_visibility(self):
        from homeassistant.helpers import entity_registry as er
        registry=er.async_get(self.hass)
        for entry in er.async_entries_for_config_entry(registry,self.entry.entry_id):
            if entry.platform!='meetup':continue
            suffix=entry.unique_id.rsplit('_',1)[-1]
            if not suffix.isdigit() or not 1<=int(suffix)<=SLOTS:continue
            hidden=entry.hidden_by
            if int(suffix)>self.count and hidden is None:registry.async_update_entity(entry.entity_id,hidden_by=er.RegistryEntryHider.INTEGRATION)
            elif int(suffix)<=self.count and hidden==er.RegistryEntryHider.INTEGRATION:registry.async_update_entity(entry.entity_id,hidden_by=None)
    async def recalculate(self,clear=False):
        self.cancel();self._last_input=None;self._manual_generation=self._generation
        if clear:
            def purge():
                with self._engine_lock:
                    if self._engine is not None:
                        self._engine.clear()
                        pool=self._engine.provider.overpass
                        if pool:
                            with pool.budget.lock:pool.state_path.unlink(missing_ok=True)
                        if self._engine.client:
                            self._engine.client.clear_cache()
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
                path=resolve(self.settings['pbf_path'])
                default='/media/meetup' if Path('/media').is_dir() else self.hass.config.path('meetup_cache')
                directory=resolve(self.settings.get('pbf_index_dir') or default)
                name=sha256((str(path.resolve())+'\0').encode()).hexdigest()[:16]
                pbf=PBFIndex(path,directory/f'pbf-{name}.sqlite');pbf.start()
            except (OSError,ValueError):_LOGGER.warning('Local PBF unavailable; using Overpass fallback')
        endpoints=overpass_endpoints(self.settings.get('overpass_url'),self.settings.get('overpass_fallbacks','auto'))
        pool=OverpassPool(endpoints,Budget(root/'overpass-budget.json',int(self.settings.get('overpass_requests',60)),int(self.settings.get('overpass_mib',50))*1024*1024),max_response_mib=self.settings.get('max_response_mib',10))
        try:
            client=TrafficClient.shared(self.settings['tomtom_key'],root,entry_id=self.entry.entry_id,cancel=check_open,vector_limit=int(self.settings.get('traffic_vector_limit',190000)),raster_limit=int(self.settings.get('traffic_raster_limit',190000)),reset_day=int(self.settings.get('traffic_reset_day',1)),strategy=self.settings.get('traffic_strategy','vector'),zoom=int(self.settings.get('traffic_zoom',13)),ttl=int(self.settings.get('traffic_ttl',300)),geometry_cache_mib=int(self.settings.get('traffic_geometry_cache_mib',16))) if self.settings.get('tomtom_key') else None
        except BaseException:
            if pbf:pbf.close()
            raise
        engine=SearchEngine(TileProvider(TileDisk(root,self.settings.get('cache_max_mib',256)),pool,pbf,self.settings.get('cache_days',7)*86400),PreparedDisk(entry_root),client)
        if self._closed:self._close_engine(engine)
        return engine
    def source_position(self,i,*,check_age=False):
        if not 0<=i<self.count:return None
        entity=self.slots[i];state=self.hass.states.get(entity)
        if state is None or state.state in ('unknown','unavailable'):return None
        a=state.attributes
        try:p=(float(a['latitude']),float(a['longitude']))
        except (KeyError,ValueError,TypeError):return None
        if not all(map(isfinite,p)) or not -90<=p[0]<=90 or not -180<=p[1]<=180:return None
        zone=entity.startswith('zone.')
        age=self.settings.get('max_gps_age_seconds',0)
        if check_age and age and not zone:
            stamp=getattr(state,'last_reported',None) or state.last_updated
            if (datetime.now(timezone.utc)-stamp).total_seconds()>age:return None
        accuracy=0. if zone else a.get('gps_accuracy')
        try:accuracy=float(accuracy) if accuracy is not None else None
        except (ValueError,TypeError):accuracy=None
        if accuracy is not None and (not isfinite(accuracy) or accuracy<0):accuracy=None
        return Position(p,'stationary' if zone else self.modes[i],self.speeds[i]/3.6,accuracy,zone)
    def snapshot(self):
        positions=tuple(self.source_position(i,check_age=True) for i in range(self.count))
        if any(p is None for p in positions):return None
        return positions,self.traffic[:self.count]
    def waiting(self):
        if UNASSIGNED in self.slots[:self.count]:return pending_data('waiting_for_sources')
        stale=[self.slots[i] for i in range(self.count) if self.source_position(i) is not None and self.source_position(i,check_age=True) is None]
        return pending_data('waiting_for_gps',gps_stale_sources=stale)
    def changed(self,a,b):
        if a is None or b is None:return a is not b
        movement=float(self.settings.get('movement_m',5))
        together=bool(self.data and self.data.get('status')=='co_located')
        return (a[1]!=b[1] or len(a[0])!=len(b[0]) or classify(a[0],together)!=classify(b[0],together)
                or nearby_groups(a[0],a[1],(self.data or {}).get('near_groups',()))!=nearby_groups(b[0],b[1],(self.data or {}).get('near_groups',()))
                or any(x.mode!=y.mode or x.zone!=y.zone or x.walking_mps!=y.walking_mps or x.accurate!=y.accurate or (x.accuracy is None)!=(y.accuracy is None) or x.accuracy is not None and y.accuracy is not None and abs(x.accuracy-y.accuracy)>max(5.,movement) or distance(x.point,y.point)>movement for x,y in zip(a[0],b[0])))
    def _snapshot_data(self,result,snap):
        result=dict(result,source_points=[p.point for p in snap[0]],travel_modes=[p.mode for p in snap[0]],
                    traffic_enabled=list(snap[1]),gps_accuracy_m=[p.accuracy for p in snap[0]],
                    position_quality=['unknown' if p.accuracy is None else 'good' if p.accurate else 'low' for p in snap[0]])
        return schedule(result,[p.stationary for p in snap[0]],self.data)
    def _plan_followup(self,result,snap,generation,loop):
        # A per-run traffic quota is not a daily budget or cooldown.
        blocked_map={'request_budget','download_budget','overpass_cooldown','overpass_unavailable','osm_unavailable','budget_ledger_error','connection_memory_limit'}
        blocked_traffic=TRAFFIC_ERRORS.keys()-{'refresh_limit'} | {'no_tile_progress','client_closed'}
        if not result.get('route_available') or not result.get('search_pending') or result.get('within_tolerance') or result.get('gps_snapshot_superseded') or result.get('map_reason') in blocked_map or result.get('traffic_reason') in blocked_traffic:return
        key=(snap,tuple(round(value,1) if type(value) is float else value for value in (result.get(k) for k in ('graph_evidence','traffic_evidence','travel_seconds','conditional_lower_seconds','traffic_lower_seconds','traffic_upper_seconds','traffic_data_incomplete','map_reason','traffic_reason'))))
        if getattr(self,'_followup_key',None)==key:return  # regular refresh can retry unchanged evidence
        self._followup_key=key
        def refresh():
            self._followup=None
            if not self._closed and generation==self._generation and not self.changed(snap,self.snapshot()):
                self.hass.async_create_task(self.async_request_refresh())
        self._followup=loop.call_later(2.,refresh)
    async def _async_update_data(self):
        self._cancel_followup()
        if self._closed:return pending_data()
        snap=self.snapshot()
        if snap is None:
            self._last_input=None;return self.waiting()
        generation=self._generation;source_ids=self.slots[:self.count];self._event=Event();event=self._event
        loop=get_running_loop();publishing=True
        def deliver(snapshot,data):
            if publishing and not self._closed and generation==self._generation and not event.is_set() and not self.changed(snapshot,self.snapshot()):
                self.async_set_updated_data(self._snapshot_data(data,snapshot))
        def check():
            if event.is_set():raise SearchSuperseded
        if self._engine is None:
            try:engine=await self.hass.async_add_executor_job(self._build)
            except SearchSuperseded:return pending_data()
            except (OSError,ValueError) as exc:raise UpdateFailed(type(exc).__name__) from None
            if self._closed:
                self._close_engine(engine)
                return pending_data()
            self._engine=engine
        engine=self._engine
        manual=getattr(self,'_manual_generation',None)==generation
        self._manual_generation=None
        def calculate(snapshot,cache_only,traffic_cache_only=False):
            with self._engine_lock:
                limits=(float(self.settings.get('log_first_route_seconds',15)),float(self.settings.get('log_optimal_route_seconds',45)))
                if not hasattr(self,'_flight_state'):self._flight_state={}
                def inputs():return capture_inputs(engine,self.settings,source_ids,snapshot,cache_only,traffic_cache_only)
                identity=(snapshot,source_ids,cache_only,traffic_cache_only,tuple((k,v) for k,v in sorted(self.settings.items()) if k in _SETTINGS or k=='traffic_strategy'))
                return run_recorded(lambda:Path(self.hass.config.path('meetup/logs')),engine.calculate,*snapshot,limits=limits,inputs=inputs,
                    secret=self.settings.get('tomtom_key',''),state=self._flight_state,identity=identity,manual=manual,
                    same_inputs=lambda a,b:a[1:]==b[1:] and not self.changed(a[0],b[0]),
                    details=lambda:dict(pbf_status=pbf_status(engine,bool(self.settings.get('pbf_path'))),cached_tiles_at_end=sum(1 for _ in engine.provider.disk.root.glob('*.json.gz'))),max_driving_speed=float(self.settings.get('max_driving_speed',160)),radius=float(self.settings.get('max_snap',100)),car_recovery=float(self.settings.get('car_gps_recovery_m',500)),target_recovery=float(self.settings.get('target_recovery_m',500)),max_area=float(self.settings.get('max_area',600)),tolerance=float(self.settings.get('optimization_tolerance',10)),cache_only=cache_only,cancel=check,source_ids=source_ids,traffic_cache_only=traffic_cache_only,on_progress=lambda data:loop.call_soon_threadsafe(deliver,snapshot,data))
        try:
            stationary=self._last_input is not None and not self.changed(self._last_input,snap)
            pause=not self.settings.get('traffic_refresh_stationary',False)
            exhausted=stationary and self.data and not self.data.get('route_available') and not self.data.get('search_pending') and self.data.get('map_reason')=='connection_memory_limit'
            completed=exhausted or stationary and self.data and self.data.get('route_available') and not self.data.get('search_pending') and self.data.get('map_reason')!='retained_route'
            active_traffic=any(f and p.mode in ('car','taxi') for p,f in zip(*snap))
            if completed and active_traffic and not exhausted:
                completed=not self.data.get('traffic_data_incomplete') and self.data.get('traffic_reason') not in TRAFFIC_ERRORS.keys()|{'time_limit','no_tile_progress'}
            if stationary:
                snap=self._last_input
                if self.data and not self.data.get('route_available') and self.data.get('map_reason') in ('request_budget','download_budget','overpass_cooldown','overpass_unavailable') and monotonic()-self._last_calculated<60:
                    return schedule(self.data,[p.stationary for p in snap[0]],self.data)
            if completed and (exhausted or pause or not active_traffic):
                current=not self.data.get('map_cache_expired')
                if current and monotonic()-self._last_calculated>=60:
                    def check_map():
                        with self._engine_lock:return engine.map_current()
                    current=await self.hass.async_add_executor_job(check_map);check()
                    latest=self.snapshot()
                    if self.changed(snap,latest):
                        if latest is None:return self.waiting()
                        snap=latest;completed=False;current=False
                    self._last_calculated=monotonic()
                if current and not self.data.get('gps_snapshot_superseded'):return schedule(self.data,[p.stationary for p in snap[0]],self.data)
            result=await self.hass.async_add_executor_job(calculate,snap,False,bool(completed and pause));check();latest=self.snapshot()
            if generation!=self._generation:raise SearchSuperseded
            if self.changed(snap,latest):
                if latest is None:return self.waiting()
                prior_reason=None if result.get('route_available') else result.get('map_reason')
                snap=latest;result=await self.hass.async_add_executor_job(calculate,snap,True,False);check()
                if not result.get('route_available') and prior_reason is not None and result.get('map_reason') in (None,'osm_unavailable'):
                    result['map_reason']=prior_reason
                    if prior_reason in ('request_budget','download_budget'):result['status']='waiting_for_osm_budget'
                if generation!=self._generation:raise SearchSuperseded
                latest=self.snapshot()
                if self.changed(snap,latest):
                    if latest is None:return self.waiting()
                    if not result.get('route_available') and self.data and self.data.get('route_available'):
                        return schedule({**self.data,'gps_snapshot_superseded':True},[p.stationary for p in self._last_input[0]] if self._last_input else [p.stationary for p in snap[0]],self.data)
                    result['gps_snapshot_superseded']=True
            self._last_input=snap;self._last_calculated=monotonic()
            self._plan_followup(result,snap,generation,loop)
            return self._snapshot_data(result,snap)
        except CancelledError:event.set();raise
        except SearchSuperseded:return self.data if generation!=self._generation and self.data else pending_data()
        except (OSError,ValueError) as exc:raise UpdateFailed(type(exc).__name__) from None
        finally:publishing=False
    async def update_slot(self,key,i,value):
        if not 0<=i<self.count:raise ValueError('invalid slot')
        if key=='sources' and value!=UNASSIGNED:
            from homeassistant.helpers import entity_registry as er
            entry=er.async_get(self.hass).async_get(value)
            if entry and entry.platform=='meetup':raise ValueError('MeetUp source cycle')
        opts=dict(self.entry.options);values=list(getattr(self,{'sources':'slots','modes':'modes','speeds':'speeds','traffic':'traffic'}[key]));values[i]=value;opts[key]=values
        if key=='sources' and value!=UNASSIGNED:
            for j in range(self.count,SLOTS):
                if values[j]==value:values[j]=UNASSIGNED
        await self.update_settings(opts)
    async def update_count(self,count):
        if count not in (2,3,4):raise ValueError('invalid participant count')
        if count==self.count:return
        await self.update_settings({**self.entry.options,'source_count':int(count)})
    async def update_settings(self,opts):
        settings=slot_settings({**self.entry.data,**opts})
        # Apply in memory before notifying config-entry listeners.
        if settings==self.settings:return
        self.apply_slots(settings)
        self.hass.config_entries.async_update_entry(self.entry,options={**opts,**{k:settings[k] for k in ('sources','source_count','modes','speeds','traffic')}})
        await self.async_request_refresh()
