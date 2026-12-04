"""Stable slot entities; all values derive from the same published snapshot."""
from datetime import datetime
from homeassistant.helpers.update_coordinator import CoordinatorEntity
from homeassistant.components.sensor import SensorEntity,SensorDeviceClass
from homeassistant.components.select import SelectEntity
from homeassistant.components.number import NumberEntity
from homeassistant.components.switch import SwitchEntity
from homeassistant.components.device_tracker.config_entry import TrackerEntity
from homeassistant.components.device_tracker.const import SourceType
from homeassistant.const import UnitOfTime,UnitOfLength,UnitOfSpeed,MATCH_ALL
from homeassistant.helpers.device_registry import DeviceInfo
from homeassistant.helpers import entity_registry as er
from homeassistant.helpers.event import async_track_state_change_event
from homeassistant.core import callback
from .presentation import SLOTS,UNASSIGNED,TRAFFIC_ERRORS
from . import DOMAIN

STATUS_OPTIONS=sorted(set(TRAFFIC_ERRORS.values())|{'optimal_model','within_tolerance','estimate','co_located','stationary_conflict','unsupported_geography','waiting_for_sources','waiting_for_gps','gps_changed_recalculating','waiting_for_osm_tiles','traffic_route_unavailable','search_area_exhausted','no_common_path','traffic_data_incomplete'})
DEPARTURE_OPTIONS=['stationary','already_together','leave_now','wait']
ATTRIBUTION='© OpenStreetMap contributors; traffic data © TomTom when enabled'
MODE_ICONS={'walking':'mdi:walk','car':'mdi:car','taxi':'mdi:taxi','stationary':'mdi:map-marker'}


class Base(CoordinatorEntity):
    _attr_has_entity_name=False
    def __init__(self,c,key,name,index=None):
        super().__init__(c);self.i=index;self._attr_unique_id=f'{c.entry.entry_id}_{key}'+(f'_{index+1}' if index is not None else '')
        self._attr_device_info=DeviceInfo(identifiers={(DOMAIN,c.entry.entry_id)},name='MeetUp',model='MeetUp v2')
        self._attr_name='MeetUp '+name if index is None else name
        self._attr_entity_registry_visible_default=index is None or index<c.count
        # HA treats an explicit entity_id as a suggestion for new registry entries.
        self.entity_id=f'{self._entity_domain}.meetup_{key}'+(f'_{index+1}' if index is not None else '')
    @property
    def active(self):return self.i is None or self.i<self.coordinator.count
    @property
    def name(self):
        if self.i is None:return self._attr_name
        source=self.coordinator.slots[self.i];state=self.coordinator.hass.states.get(source)
        return f'{self._attr_name} {state.name if state is not None else self.i+1}'
    @property
    def available(self):return self.active and super().available
    @property
    def snapshot(self):return self.coordinator.data or {}
    def field(self,key):
        if not self.active:return None
        value=self.snapshot.get(key)
        return value[self.i] if self.i is not None and isinstance(value,(tuple,list)) and self.i<len(value) else value if self.i is None else None
    @property
    def extra_state_attributes(self):
        if self.i is None or not self.active:return None
        c=self.coordinator;state=c.hass.states.get(c.slots[self.i])
        return {'source_entity_id':c.slots[self.i],'source_name':state.name if state else c.slots[self.i]}


class Metric(Base,SensorEntity):
    _entity_domain='sensor'
    _unrecorded_attributes=frozenset({MATCH_ALL})
    def __init__(self,c,key,name,field,index=None,unit=None,device_class=None):
        super().__init__(c,key,name,index);self.key=field;self._attr_native_unit_of_measurement=unit;self._attr_device_class=device_class
        options={'status':STATUS_OPTIONS,'departure_statuses':DEPARTURE_OPTIONS,'position_quality':['good','low','unknown']}.get(field)
        if options is not None:
            self._attr_device_class=SensorDeviceClass.ENUM;self._attr_options=options;self._attr_translation_key=key
    @property
    def native_value(self):
        if self.key=='position_quality' and self.active:
            p=self.coordinator.source_position(self.i)
            return 'unknown' if p is None or p.accuracy is None else 'good' if p.accurate else 'low'
        v=self.field(self.key)
        return round(v,3) if isinstance(v,float) else v
    @property
    def available(self):
        if self.key=='position_quality':return self.active and self.coordinator.slots[self.i]!=UNASSIGNED
        return super().available and self.field(self.key) is not None
    @property
    def extra_state_attributes(self):
        base=super().extra_state_attributes or {}
        if self.key=='position_quality' and self.active:
            p=self.coordinator.source_position(self.i)
            return {**base,'gps_accuracy_m':p.accuracy if p else None}
        if self.key=='path_km' and self.active:
            base['attribution']=ATTRIBUTION
            geo=self.field('paths');base['geojson']=geo
            if geo:
                for name,mode in (('walk','walk'),('car','car'),('snap','gps')):
                    base['geojson_'+name]={'type':'FeatureCollection','features':[f for f in geo['features'] if f['properties']['mode']==mode]}
        if self.key=='status':
            keys=('route_available','estimate','grouped_route_approximation','grouped_route_gap_seconds','gps_snapshot_superseded','gps_stale_sources','position_quality','within_tolerance','global_certified','proof_scope','conditional_map_within_tolerance','conditional_gap_seconds','search_pending','search_area_km2','loaded_tiles','map_deferred','map_reason','traffic_map_deferred','traffic_gps_recovery_assumed','traffic_gps_recovery_sources','position_assumption_uncertain','target_air_fallback','target_snap_sealed','target_parking_walk_meters','outside_source_lower_seconds','traffic_reason','traffic_data_incomplete','traffic_model_within_tolerance','traffic_lower_seconds','traffic_upper_seconds','traffic_green_nominal_individual_seconds','uncertainty_status','car_start_fallback','snap_recovered','target_recovered','clean','map_issues','settled_phase1','settled_phase2','grid_cells')
            base.update({k:self.snapshot[k] for k in keys if k in self.snapshot})
        return base


class Timestamp(Metric):
    _attr_entity_registry_enabled_default=False
    def __init__(self,c,key,name,field,index=None):super().__init__(c,key,name,field,index,device_class=SensorDeviceClass.TIMESTAMP)
    @property
    def native_value(self):
        value=self.field(self.key)
        return datetime.fromisoformat(value) if value else None


class SlotSelect(Base,SelectEntity):
    _entity_domain='select'
    def __init__(self,c,i,kind):
        self.kind=kind;super().__init__(c,'coordinate_source' if kind=='sources' else 'travel_mode','Coordinate source' if kind=='sources' else 'Travel mode',i)
    @property
    def options(self):
        c=self.coordinator
        if self.kind=='sources':
            registry=er.async_get(c.hass)
            return [UNASSIGNED]+sorted({s.entity_id for s in c.hass.states.async_all() if s.domain in ('person','device_tracker','zone') and not ((entry:=registry.async_get(s.entity_id)) and entry.platform==DOMAIN) and (s.entity_id==c.slots[self.i] or s.entity_id not in c.slots[:c.count])}|({c.slots[self.i]}-{UNASSIGNED}))
        return ['stationary'] if c.slots[self.i].startswith('zone.') else ['stationary','walking','car','taxi']
    @property
    def available(self):return self.active and (self.kind=='sources' or self.coordinator.slots[self.i]!=UNASSIGNED)
    @property
    def icon(self):return 'mdi:account-location' if self.kind=='sources' else MODE_ICONS.get(self.current_option,'mdi:map-marker')
    @property
    def current_option(self):
        c=self.coordinator
        if self.kind=='sources':return c.slots[self.i]
        return 'stationary' if c.slots[self.i].startswith('zone.') else c.modes[self.i]
    async def async_select_option(self,option):
        if option not in self.options:raise ValueError('invalid slot option')
        await self.coordinator.update_slot(self.kind,self.i,option)


class CountNumber(Base,NumberEntity):
    _entity_domain='number'
    _attr_native_min_value=2;_attr_native_max_value=4;_attr_native_step=1;_attr_icon='mdi:account-group'
    def __init__(self,c):super().__init__(c,'coordinate_source_count','Participant count')
    @property
    def available(self):return True
    @property
    def native_value(self):return self.coordinator.count
    async def async_set_native_value(self,value):await self.coordinator.update_count(value)


class SpeedNumber(Base,NumberEntity):
    _entity_domain='number'
    _attr_native_min_value=1.;_attr_native_max_value=12.;_attr_native_step=.1;_attr_native_unit_of_measurement=UnitOfSpeed.KILOMETERS_PER_HOUR
    def __init__(self,c,i):super().__init__(c,'walking_speed','Walking speed',i)
    @property
    def native_value(self):return self.coordinator.speeds[self.i]
    @property
    def available(self):return self.active and self.coordinator.slots[self.i]!=UNASSIGNED and not self.coordinator.slots[self.i].startswith('zone.') and self.coordinator.modes[self.i]!='stationary'
    async def async_set_native_value(self,value):await self.coordinator.update_slot('speeds',self.i,value)


class TrafficSwitch(Base,SwitchEntity):
    _entity_domain='switch'
    def __init__(self,c,i):super().__init__(c,'traffic','Traffic',i)
    @property
    def is_on(self):return self.coordinator.traffic[self.i]
    @property
    def available(self):return self.active and self.coordinator.slots[self.i]!=UNASSIGNED and self.coordinator.modes[self.i] in ('car','taxi') and not self.coordinator.slots[self.i].startswith('zone.')
    async def async_turn_on(self,**kwargs):await self.coordinator.update_slot('traffic',self.i,True)
    async def async_turn_off(self,**kwargs):await self.coordinator.update_slot('traffic',self.i,False)


class Location(Base,TrackerEntity):
    _entity_domain='device_tracker'
    _attr_source_type=SourceType.GPS
    _unrecorded_attributes=frozenset({MATCH_ALL})
    def __init__(self,c,i=None):
        super().__init__(c,'meeting_point' if i is None else 'coordinate_source','Meeting point' if i is None else 'Coordinate source',i)
        self._source_id=None;self._unsub_source=None
    async def async_added_to_hass(self):
        await super().async_added_to_hass();self._bind_source()
        self.async_on_remove(self._unbind_source)
    @callback
    def _unbind_source(self):
        if self._unsub_source:self._unsub_source();self._unsub_source=None
    @callback
    def _bind_source(self):
        source=self.coordinator.slots[self.i] if self.i is not None and self.active else None
        if source==self._source_id:return
        self._unbind_source();self._source_id=source
        if source and source!=UNASSIGNED:self._unsub_source=async_track_state_change_event(self.hass,[source],self._source_changed)
    @callback
    def _source_changed(self,event):self.async_write_ha_state()
    @callback
    def _handle_coordinator_update(self):
        self._bind_source();super()._handle_coordinator_update()
    @property
    def entity_picture(self):
        state=self.coordinator.hass.states.get(self.coordinator.slots[self.i]) if self.i is not None and self.active else None
        return state.attributes.get('entity_picture') if state else None
    @property
    def icon(self):
        if self.i is None:return 'mdi:map-marker-check'
        c=self.coordinator;return MODE_ICONS.get('stationary' if c.slots[self.i].startswith('zone.') else c.modes[self.i],'mdi:map-marker')
    @property
    def extra_state_attributes(self):
        return {**(super().extra_state_attributes or {}),'attribution':ATTRIBUTION}
    @property
    def position(self):
        if self.i is None:
            if not self.snapshot.get('route_available'):return None
            return self.snapshot.get('latitude'),self.snapshot.get('longitude')
        p=self.coordinator.source_position(self.i);return p.point if p is not None else None
    @property
    def latitude(self):return self.position[0] if self.position else None
    @property
    def longitude(self):return self.position[1] if self.position else None
    @property
    def location_accuracy(self):
        if self.i is None:return int(self.snapshot.get('meeting_accuracy_m') or 0)
        p=self.coordinator.source_position(self.i);return int(p.accuracy or 0) if p else 0
    @property
    def available(self):return (self.active if self.i is not None else super().available) and self.position is not None and self.latitude is not None and self.longitude is not None


def sensors(c):
    duration=SensorDeviceClass.DURATION
    out=[Metric(c,'meeting_status','Status','status'),Metric(c,'meeting_time','Meeting time','travel_seconds',unit=UnitOfTime.SECONDS,device_class=duration),Metric(c,'time_uncertainty','Time uncertainty','time_uncertainty_seconds',unit=UnitOfTime.SECONDS,device_class=duration),Metric(c,'optimal_time_uncertainty','Optimal time uncertainty','optimal_time_uncertainty_seconds',unit=UnitOfTime.SECONDS,device_class=duration),Metric(c,'meeting_accuracy','Meeting accuracy','meeting_accuracy_m',unit=UnitOfLength.METERS)]
    out.append(Timestamp(c,'meeting_timestamp','Meeting timestamp','meeting_timestamp'))
    for i in range(SLOTS):
        out.append(Metric(c,'position_quality','Position quality','position_quality',i))
        out.append(Timestamp(c,'departure_timestamp','Departure timestamp','departure_timestamps',i))
        out.extend((Metric(c,'individual_time','Individual time','individual_seconds',i,UnitOfTime.SECONDS,duration),Metric(c,'departure_status','Departure status','departure_statuses',i),Metric(c,'departure_delay','Departure delay','departure_delays_seconds',i,UnitOfTime.SECONDS,duration),Metric(c,'path','Path length','path_km',i,UnitOfLength.KILOMETERS)))
    return out
