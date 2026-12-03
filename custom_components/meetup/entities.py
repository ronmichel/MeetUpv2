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
from . import DOMAIN


class Base(CoordinatorEntity):
    _attr_has_entity_name=False
    def __init__(self,c,key,name,index=None):
        super().__init__(c);self.i=index;self._attr_unique_id=f'{c.entry.entry_id}_{key}'+(f'_{index+1}' if index is not None else '')
        self._attr_device_info=DeviceInfo(identifiers={(DOMAIN,c.entry.entry_id)},name='MeetUp',model='MeetUp v2')
        self._attr_name='MeetUp '+name+(f' {index+1}' if index is not None else '')
        self._attr_suggested_object_id='meetup_'+key+(f'_{index+1}' if index is not None else '')
    @property
    def snapshot(self):return self.coordinator.data or {}
    def field(self,key):
        value=self.snapshot.get(key)
        return value[self.i] if self.i is not None and isinstance(value,(tuple,list)) and self.i<len(value) else value if self.i is None else None
    @property
    def extra_state_attributes(self):
        if self.i is None:return None
        c=self.coordinator;state=c.hass.states.get(c.slots[self.i])
        return {'source_entity_id':c.slots[self.i],'source_name':state.name if state else c.slots[self.i]}


class Metric(Base,SensorEntity):
    _unrecorded_attributes=frozenset({MATCH_ALL})
    def __init__(self,c,key,name,field,index=None,unit=None,device_class=None):
        super().__init__(c,key,name,index);self.key=field;self._attr_native_unit_of_measurement=unit;self._attr_device_class=device_class
    @property
    def native_value(self):
        v=self.field(self.key)
        return round(v,3) if isinstance(v,float) else v
    @property
    def available(self):return super().available and self.field(self.key) is not None
    @property
    def extra_state_attributes(self):
        base=super().extra_state_attributes or {}
        if self.key=='path_km':
            geo=self.field('paths');base['geojson']=geo
            if geo:
                for name,mode in (('walk','walk'),('car','car'),('snap','gps')):
                    base['geojson_'+name]={'type':'FeatureCollection','features':[f for f in geo['features'] if f['properties']['mode']==mode]}
        if self.key=='status':
            keys=('route_available','estimate','grouped_route_approximation','grouped_route_gap_seconds','within_tolerance','global_certified','proof_scope','conditional_map_within_tolerance','conditional_gap_seconds','search_pending','search_area_km2','loaded_tiles','map_deferred','map_reason','traffic_map_deferred','traffic_gps_recovery_assumed','traffic_gps_recovery_sources','position_assumption_uncertain','target_air_fallback','target_snap_sealed','target_parking_walk_meters','outside_source_lower_seconds','traffic_reason','traffic_data_incomplete','traffic_model_within_tolerance','traffic_lower_seconds','traffic_upper_seconds','traffic_green_nominal_individual_seconds','uncertainty_status','car_start_fallback','snap_recovered','target_recovered','clean','map_issues','settled_phase1','settled_phase2','grid_cells')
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
    def __init__(self,c,i,kind):
        self.kind=kind;super().__init__(c,'coordinate_source' if kind=='sources' else 'travel_mode','Coordinate source' if kind=='sources' else 'Travel mode',i)
    @property
    def options(self):
        c=self.coordinator
        if self.kind=='sources':return sorted({s.entity_id for s in c.hass.states.async_all() if s.domain in ('person','device_tracker','zone') and not s.entity_id.startswith('device_tracker.meetup_') and (s.entity_id==c.slots[self.i] or s.entity_id not in c.slots)}|{c.slots[self.i]})
        return ['stationary'] if c.slots[self.i].startswith('zone.') else ['stationary','walking','car','taxi']
    @property
    def current_option(self):
        c=self.coordinator
        if self.kind=='sources':return c.slots[self.i]
        return 'stationary' if c.slots[self.i].startswith('zone.') else c.modes[self.i]
    async def async_select_option(self,option):
        if option not in self.options:raise ValueError('invalid slot option')
        await self.coordinator.update_slot(self.kind,self.i,option)


class SpeedNumber(Base,NumberEntity):
    _attr_native_min_value=1.;_attr_native_max_value=12.;_attr_native_step=.1;_attr_native_unit_of_measurement=UnitOfSpeed.KILOMETERS_PER_HOUR
    def __init__(self,c,i):super().__init__(c,'walking_speed','Walking speed',i)
    @property
    def native_value(self):return self.coordinator.speeds[self.i]
    @property
    def available(self):return super().available and not self.coordinator.slots[self.i].startswith('zone.') and self.coordinator.modes[self.i]!='stationary'
    async def async_set_native_value(self,value):await self.coordinator.update_slot('speeds',self.i,value)


class TrafficSwitch(Base,SwitchEntity):
    def __init__(self,c,i):super().__init__(c,'traffic','Traffic',i)
    @property
    def is_on(self):return self.coordinator.traffic[self.i]
    @property
    def available(self):return super().available and self.coordinator.modes[self.i] in ('car','taxi') and not self.coordinator.slots[self.i].startswith('zone.')
    async def async_turn_on(self,**kwargs):await self.coordinator.update_slot('traffic',self.i,True)
    async def async_turn_off(self,**kwargs):await self.coordinator.update_slot('traffic',self.i,False)


class Location(Base,TrackerEntity):
    _attr_source_type=SourceType.GPS
    def __init__(self,c,i=None):super().__init__(c,'meeting_point' if i is None else 'coordinate_source','Meeting point' if i is None else 'Coordinate source',i)
    @property
    def position(self):
        if self.i is None:
            if not self.snapshot.get('route_available'):return None
            return self.snapshot.get('latitude'),self.snapshot.get('longitude')
        p=self.field('source_points');return p if p is not None else None
    @property
    def latitude(self):return self.position[0] if self.position else None
    @property
    def longitude(self):return self.position[1] if self.position else None
    @property
    def location_accuracy(self):return int(self.snapshot.get('meeting_accuracy_m') or 0) if self.i is None else int(self.field('gps_accuracy_m') or 0)
    @property
    def available(self):return super().available and self.position is not None and self.latitude is not None and self.longitude is not None


def sensors(c):
    duration=SensorDeviceClass.DURATION
    out=[Metric(c,'meeting_status','Status','status'),Metric(c,'meeting_time','Meeting time','travel_seconds',unit=UnitOfTime.SECONDS,device_class=duration),Metric(c,'time_uncertainty','Time uncertainty','time_uncertainty_seconds',unit=UnitOfTime.SECONDS,device_class=duration),Metric(c,'optimal_time_uncertainty','Optimal time uncertainty','optimal_time_uncertainty_seconds',unit=UnitOfTime.SECONDS,device_class=duration),Metric(c,'meeting_accuracy','Meeting accuracy','meeting_accuracy_m',unit=UnitOfLength.METERS)]
    out.append(Timestamp(c,'meeting_timestamp','Meeting timestamp','meeting_timestamp'))
    for i in range(c.count):
        out.append(Timestamp(c,'departure_timestamp','Departure timestamp','departure_timestamps',i))
        out.extend((Metric(c,'individual_time','Individual time','individual_seconds',i,UnitOfTime.SECONDS,duration),Metric(c,'departure_status','Departure status','departure_statuses',i),Metric(c,'departure_delay','Departure delay','departure_delays_seconds',i,UnitOfTime.SECONDS,duration),Metric(c,'path','Path length','path_km',i,UnitOfLength.KILOMETERS)))
    return out
