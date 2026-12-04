"""Native HA Core smoke test. Run in an isolated official HA container, no network."""
import asyncio
import json
import shutil
import tempfile
import time
from pathlib import Path

from homeassistant import bootstrap, loader
from homeassistant.config_entries import ConfigEntryState
from homeassistant.core import HomeAssistant
from homeassistant.helpers import entity_registry as er

ROOT=Path(__file__).resolve().parents[1]


async def smoke(directory):
    shutil.copytree(ROOT/'custom_components',directory/'custom_components')
    hass=HomeAssistant(str(directory))
    loader.async_setup(hass)
    hass.config.skip_pip=True
    try:
        assert await bootstrap.async_from_config_dict({'homeassistant':{'name':'MeetUp test','latitude':48.1,'longitude':11.3,'elevation':500,'unit_system':'metric','time_zone':'Europe/Berlin'}},hass) is not None
        await hass.async_start()
        from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
        from custom_components.meetup.tiles import TileDisk,TileRecord
        from custom_components.meetup.diagnostics import async_get_config_entry_diagnostics
        key=point_tile((48.1,11.3));s,w,n,e=tile_bbox(key)
        a=((s+n)/2,(w+e)/2);points=[destination(a,90,i*100.) for i in range(4)]
        elements=tuple([dict(type='node',id=i+1,lat=p[0],lon=p[1]) for i,p in enumerate(points)]+[dict(type='way',id=1,nodes=[1,2,3,4],tags={'highway':'residential','maxspeed':'36'})])
        await hass.async_add_executor_job(TileDisk(directory/'meetupv2').write,TileRecord(key,elements,time.time(),'fixture'))
        def source(i,p):
            hass.states.async_set(f'device_tracker.fixture_{i}','home',{'latitude':p[0],'longitude':p[1],'gps_accuracy':3,'source_type':'gps','friendly_name':f'Fixture {i}','entity_picture':'/local/fixture.png'})
        for i,p in enumerate(points):source(i,p)
        form=await hass.config_entries.flow.async_init('meetup',context={'source':'user'})
        fields={str(k):v for k,v in form['data_schema'].schema.items()}
        assert 'source_count' not in fields
        assert fields['sources'].serialize()['selector']['entity']['multiple']
        for name in ('max_snap','max_area','refresh_seconds','overpass_bytes','traffic_vector_limit'):
            assert fields[name].serialize()['selector']['number']['mode']=='box'
        # Both serialized selectors and their actual validated types matter.
        for name,value in [('refresh_seconds',15.0),('traffic_zoom',13.0),('cache_days',7.0),('overpass_bytes',10485760.0)]:
            assert type(fields[name](value)) is int
            try:fields[name](value+.5)
            except Exception:pass
            else:raise AssertionError(f'{name} accepted a fractional value')
        assert fields['max_snap'](10.5)==10.5
        result=await hass.config_entries.flow.async_configure(form['flow_id'],{'sources':[],'max_area':1,'max_snap':10,'slow_log_seconds':0})
        assert result['type']=='create_entry',result['type']
        entry=result['result']
        await hass.async_block_till_done()
        assert entry.state==ConfigEntryState.LOADED,entry.state
        c=entry.runtime_data
        assert all(type(entry.data[name]) is int for name in ('refresh_seconds','traffic_zoom','cache_days','overpass_bytes','slow_log_seconds'))
        registry=er.async_get(hass)
        def entity(domain,key):
            value=registry.async_get_entity_id(domain,'meetup',f'{entry.entry_id}_{key}')
            assert value==f'{domain}.meetup_{key}',(key,value)
            return value
        def label(entity_id):
            # Newer HA versions automatically include the device name in
            # the full friendly_name; the entity label itself stays unprefixed.
            return hass.states.get(entity_id).attributes['friendly_name'].removeprefix('MeetUp ')
        async def service(domain,name,**data):
            await hass.services.async_call(domain,name,data,blocking=True)
            await hass.async_block_till_done()
        count=entity('number','coordinate_source_count')
        slots=[entity('select',f'coordinate_source_{i}') for i in range(1,5)]
        assert c.data['status']=='waiting_for_sources'
        delay=entity('sensor','departure_delay_1')
        assert label(delay)=='Departure delay 1'
        assert registry.async_get(slots[2]).hidden_by==er.RegistryEntryHider.INTEGRATION
        await service('number','set_value',entity_id=count,value=4)
        assert c.count==4 and entry.runtime_data is c
        assert registry.async_get(slots[2]).hidden_by is None
        for i,slot in enumerate(slots):await service('select','select_option',entity_id=slot,option=f'device_tracker.fixture_{i}')
        assert c.data['route_available'],c.data.get('status')
        assert label(delay)=='Departure delay Fixture 0'
        await service('number','set_value',entity_id=count,value=2)
        assert c.count==2 and registry.async_get(slots[2]).hidden_by==er.RegistryEntryHider.INTEGRATION
        assert 'device_tracker.fixture_2' in hass.states.get(slots[1]).attributes['options']
        await service('select','select_option',entity_id=slots[1],option='device_tracker.fixture_2')
        assert c.slots[2]=='__unassigned__'
        delay2=entity('sensor','departure_delay_2')
        assert label(delay2)=='Departure delay Fixture 2'
        tracker=entity('device_tracker','coordinate_source_1')
        p=destination(points[0],90,1.)
        source(0,p);await hass.async_block_till_done()
        state=hass.states.get(tracker)
        assert abs(state.attributes['latitude']-p[0])<1e-8
        assert abs(state.attributes['longitude']-p[1])<1e-8
        assert state.attributes['entity_picture']=='/local/fixture.png'
        await service('select','select_option',entity_id=entity('select','travel_mode_1'),option='car')
        assert c.modes[0]=='car' and c.data['route_available']
        diag=await async_get_config_entry_diagnostics(hass,entry)
        raw=json.dumps(diag,allow_nan=False)
        assert 'device_tracker.fixture_' not in raw and 'latitude' not in raw and 'longitude' not in raw
        assert hass.services.has_service('meetup','clear_cache')
        assert await hass.config_entries.async_reload(entry.entry_id)
        await hass.async_block_till_done()
        assert entry.state==ConfigEntryState.LOADED and entry.runtime_data is not c and c._closed
        assert entry.runtime_data.count==2 and entry.runtime_data.slots[2]=='__unassigned__'
        assert entity('sensor','departure_delay_2')==delay2
        assert label(delay2)=='Departure delay Fixture 2'
        # Clean registration with assigned sources must not use their names.
        await hass.config_entries.async_remove(entry.entry_id)
        form=await hass.config_entries.flow.async_init('meetup',context={'source':'user'})
        result=await hass.config_entries.flow.async_configure(form['flow_id'],{'sources':['device_tracker.fixture_0','device_tracker.fixture_1','device_tracker.fixture_2'],'max_area':1,'max_snap':10,'slow_log_seconds':0})
        assert result['type']=='create_entry'
        entry=result['result'];await hass.async_block_till_done()
        assert entry.state==ConfigEntryState.LOADED
        assert entry.runtime_data.count==3
        assert registry.async_get(entity('select','coordinate_source_3')).hidden_by is None
        assert registry.async_get(entity('select','coordinate_source_4')).hidden_by==er.RegistryEntryHider.INTEGRATION
        assert entity('sensor','departure_delay_1')=='sensor.meetup_departure_delay_1'
        assert label('sensor.meetup_departure_delay_1')=='Departure delay Fixture 0'
        assert await hass.config_entries.async_unload(entry.entry_id)
        assert entry.state==ConfigEntryState.NOT_LOADED
        print('Native HA smoke: setup, routing, slot services, hidden registry, live tracker, diagnostics, reload and unload passed',flush=True)
    finally:
        await hass.async_stop(force=True)


async def main():
    with tempfile.TemporaryDirectory(prefix='meetup-ha-') as name:
        await asyncio.wait_for(smoke(Path(name)),timeout=180)


if __name__=='__main__':asyncio.run(main())
