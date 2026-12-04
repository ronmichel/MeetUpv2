"""Native HA configuration, with separate stable slots and routing settings."""
import voluptuous as vol
from urllib.parse import urlsplit
from homeassistant import config_entries
from homeassistant.helpers import selector
from . import DOMAIN
from .presentation import slot_settings,UNASSIGNED,SLOTS
from homeassistant.helpers import entity_registry as er


def schema(defaults=None,*,setup=True):
    d=defaults or {}
    def opt(key,value):return vol.Optional(key,default=d.get(key,value))
    class IntegerBox(selector.NumberSelector):
        def __call__(self,data):
            value=super().__call__(data)
            if not value.is_integer():raise vol.Invalid('expected a whole number')
            return int(value)
    def box(lo,hi,step=1):
        cls=IntegerBox if step==1 else selector.NumberSelector
        return cls(selector.NumberSelectorConfig(min=lo,max=hi,step=step,mode=selector.NumberSelectorMode.BOX))
    sources={opt('sources',[]):selector.EntitySelector(selector.EntitySelectorConfig(domain=['person','device_tracker','zone'],multiple=True))} if setup else {}
    return vol.Schema({**sources,
        opt('max_snap',100):box(1,1000,'any'),
        opt('car_gps_recovery_m',500):box(0,2000,'any'),
        opt('target_recovery_m',500):box(0,2000,'any'),
        opt('optimization_tolerance',10):box(0,300,'any'),
        opt('max_area',600):box(1,4096,'any'),
        opt('refresh_seconds',15):box(5,3600),
        opt('max_gps_age_seconds',0):box(0,86400),
        opt('slow_log_seconds',30):box(0,3600),
        opt('movement_m',5):box(0,100,'any'),
        opt('pbf_path',''):str,opt('pbf_coverage',''):str,opt('pbf_index_dir',''):str,
        opt('cache_days',7):box(1,90),
        opt('cache_max_mib',256):box(16,16384),
        opt('max_response_mib',10):box(1,256),
        opt('overpass_url','https://overpass-api.de/api/interpreter'):str,opt('overpass_fallbacks','auto'):str,
        opt('tomtom_key',''):selector.TextSelector(selector.TextSelectorConfig(type=selector.TextSelectorType.PASSWORD)),
        opt('overpass_requests',60):box(1,10000),
        opt('overpass_bytes',52428800):box(1,10000000000),
        opt('traffic_zoom',13):box(12,14),
        opt('traffic_strategy','vector'):vol.In(('vector','hybrid','raster_first','raster')),
        opt('traffic_vector_limit',190000):box(0,1000000),
        opt('traffic_raster_limit',190000):box(0,1000000),
        opt('traffic_reset_day',1):box(1,28),
        opt('traffic_ttl',300):box(60,300),
        opt('traffic_refresh_stationary',False):bool,
        opt('traffic_geometry_cache_mib',16):box(0,128),
    })


def error(data,hass,exclude=None):
    sources=[s for s in data.get('sources',()) if s!=UNASSIGNED]
    registry=er.async_get(hass)
    if len(sources)>SLOTS or len(set(sources))!=len(sources) or any((entry:=registry.async_get(s)) and entry.platform==DOMAIN for s in sources) or data.get('pbf_coverage') and not data.get('pbf_path'):return 'invalid_sources'
    urls=[data.get('overpass_url','')]
    if data.get('overpass_fallbacks','auto')!='auto':urls.extend(x.strip() for x in data.get('overpass_fallbacks','').split(',') if x.strip())
    try:
        if any(urlsplit(x).scheme!='https' or not urlsplit(x).hostname or urlsplit(x).username or urlsplit(x).password for x in urls):return 'invalid_endpoint'
    except ValueError:return 'invalid_endpoint'
    key=data.get('tomtom_key')
    if key:
        for entry in hass.config_entries.async_entries(DOMAIN):
            if entry.entry_id==exclude:continue
            old={**entry.data,**entry.options}
            if old.get('tomtom_key')==key and any(old.get(k,v)!=data.get(k,v) for k,v in (('traffic_vector_limit',190000),('traffic_raster_limit',190000),('traffic_reset_day',1))):return 'traffic_account_conflict'
    return None


class MeetUpConfigFlow(config_entries.ConfigFlow,domain=DOMAIN):
    VERSION=1
    async def async_step_user(self,user_input=None):
        problem=None
        if user_input is not None:
            sources=[s for s in (user_input.get('sources') or ()) if s and s!=UNASSIGNED]
            user_input={**user_input,'sources':sources,'source_count':max(2,len(sources))}
            problem=error(user_input,self.hass)
            if not problem:return self.async_create_entry(title='MeetUp',data=slot_settings(user_input))
        return self.async_show_form(step_id='user',data_schema=schema(user_input),errors={'base':problem} if problem else {})
    @staticmethod
    def async_get_options_flow(config_entry):return MeetUpOptionsFlow()


class MeetUpOptionsFlow(config_entries.OptionsFlow):
    async def async_step_init(self,user_input=None):
        old=slot_settings({**self.config_entry.data,**self.config_entry.options})
        problem=error({**old,**user_input},self.hass,self.config_entry.entry_id) if user_input is not None else None
        if user_input is not None and not problem:
            return self.async_create_entry(title='',data=slot_settings({**old,**user_input}))
        return self.async_show_form(step_id='init',data_schema=schema(user_input or old,setup=False),errors={'base':problem} if problem else {})
