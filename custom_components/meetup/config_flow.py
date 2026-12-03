"""Native HA configuration, with separate stable slots and routing settings."""
import voluptuous as vol
from homeassistant import config_entries
from homeassistant.helpers import selector
from . import DOMAIN


def schema(defaults=None):
    d=defaults or {}
    def opt(key,value):return vol.Optional(key,default=d.get(key,value))
    return vol.Schema({
        vol.Required('sources',default=d.get('sources',[])):selector.EntitySelector(selector.EntitySelectorConfig(domain=['person','device_tracker','zone'],multiple=True)),
        opt('max_snap',100):vol.All(vol.Coerce(float),vol.Range(min=1,max=1000)),
        opt('car_gps_recovery_m',500):vol.All(vol.Coerce(float),vol.Range(min=0,max=2000)),
        opt('target_recovery_m',500):vol.All(vol.Coerce(float),vol.Range(min=0,max=2000)),
        opt('optimization_tolerance',10):vol.All(vol.Coerce(float),vol.Range(min=0,max=300)),
        opt('max_area',400):vol.All(vol.Coerce(float),vol.Range(min=1,max=4096)),
        opt('refresh_seconds',15):vol.All(vol.Coerce(int),vol.Range(min=5,max=3600)),
        opt('movement_m',5):vol.All(vol.Coerce(float),vol.Range(min=0,max=100)),
        opt('pbf_path',''):str,opt('pbf_coverage',''):str,opt('pbf_index_dir',''):str,
        opt('cache_days',7):vol.All(vol.Coerce(int),vol.Range(min=1,max=90)),
        opt('cache_max_mib',256):vol.All(vol.Coerce(int),vol.Range(min=16,max=16384)),
        opt('max_response_mib',10):vol.All(vol.Coerce(int),vol.Range(min=1,max=256)),
        opt('overpass_url','https://overpass-api.de/api/interpreter'):str,opt('overpass_fallbacks','auto'):str,
        opt('tomtom_key',''):selector.TextSelector(selector.TextSelectorConfig(type=selector.TextSelectorType.PASSWORD)),
        opt('overpass_requests',24):vol.All(vol.Coerce(int),vol.Range(min=1,max=10000)),
        opt('overpass_bytes',10485760):vol.All(vol.Coerce(int),vol.Range(min=1,max=10000000000)),
        opt('traffic_zoom',13):vol.All(vol.Coerce(int),vol.Range(min=12,max=14)),
        opt('traffic_strategy','vector'):vol.In(('vector','hybrid','raster_first','raster')),
        opt('traffic_vector_limit',190000):vol.All(vol.Coerce(int),vol.Range(min=0,max=1000000)),
        opt('traffic_raster_limit',190000):vol.All(vol.Coerce(int),vol.Range(min=0,max=1000000)),
        opt('traffic_reset_day',1):vol.All(vol.Coerce(int),vol.Range(min=1,max=28)),
        opt('traffic_ttl',300):vol.All(vol.Coerce(int),vol.Range(min=60,max=300)),
        opt('traffic_refresh_stationary',False):bool,
    })


def valid(data):return 2<=len(data['sources'])<=4 and len(set(data['sources']))==len(data['sources']) and (not data.get('pbf_coverage') or bool(data.get('pbf_path')))


class MeetUpConfigFlow(config_entries.ConfigFlow,domain=DOMAIN):
    VERSION=1
    async def async_step_user(self,user_input=None):
        if user_input is not None and valid(user_input):
            n=len(user_input['sources']);user_input.update(modes=['walking']*n,speeds=[5.]*n,traffic=[False]*n)
            return self.async_create_entry(title='MeetUp',data=user_input)
        return self.async_show_form(step_id='user',data_schema=schema(user_input),errors={'base':'invalid_sources'} if user_input is not None else {})
    @staticmethod
    def async_get_options_flow(config_entry):return MeetUpOptionsFlow()


class MeetUpOptionsFlow(config_entries.OptionsFlow):
    async def async_step_init(self,user_input=None):
        old={**self.config_entry.data,**self.config_entry.options}
        if user_input is not None and valid(user_input):
            n=len(user_input['sources'])
            for k,default in (('modes','walking'),('speeds',5.),('traffic',False)):
                user_input[k]=(list(old.get(k,()))+[default]*n)[:n]
            return self.async_create_entry(title='',data=user_input)
        return self.async_show_form(step_id='init',data_schema=schema(old),errors={'base':'invalid_sources'} if user_input is not None else {})
