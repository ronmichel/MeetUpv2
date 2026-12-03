"""MeetUp clean-slate integration. Pure routing modules are importable offline."""

DOMAIN='meetup'
PLATFORMS=('sensor','select','number','switch','device_tracker')


def _config_schema(config):
    """Config-entry-only setup; keep routing imports usable without HA."""
    from homeassistant.helpers import config_validation as cv
    return cv.config_entry_only_config_schema(DOMAIN)(config)


CONFIG_SCHEMA = _config_schema


async def async_setup(hass,config):
    import voluptuous as vol
    from homeassistant.helpers.service import async_register_admin_service
    from homeassistant.config_entries import ConfigEntryState
    from homeassistant.exceptions import HomeAssistantError
    async def service(call):
        entries=[e for e in hass.config_entries.async_entries(DOMAIN)
                 if e.state==ConfigEntryState.LOADED and (not call.data.get('entry_id') or e.entry_id==call.data['entry_id'])]
        if not entries:raise HomeAssistantError('No matching loaded MeetUp entry')
        for entry in entries:await entry.runtime_data.recalculate(clear=call.service=='clear_cache')
    schema=vol.Schema({vol.Optional('entry_id'):str})
    hass.services.async_register(DOMAIN,'recalculate',service,schema=schema)
    async_register_admin_service(hass,DOMAIN,'clear_cache',service,schema=schema)
    return True


async def async_setup_entry(hass,entry):
    from .coordinator import MeetingCoordinator
    coordinator=MeetingCoordinator(hass,entry)
    entry.runtime_data=coordinator
    entry.async_on_unload(coordinator.close)
    try:await coordinator.async_config_entry_first_refresh()
    except BaseException:
        coordinator.close();raise
    await hass.config_entries.async_forward_entry_setups(entry,PLATFORMS)
    coordinator.bind_sources();coordinator.sync_visibility()
    entry.async_on_unload(entry.add_update_listener(_reload))
    return True


async def _reload(hass,entry):
    from .presentation import slot_settings
    coordinator=entry.runtime_data;new=slot_settings({**entry.data,**entry.options})
    if new==coordinator.settings:return
    slots={'sources','source_count','modes','speeds','traffic'}
    changed={k for k in new.keys()|coordinator.settings.keys() if new.get(k)!=coordinator.settings.get(k)}
    if changed<=slots:
        coordinator.apply_slots(new)
        await coordinator.async_request_refresh()
    else:await hass.config_entries.async_reload(entry.entry_id)


async def async_unload_entry(hass,entry):
    entry.runtime_data.cancel()
    ok=await hass.config_entries.async_unload_platforms(entry,PLATFORMS)
    return ok
