"""MeetUp clean-slate integration. Pure routing modules are importable offline."""

DOMAIN='meetup'
PLATFORMS=('sensor','select','number','switch','device_tracker')


async def async_setup_entry(hass,entry):
    from .coordinator import MeetingCoordinator
    coordinator=MeetingCoordinator(hass,entry)
    entry.runtime_data=coordinator
    await coordinator.async_config_entry_first_refresh()
    await hass.config_entries.async_forward_entry_setups(entry,PLATFORMS)
    entry.async_on_unload(entry.add_update_listener(_reload))
    return True


async def _reload(hass,entry):
    await hass.config_entries.async_reload(entry.entry_id)


async def async_unload_entry(hass,entry):
    entry.runtime_data.cancel()
    ok=await hass.config_entries.async_unload_platforms(entry,PLATFORMS)
    return ok
