from .entities import sensors

async def async_setup_entry(hass,entry,async_add_entities):
    async_add_entities(sensors(entry.runtime_data))
