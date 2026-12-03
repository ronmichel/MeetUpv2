from .entities import SpeedNumber,CountNumber

async def async_setup_entry(hass,entry,async_add_entities):
    c=entry.runtime_data;async_add_entities([CountNumber(c)]+[SpeedNumber(c,i) for i in range(4)])
