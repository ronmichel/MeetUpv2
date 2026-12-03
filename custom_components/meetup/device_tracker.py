from .entities import Location

async def async_setup_entry(hass,entry,async_add_entities):
    c=entry.runtime_data;async_add_entities([Location(c)]+[Location(c,i) for i in range(c.count)])
