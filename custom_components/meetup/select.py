from .entities import SlotSelect

async def async_setup_entry(hass,entry,async_add_entities):
    c=entry.runtime_data
    async_add_entities(SlotSelect(c,i,k) for i in range(4) for k in ('sources','modes'))
