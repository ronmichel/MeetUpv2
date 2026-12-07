# MeetUpv2 v0.6.2 — Stable entity IDs and names

All entity classes now expose Home Assistant's actual suggested_object_id property, keeping new registry IDs independent of participant names. Assigned slot labels use only the function and current source name; unassigned slots use the slot number. Unique IDs are unchanged. Existing registry IDs and user-customized names are respected: previously created IDs can be renamed in HA, or recreate the config entry for a clean registration. No routing changes, migration logic, or dependencies.
