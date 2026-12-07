# MeetUpv2 v0.6.3 — Exact entity ID suggestions across HA versions

Use explicit fully qualified entity ID suggestions for all five HA platforms rather than relying on object-ID calculation, which prepends the device name on HA 2026.11. Keeps the participant-independent meetup_<key>_<slot> IDs and clean dynamic labels from v0.6.2. Existing registry IDs and custom names are respected. No routing changes, migrations or dependencies.
