# MeetUpv2 v0.2.1 — Package 1 hotfix

- Fixed Taxi targets use forward ACCESS/RIDE/EGRESS A* rather than flooding a reverse walking field at remote stops.
- Distant zero-drive egress no longer suppresses confirmed GPS recovery; complete unmonitored vector evidence counts as open. Recovery retains coverage and the pinned traffic session.
- Walking-recovery certificates check skipped components, not the replacement main network.
- Guarded direct target connectors use bounded near-anchor or extended remote-anchor domains. Connected legal parking/service roads remain reachable.

No new runtime modules or dependencies. No Package 2 infrastructure changes. Regional live validation remains open.
