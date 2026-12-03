# MeetUpv2 v0.3.0 — Infrastructure

Package 2: optional PBF accelerator with cancellable index build, coverage versioning and incomplete-extract fallback; protected shared tile LRU, persistent Overpass cooldown and conflict repair; separate UTC monthly TomTom quotas, shared same-key acquisitions, TTL, stationary pause and four traffic strategies. Includes the three routing follow-up fixes for flexible minimax recovery, direct target radius and isolated target walking components.

99 offline regression tests passed before release preparation. No new runtime modules or dependencies. Fresh installation recommended; regional PBF, live traffic and HA soak validation remain open. Active tiles may exceed the soft cache cap; incomplete extracts with unknown extent are rejected conservatively. Raster-only traffic is an estimate.
