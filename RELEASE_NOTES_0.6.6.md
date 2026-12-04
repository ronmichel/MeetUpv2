# MeetUpv2 v0.6.6 — Fast bounded Overpass batch acquisition

- Request compact, non-overlapping rectangles of up to 12 z13 tiles, slice complete ways, node data and turn restrictions back into the existing tile cache, and persist completed batches immediately.
- Warm a provider-independent connected corridor of up to 24 tiles; acquire ranked frontier batches of up to 12 tiles, preserving the existing routing and conditional map-proof algorithms.
- Prefer cache and local PBF data. Use up to two distinct Overpass hosts concurrently with shared request and response-body byte budgets, persistent Retry-After, bounded gzip decode, and one bounded split on response size or HTTP 504. Initial reservations up to 4 MiB can grow within the budget.
- Narrow Overpass queries to routing and obstacle data; use 12 s server / up to 15 s socket timeouts and a cooperative 25 s acquisition deadline. In-flight operations may exceed the deadline.
- New setup defaults: 50 MiB rolling daily download budget and 600 km² search area. Existing saved settings are unchanged.
- Unify single/batch acquisition, conflict repair and cache freshness checks. Retain regression tests from the superseded parallel-download PR #17.

No new runtime modules, dependencies or cache-format migration. Offline validation and synthetic benchmarks do not establish live Overpass latency or complete regional data equivalence. Public Overpass is a shared service; use a local PBF or private endpoint for sustained large workloads.
