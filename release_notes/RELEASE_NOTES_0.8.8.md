# MeetUpv2 v0.8.8

- Configure a global driving-speed model cap from 50 to 250 km/h (default 160). Explicit OSM limits and existing non-motorway class defaults remain capped; unbounded or untagged motorways use the configured cap without an artificial 120 km/h default.
- Use one free-flow cost model for routing, traffic intervals and geographic proofs. TomTom can reduce but not exceed the modeled road speed. Covered unmonitored roads have identical lower, nominal and upper costs; missing traffic and ambiguous closures remain uncertain. Raster intervals are unchanged.
- Rebuild only the prepared CSR snapshot when the format or speed cap changes; retain the raw tile cache and PBF index. Graph-dependent memoization is invalidated on speed changes.
- No new runtime dependencies or changes to connection deadlines or traffic budgets.
