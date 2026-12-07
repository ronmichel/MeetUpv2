# MeetUpv2 v0.8.7

- Match vector traffic tile by tile against directed OSM arcs instead of repeatedly matching individual candidate routes. Keep raster matching witness-lazy.
- Replace separate 15-second traffic budgets with the existing global connection and optimization deadlines; retain the 20-request cap and clip HTTP timeouts to the remaining time.
- Preserve conservative closure and speed evidence, including ambiguous matches, tile seams, zero speeds and missing observations.
- Reuse cost-equivalent solver results and pinned traffic snapshots; remove redundant evaluations, caches and timeout handling.
- Report deadline-limited results as estimates; preserve traffic refresh retries and map-proof tracing.
- Validation and synthetic routing passed after merge. Random Oberbayern PBF routing and real TomTom end-to-end performance remain unverified at release preparation.
- No persistent cache format changes or new dependencies.
