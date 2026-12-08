# MeetUpv2 v0.9.3

- Recover a confirmed blocked Car start within GPS accuracy first, then within the wider existing recovery radius when no route or a distant walking fallback exists. Mark wider corrections as uncertain estimates.
- Keep accepted confirmed-closure corrections instead of restoring the inferior blocked-start fallback solely on positional confidence.
- Accelerate vector matching with direct BVH tests, existing arc lengths, deferred parallel-road checks, and conservative single-tile reuse for interior arcs.
- Preserve the original storage formats, routing solver and conservative map-proof logic.
