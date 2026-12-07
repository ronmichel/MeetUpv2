# MeetUpv2 v0.3.1 — Infrastructure hotfix

- Explicit same-key client registration lifecycle; reload may update quota limits when no other entry conflicts. Existing usage and in-flight request accounting remain intact.
- Unchanged local PBF tiles do not expire on the network cache TTL. Filter non-car restrictions consistently in PBF and graph compilation; rebuild the local index automatically (schema 4); prepared CSR snapshots are regenerated (format 6). Build uses a 64 MiB SQLite page cache and retains disk-backed temporary storage to avoid unbounded RAM use on regional extracts.
- Preserve Overpass download-budget errors without fallback requests or server penalty. Automatic public fallback is limited to known public primary endpoints; explicitly configured fallbacks still work.
- A failed LRU timestamp touch does not discard a readable tile. Pure vector/raster mode stops acquisition when its quota is exhausted.

No new runtime modules or dependencies. Package 3 performance changes are not included. Live regional PBF and Home Assistant validation remain open.
