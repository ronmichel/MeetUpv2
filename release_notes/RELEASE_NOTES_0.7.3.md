# MeetUpv2 v0.7.3 — Compact PBF index

Compact schema 5 replaces redundant permanent reference rows and indices with delta-coded way references, lossless integer coordinates, routing-only tags, and separate spatial barrier lookup. Two PBF passes use compact required node IDs and a batched spatial-index build. Tile groups share one immutable SQLite read connection and use primary-key queries. A ready local source replaces covered Overpass records, including conflict repairs; incomplete local extracts still fall back to Overpass. Larger local frontier batches and corrected corridor timing. No migration, new runtime module or dependency. Existing derived PBF index rebuilds automatically; original PBF and configuration remain unchanged. Overpass protocol and blocker logging changes are deferred to v0.7.4.

## Measured real PBF comparison

Same Geofabrik Luxembourg snapshot (48,074,956 bytes, SHA-256 `6fcd3e67e65eb42fb71bbd53a9f55801e8d3689220d890d511f0d24423d9bd8f`), same runner and 24 covered cells, Python 3.13: index 293,851,136 → 49,930,240 bytes (-83.0%); build 23.967 → 21.754 s; extract 8 cells 2.143 → 0.142 s; extract 24 cells 6.327 → 0.441 s (all cells successful). Filtered nonrouting elements intentionally differ. This is extraction-only, not end-to-end Home Assistant or Bavaria performance. [Benchmark run](https://github.com/ronmichel/MeetUpv2/actions/runs/47370164667).
