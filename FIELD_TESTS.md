# Package 6 – acceptance on real hardware

Baseline: v0.6.0. Native HA smoke CI and synthetic offline tests are not a regional field test. Keep actual sources, routes and tokens private. Do not run legacy MeetUp and v2 together.

## 1. Regional PBF (Bavaria)

Install v0.6.0 through HACS, restart HA and configure a local bayern-latest.osm.pbf plus its matching GeoJSON/POLY coverage. Use /media/meetup/ for the index, not the backup directory. Allow initial background indexing to finish. Record wall time, free disk before/after, peak RAM and whether local tiles actually load without Overpass. Do not replace a working extract during a build. On a host with Python and the repository checked out, use the existing HA index **read-only**:

```sh
python3 scripts/fieldcheck.py --pbf /media/bayern-latest.osm.pbf --coverage /media/bayern.geojson --index /media/meetup/pbf-REPLACE.sqlite --point 48.1374 11.5755 --point 48.1402 11.5586 --point 49.4521 11.0767 --outside 50.94 6.96
```

Replace paths with actual files. The points are public city-center samples, not participant locations. The script writes scratch tile/prepared files only, reports aggregate statistics, and does not call Overpass or TomTom. If explicitly benchmarking a new build, use --build-index with a separate unused index path and sufficient disk. Do not rebuild the active index in parallel. Missing reference ways or rejected covered tiles are failures to investigate, not proof of bad routing; the integration falls back to Overpass. The outside test uses a stub to verify dispatch only; real HTTP fallback still needs a controlled HA test. The <0.1 s prepared reload goal must be evaluated on the target hardware and actual loaded map size.

## 2. Live HA and TomTom

Use a test config entry with normal quotas, enable traffic only for Car/Taxi. Test while stopped or have a passenger operate HA.

| Case | Expected observation |
| --- | --- |
| Walking + Walking, fixed zone and flexible meeting | Legal routes, ETA and schedule, no traffic quota use |
| Car + zone, clear roads | Nearest reachable parking, legal directed travel, paid final walk |
| Car + zone with known closure | No drive through confirmed closure; check GPS recovery and uncertainty |
| Three Taxi + zone; four mobile Taxi | Paid access/egress, compare with independent routes and inspect gap/proof scope |
| Incomplete traffic, temporarily stationary | Retry missing evidence; do not freeze incomplete data |
| Completed traffic with stationary refresh disabled | No new traffic requests across several refresh intervals; check account ledger counters locally |
| Traffic-enabled idle, then change source/mode/speed | Atomic pending data; no old route under new slot |
| Two → four → two slots, reassign inactive source | Registry visibility, preserved preferences and no reload |
| 1 m GPS jitter and source picture change | Live tracker updates without unnecessary routing |
| Stale GPS, zone exception, reload budget options | Correct stale state, no account conflict |
| Clear cache as admin/non-admin | Admin allowed, ordinary user denied; monthly/Overpass budgets retained |

Inspect real road legality and actual closures; an ETA comparison alone is not an optimality certificate. Do not deliberately exhaust quotas or share the raw ledger. Record the traffic strategy, durations, status and conditional bounds; no raw routes or coordinates needed.

## 3. 48-hour soak (not yet run)

Track HA Core CPU/RSS and recorder DB size at start, 1 h, 24 h, 48 h; compare similar idle/routing workload. Check that listeners, entities and cache file counts remain bounded after repeated reloads; no request growth during idle, no persistent stale routes, no unexpected exceptions. Retain at most the newest 20 slow logs per directory. If investigating performance below 30 s, temporarily lower slow_log_seconds (e.g. 1), then restore 30 or disable. Download HA diagnostics and relevant slow-log JSON files; review them before sharing. They contain aggregate usage information but not raw location or keys.

## Acceptance record

Record HA version, hardware/RAM, PBF extract date/size, index build time/size, fieldcheck JSON, scenario pass/fail, cold/warm timing, cache and budget deltas, and soak observations. Mark untested cases explicitly. No production-ready claim or v1.0 sign-off until real-world blockers are resolved.
