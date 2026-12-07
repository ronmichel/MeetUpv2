# MeetUp v2

A new Home Assistant integration for two to four coordinate sources and a continuous minimax meeting on an OSM network. This repository is independent of MeetUp v0.6.x: no old modules, migrations, legacy cache readers, or combinatorial Taxi mode-replacement ledgers. **Version 0.8.0.** See `VALIDATION.md` for the scope of validation and remaining real-world limitations.

## Routing semantics

* Walking: one nearest safe paid walking projection. If the nearest component is sealed and the joint route is infeasible, add the nearest guarded root of each considered distinct component without discarding the normal root. Open components prioritize map repair.
* Strict Car: already in a vehicle. Select the nearest public projection in the longest locally discovered component within the configured comparison radius; GPS correction costs zero seconds.
* Taxi: a distinct paid-access routing strategy. Safe walking projections within `max_snap` and guarded legal boarding projections strictly closer than 10 m (also within `max_snap`) are candidates. If no safe walking projection exists, legal boarding projections within the full `max_snap` radius are allowed instead. Every nonzero access connector is charged at walking speed. No strict-Car snap, including emergency fallback; if no legal access is found, the map search must recover or report no route. Taxi may take longer than Strict Car because the two modes have different position assumptions. Walking uses only the directed pedestrian network; Strict Car alone assumes an occupied vehicle. The three strategies share CSR storage, geometry and the minimax engine, not their permitted transitions.
* Taxi has at most one ride. Phase 1 explores Access and Ride, records legal alighting states, and finds real node/continuous edge upper witnesses. Phase 2 searches walking egress using a conservative projected 250 m 2D cell intersection and walking-speed lower bounds. A bounded reverse-foot bridge helps find an initial upper witness. The grid may be bypassed if its work budget is exceeded; it does not exclude feasible paths.
* A stationary person or zone is an exact target. Strict Car chooses the reachable legal parking position with the least remaining walking distance before optimizing driving time; a 0.5 m tie band is allowed. A shared lazy reverse walking field resumes past locally proven inaccessible pockets. Unknown traffic never moves the pessimistic parking destination. Taxi may alight early to save time. The common anchor uses normal, extended (zone), and explicitly uncertain loaded-map air-fallback stages; final air distance is paid. Nearby accurate stationary sources merge; incompatible ones return `stationary_conflict`.
* Connection-first acquisition: `max_area` and the map time budget govern optional optimization, not the first route. Connection acquisition has a separate protective cap of 128 tiles, 4096 km² (or configured area if larger) and a 1.5-million raw-element guard checked between acquisitions. Recovery uses the normal guarded snap, plausible GPS positions, wider paid connectors and the nearest loaded road when no local entry exists; alternate distant entries after a failed route stay on the same loaded physical network. All relaxed position hypotheses are estimates, not optimality certificates. No new road connections are invented. A still-valid witness for the same GPS inputs is retained across optional expansion; newly invalidated turns or changed traffic observations are not ignored.
* GPS uncertainty uses the deterministic ring/pair/all-source sample set and one cooperative 0.5 s deadline. No partial uncertainty numbers and no cross-refresh uncertainty checkpoints. Fixed Walking and Car batches share reverse searches; Taxi shares the reverse target field across all perturbed starts (at most nine positions per source for an exact fixed goal).

* Traffic and map search share a pinned acquisition session. If the traffic witness or a closure invalidates the static map horizon, expand and rematch the same observations on the new graph. A fully observed local witness with unresolved local ambiguity can defer optional map expansion without claiming a certificate. Confirmed blocked Strict-Car starts may recover to a verified open public road within both the configured recovery limit and reported GPS accuracy; preserve zero-drive egress first, and label recovery as an uncertain position assumption.
* Closed pedestrian-area rings are perimeter paths, not polygon-interior routing. Destination-only access is currently approximated as traversable and explicitly listed as a model issue; unsupported static via-way turn restrictions are locally conservative approximations. Time-dependent `:conditional` access, direction, stopping/parking and turn rules are not evaluated; routing uses the unconditional tags, so the estimate may differ from actual time-dependent legal access. Static restrictions and physical barriers remain enforced. Unrestricted motorway nominal speed is 120 km/h; traffic and optimistic bounds are capped at 160 km/h.

## Module boundaries

The 22 routing/data/traffic modules are separate from HA setup, configuration, entities, and thin HA platform entry points. Runtime dependencies are the Python standard library and Home Assistant itself.

| Area | Modules |
| --- | --- |
| Acquisition and snapshots | `tile_grid`, `tiles`, `pbf`, `overpass`, `prepared` |
| Network and geometry | `csr_graph`, `csr_overlay`, `connector`, `snapping`, `zone_approach` |
| Routing and scheduling | `ride_adapter`, `solver`, `bounds`, `search` |
| Traffic | `traffic/client`, `traffic/mvt`, `traffic/png`, `traffic/matching`, `traffic/scheduler` |
| Sensitivity and presentation | `uncertainty`, `proximity`, `presentation` |
| HA adapter | `coordinator`, `config_flow`, `entities`, platform loaders |

CSR arrays contain dense walking adjacency, directed car arcs, forward/reverse legal turns, and cross mappings. Sparse split overlays keep original arrays unchanged and preserve representable traffic closure boundaries (no arbitrary epsilon merging). `prepared-v2` includes flat BVH arrays, so restoring a snapshot does not rebuild the spatial tree. Raw z13 tiles are stored under `xyz13-v3`. The PBF index is built in the background in two selective passes; Overpass remains available while it builds. The optional PBF SQLite index only accelerates acquisition; routing never inspects PBF availability, index size, or region.

## Configuration and installation

Install `custom_components/meetup` in a clean HA installation or add this repository as a custom HACS integration. Test in your HA environment before relying on routing results. The integration uses domain `meetup`, so it must **not** be installed alongside the old MeetUp integration. Remove the old integration first if testing a clean setup; no migration is provided. Configure two to four `person`, `device_tracker`, or `zone` entities. Zone mode is always stationary. The optional PBF path must be accessible inside HA. A matching .geojson/.poly sidecar in the same directory is required and detected automatically (for example, bayern-latest.osm.pbf with bayern.geojson). Traffic zoom is configurable (default 13). The TomTom key is optional and is never part of a URL or diagnostic log.

The stable slot entities include mode/source selectors, walking speed, traffic switch, individual times, departure delays, source and meeting trackers, path length in km and mode-specific GeoJSON attributes. Timestamp sensors are disabled by default. Storage lives in `config/meetupv2/`. Mode/source/speed/traffic changes preserve the loaded graph and caches. The options flow permits two to four slots. Services `meetup.recalculate` and `meetup.clear_cache` optionally target an entry ID; clearing caches retains the PBF index. Sensor attributes including GeoJSON are excluded from recorder history.

## Tests

```sh
python -m pip install pytest  # development only
python -m compileall -q custom_components/meetup
python -m pytest -q
python scripts/benchmark.py --side 225 --spacing 36
```

Initial local Python 3.13 validation: 50 tests passed, including 24 seeded pruned/unpruned comparisons, paid direct boarding across separately mapped walkways, guarded connectors, legacy emergency fallback (since removed), turn restrictions, continuous terminals, partial closures, fixed reverse batches, binary PBF and CSR snapshot fixtures, MVT/PNG decoding, traffic fallback, scope-safe map stop, and sensitivity timeout. No live TomTom/Overpass requests were made. See `VALIDATION.md` for measured performance and remaining work.

## Infrastructure (package 2)

PBF and optional index paths resolve relative to the HA config directory; the default SQLite directory is `/media/meetup` if present, otherwise `/config/meetup_cache`. PBF is an optional accelerator; coverage digest changes invalidate the index. Missing node coordinates imply an unbounded extract gap, so the extract is rejected and Overpass supplies the tile. Index builds are cancellable on unload. Raw tiles have a default 7-day lifetime and 256 MiB soft LRU cap; active tiles across entries remain protected. Overpass defaults to 24 requests / 10 MiB per UTC-rolling 24 hours with persistent server cooldowns and configurable HTTPS fallback endpoints.

TomTom accounts share a bounded daily quota ledger, RAM cache and acquisition lock by API key. Vector and raster limits default to 190,000 requests each per UTC billing month (day 1–28); identical keys require identical quota settings. Failed HTTP attempts count. Configured TTL (60–300 s) never overrides shorter server cache permissions; in-refresh tiles stay pinned. Pure raster is an estimate only, not a closure or upper-bound authority. Completed stationary traffic results are retained without new requests unless enabled or explicitly recalculated. Cache clearing preserves quota ledgers and the PBF index.

## Performance (package 3)

Raw tile contents are fingerprinted once; unchanged tile sets hash only fixed-size digests. Completed unchanged inputs reuse the published schedule, with a lightweight map-validity check at most once per minute and no traffic acquisitions while stationary unless explicitly enabled. Nearby compatible sources use 10/15 m complete-link hysteresis; only identical routing states share a solve, preserving paid connectors, individual GPS paths and the sum tie-break. Fixed-target overlay and reverse walking/potential reuse is scoped to the same graph and split topology. The configurable traffic geometry cache is approximate byte-accounted, generation-local and never reuses observations across changed vector payloads. Expired previous witness tiles near the inputs are prefetched only if also needed by the current static witness, sharing the normal session budget. Other needed previous tiles receive acquisition priority. Stationary non-zone accuracy participates in sensitivity scenarios; the 0.5 s deadline still returns no partial numbers. Cold local PBF corridor warm-up and shorter-window compaction are acquisition hints, not routing restrictions.

## Home Assistant controls (package 4)

Choose two to four active participants with `number.meetup_coordinate_source_count`. All four slot entities are registered; inactive slots are hidden by the integration, not deleted, and their source, mode, speed and traffic preferences are retained. The source selects accept `__unassigned__`; incomplete setup displays `waiting_for_sources`. Source/mode/count edits invalidate the published routing snapshot before notification, while the independent coordinate trackers mirror live source coordinates and pictures even when routing is unavailable. The optional maximum GPS age (0 disables it) uses the source entity's last reported timestamp, never applies to zones, and reports stale source IDs. Position quality is good below 35 m, low otherwise, unknown if absent. Status and departure states have DE/EN enum translations. `clear_cache` requires admin permission. Existing v2 object IDs remain; no legacy migration. Map and traffic attribution is included on route/tracker attributes.

## Installation and troubleshooting

Install via HACS as a custom repository (`https://github.com/ronmichel/MeetUpv2`, category Integration), or copy `custom_components/meetup` to your Home Assistant configuration directory and restart. Add MeetUp v2 under Devices & services. Do not install legacy MeetUp and v2 together: both use the same domain. Local branding is supplied for HA 2026.3 and newer; HACS frontend versions using the old brand CDN may still show a placeholder.

### Local flight recorder

The optional local recorder keeps up to 2,000 events in RAM per calculation. Set first-route and certified-route log thresholds (default 15/45 seconds, 0 disables each trigger). Slow or missing routes and uncertified results write a single report to `/media/meetup/logs/` (fallback `/config/meetup/logs/`), retaining 25 files. Similar automatic failures are throttled for 300 seconds; manual recalculate bypasses throttling, not disabled triggers. Logs contain private coordinates and entity IDs; review before sharing. Raw HTTP headers, URLs, credentials and arbitrary exception messages are excluded. Both thresholds at zero disable collection. Phase timings include nested calls and therefore are not additive. The initial loaded-tile fingerprints and subsequent acquisition events identify the map snapshot; the disk-cache count is collected only when a report is written. Snap candidate lists are bounded and include their total counts. Old local slow-log files may be deleted manually.

Use the Home Assistant integration's Download diagnostics action for the separate, allowlisted snapshot of non-secret settings, status, bounds and performance counters. Review diagnostic data before sharing; aggregate travel times and map area are still personal usage information. No raw configuration or complete coordinator result is exported.

Maintainers: configure GitHub repository topics (`home-assistant`, `hacs`, `custom-integration`) in the About settings. Full HACS validation runs on `main` before a new release. Branch CI checks the actual license file rather than the default-branch GitHub license metadata.

## CI routing workflows

Six workflows: Validate clean-slate MeetUp; Attach Release Review Bundle; Synthetic routing; Random Oberbayern PBF routing; Exact routing replay; Live Overpass routing (manual only, maximum 5 km between participants and a shared 12-request/24 MiB budget). Synthetic and PBF runs derive new seeds from GitHub run ID and attempt. The PBF workflow downloads one Geofabrik Oberbayern snapshot per run and publishes it alongside its checksums for 30 days. All routing jobs use seeded, offline vector traffic on actual way geometry, with per-participant traffic flags; no TomTom network access. The production flight recorder writes triggered logs into each case artifact. Replay accepts a previous PBF run ID and case artifact, preserving coordinates, flags and traffic seed on the verified map snapshot; without these it runs historical coordinates on current OSM and includes a seeded traffic variant. Prior ablation and paired benchmark scripts remain available for targeted developer use.
