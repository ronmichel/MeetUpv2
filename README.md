# MeetUp v2 — clean-slate development

A new Home Assistant integration for two to four coordinate sources and a continuous minimax meeting on an OSM network. This repository is independent of MeetUp v0.6.x: no old modules, migrations, legacy cache readers, or combinatorial Taxi mode-replacement ledgers. **Development version, not a production release.**

## Routing semantics

* Walking: one nearest safe paid walking projection. If the nearest component is sealed and the joint route is infeasible, add the nearest guarded root of each considered distinct component without discarding the normal root. Open components prioritize map repair.
* Strict Car: already in a vehicle. Select the nearest public projection in the longest locally discovered component within the configured comparison radius; GPS correction costs zero seconds.
* Taxi: one unified search with at most two normal roots: the nearest safe walking projection and the nearest guarded legal-stop boarding projection within `min(max_snap, 25 m)`. Every connector, including an explicitly marked wider legal-stop recovery when both normal domains are empty, is paid at the person's walking speed. A zero-distance connector costs zero. Taxi never assumes the source is in a car; only Strict Car uses free GPS correction. Taxi contains the normal Walking alternative, but need not beat Strict Car when the latter uses a different, uncharged GPS assumption.
* Taxi has at most one ride. Phase 1 explores Access and Ride, records legal alighting states, and finds real node/continuous edge upper witnesses. Phase 2 searches walking egress using a conservative projected 250 m 2D cell intersection and walking-speed lower bounds. A bounded reverse-foot bridge helps find an initial upper witness. The grid may be bypassed if its work budget is exceeded; it does not exclude feasible paths.
* A stationary person or zone is an exact target. Car target parking uses directed mapped walking egress rather than an uncharged relocation. Nearby accurate stationary sources merge; incompatible ones return `stationary_conflict`.
* GPS uncertainty uses the deterministic ring/pair/all-source sample set and one cooperative 0.5 s deadline. No partial uncertainty numbers and no cross-refresh uncertainty checkpoints. Fixed Walking and Car batches share reverse searches; Taxi shares the reverse target field across all perturbed starts (at most nine positions per source for an exact fixed goal).

* Traffic and map search share a pinned acquisition session. If the traffic witness or a closure invalidates the static map horizon, expand and rematch the same observations on the new graph. A fully observed local witness with unresolved local ambiguity can defer optional map expansion without claiming a certificate. Confirmed blocked Strict-Car starts may recover to a verified open public road within both the configured recovery limit and reported GPS accuracy; preserve zero-drive egress first, and label recovery as an uncertain position assumption.
* Closed pedestrian-area rings are perimeter paths, not polygon-interior routing. Destination-only access is currently approximated as traversable and explicitly listed as a model issue; unsupported via-way and time-dependent turn restrictions are locally conservative approximations. Unrestricted motorway nominal speed is 120 km/h; traffic and optimistic bounds are capped at 160 km/h.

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

For development testing only, install `custom_components/meetup` in a clean HA installation, or add this repository as a custom HACS integration once an installable release is available. The integration uses domain `meetup`, so it must **not** be installed alongside the old MeetUp integration. Remove the old integration first if testing a clean setup; no migration is provided. Configure two to four `person`, `device_tracker`, or `zone` entities. Zone mode is always stationary. Optional PBF and coverage paths must be accessible inside HA. A matching .geojson/.poly sidecar is detected automatically when the coverage path is blank. Traffic zoom is configurable (default 13). The TomTom key is optional and is never part of a URL or diagnostic log.

The stable slot entities include mode/source selectors, walking speed, traffic switch, individual times, departure delays, source and meeting trackers, path length in km and mode-specific GeoJSON attributes. Timestamp sensors are disabled by default. Storage lives in `config/meetupv2/`. Mode/source/speed/traffic changes preserve the loaded graph and caches. The options flow permits two to four slots. Services `meetup.recalculate` and `meetup.clear_cache` optionally target an entry ID; clearing caches retains the PBF index. Sensor attributes including GeoJSON are excluded from recorder history.

## Tests

```sh
python -m pip install pytest  # development only
python -m compileall -q custom_components/meetup
python -m pytest -q
python scripts/benchmark.py --side 225 --spacing 36
```

Initial local Python 3.13 validation: 50 tests passed, including 24 seeded pruned/unpruned comparisons, paid direct boarding across separately mapped walkways, guarded connectors, historical strict fallback (superseded by paid Taxi recovery), turn restrictions, continuous terminals, partial closures, fixed reverse batches, binary PBF and CSR snapshot fixtures, MVT/PNG decoding, traffic fallback, scope-safe map stop, and sensitivity timeout. No live TomTom/Overpass requests were made. See `VALIDATION.md` for measured performance and remaining work.
