# Initial validation and remaining specification work

This is a locally tested initial implementation, not a claim that every line of the architecture specification is complete or that real-world routing is production ready.

## Measured locally

Python 3.13.5, synthetic regular 225 × 225 street grid, 36 m spacing, 100,800 physical roads and 201,600 directed car arcs. Four near-center mobile taxis or three taxis and one exact fixed target. This is a solver/snapshot benchmark, not an end-to-end Home Assistant/network timing.

| Measurement | Seconds |
| --- | ---: |
| CSR + flat spatial indices build | 3.8163 |
| Snapshot encode | 0.3460 |
| Snapshot restore including validation | 0.4055 |
| Four mobile taxis, without grid | 0.0396 |
| Four mobile taxis, forced grid | 0.0576 |
| Three taxis + target, without reverse potential | 0.2227 |
| Three taxis + target, forced reverse potential | 1.1673 |

The optimized/unoptimized runs reproduced the same ETA (about 19.44 s). Snapshot size 8,635,225 bytes; process peak RSS about 492 MiB including synthetic raw OSM and simultaneous old/new network objects. The previous index-rebuilding snapshot restore in this same container took 3.228 s. The new restore was about 8× faster. The 30 ms restore and 0.2 s compiler targets have not been achieved. Full reverse potential is enabled adaptively for longer fixed routes by default; the forced potential benchmark illustrates overhead on short trips. Do not compare these results directly with earlier GitHub-hosted CI or real HA logs.

## Scope and known limitations

* The two-phase search uses actual legal route witnesses and continuous affine terminal minimization on its finite split support. The candidate grid is a conservative ECEF reachability-box intersection, rather than a full implementation of the proposed per-cell time transform and connected-component box hierarchy. A 600/2000-node foot bridge is implemented. No claim is made of exhaustive arbitrary continuous transfer geometry beyond this topology.
* The geographic lower bound covers tile sides and the complete bounded open-incidence scan, including open segment interiors. The current graph floor is geometric, not the full layer-specific A* prefix inversion / two-sided pair bound in the specification. `within_tolerance`/`optimal_model` are explicitly scoped to a conditional stable-snap full-way model. `global_certified` is never inferred from that conditional proof. Optional map exploration may stop heuristically without an unrestricted global certificate.
* The fixed-target reverse walking field is shared, but the nine-tile Car-only walking compilation optimization and persistent reusable static potential are not implemented. Unsupported via-way or conditional turn restrictions are conservatively blocked and mark the graph dirty.
* Traffic uses a pinned snapshot, monotone cost vectors, a static shortcut, directed lazy vector matching and a conservative one-way green-raster interval. It uses sequential requests in batches of at most three; the more advanced expired-witness prefetch, full incremental matching optimization and confirmed-closure GPS relocation to a different verified road still require work. Zero-drive egress is evaluated for a valid stationary target. A nominal route is retained when it is faster than a verified upper route; missing traffic remains a free-flow estimate and evaluated unmonitored roads are not marked missing. This deliberately preserves the separate nominal ETA semantics from the hotfix.
* The PBF decoder/index was tested with an actual synthetic binary PBF fixture, not a full regional extract. No real TomTom credentials, live OSM HTTP, or Home Assistant runtime are available in the local test environment. HA setup and entity behavior require CI/runtime integration testing. Cancellation is cooperative; no claim of an OS-level hard wall-clock guarantee.
* No release tag is created from this initial development commit. Use a separate HA test environment before installing on a production system.
