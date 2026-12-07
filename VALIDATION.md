# Validation history and remaining specification work

The historical package descriptions below describe their respective implementation stages, not necessarily the current release. In v0.8.0 the earlier strict-Car emergency fallback in Taxi is removed; every nonzero Taxi access connector is paid. See `release_notes/RELEASE_NOTES_0.8.0.md` and the current README for release scope. Real-world routing and unconditional optimality are not certified.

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

## P0 real-world hardening (development branch)

The initial benchmark above is historical, not a measurement of the new code.

- Access/kerbs, motorroad stops, tagged speed formats and scoped restrictions are handled in the existing compiler. Unsupported via-way/conditional restrictions remain a conservative approximation with diagnostics; conditional certificates describe the compiled restriction model, not unrestricted real-world optimality. Destination access is relaxed for routing.
- PBF uses a selective two-pass SQLite build, batched inserts, R-tree way bounding boxes and segment checks; a matching coverage sidecar can be detected. The background index is optional and Overpass is used while it builds.
- Map extension uses a ranked frontier batch and remains pending on exhausted refresh/acquisition budgets. A separate bounded Dijkstra on relaxed loaded graph labels strengthens the open-incidence floor; the physical bound remains independent of the model. The projected 2D grid is conservative and may fail open.
- Fixed Car target fields stop after the relevant target nodes settle; fixed Taxi sensitivity shares the reverse field, with the original 0.5 s deadline. Traffic matching uses a per-run segment grid and sparse cost overrides. Endpoint closure spill remains ambiguous, not verified open.
- HA mode/speed/source/traffic changes preserve the engine; source listeners, recorder exclusions, device metadata, services and German configuration translation are present.

Real regional PBF indexing, live TomTom/Overpass, HA runtime behavior and large-city benchmarks still require verification. The local Git clone was unavailable during this change; CI is the executable regression gate. No production release is implied.


## Package 1 — routing correctness

Changes remain within existing modules, with no new runtime dependencies or branch-ledger solver. The final owner decision removes the optional free vehicle hypothesis in normal Taxi routing. All physical connectors are paid; a single strict-car fallback is allowed only if neither walking nor stopping access exists within max_snap. Nearby edges rejected by the connector guard are not grounds for a free snap. Strict-Car dominance is not a requirement.

The regression suite now covers the coupled traffic/map search including an actual synthetic closure and detour through an adjacent OSM tile, one pinned run, distinct-way U-turn restrictions, adjacent closure spill, bounded paid Taxi starts, emergency motorway fallback, wall-blocked sole boarding access, confirmed blocked-start recovery and accuracy limits, a fixed zone drive exceeding 25 minutes, nearest reachable parking despite slower driving, upstream and partial closures, target air fallback, direct foot=no connector, upper-view parking invariance, per-source outside bounds, and unrestricted motorway costs. Prepared graph format is csr-v5; old prepared graphs are rebuilt, not migrated. Raw tiles remain unchanged.

Certificates continue to be conditional on the finite transfer topology, stable attachments, complete-way tile model and supported restrictions. Destination-only access remains a documented approximation. Traffic GPS recovery is explicitly uncertain and does not receive a certificate. Live traffic, regional PBF and Home Assistant runtime tests remain open. Subsequent infrastructure, performance and entity packages are separate changes.

## Package 2 — infrastructure

Offline fixtures verify real binary PBF ingestion, coverage sidecar invalidation, rejection of missing node references, SQLite connection closure, stale-version rejection, shared active-tile LRU protection, persistent Retry-After and conflict repair. TomTom tests use fake HTTP responses and an explicit UTC clock: separate monthly quotas, same-key concurrent request deduplication, TTL pinning, and pure-raster nominal-only estimates. No live credentials, regional PBF build or HA soak tests were used. A missing node with no coordinates has unknown extent; this implementation conservatively rejects the whole affected extract rather than asserting a locally valid tile. The map cache limit is soft when active tiles alone exceed it. Same-key entries must agree on quota settings. The scheduler has a cooperative 15-second acquisition budget, not a hard end-to-end wall-clock guarantee.

## Package 3 — performance

Benchmark enlarged to 103,040 directed vehicle arcs. Tests cover fingerprint reuse, generation-safe geometry reuse, unchanged stationary scheduling (stubbed HA coordinator), 10/15 m grouping with exact route reuse, fixed-overlay reuse, stationary target GPS uncertainty, repeat traffic searches at zoom 12–14 and disabled geometry cache. Nearby non-equivalent starts remain independent. Prior witness tiles are prefetched only when the current static witness still needs them, with no speculative traffic downloads. Geometry cache accounting is approximate, not a hard process RSS cap. The three-Taxi sensitivity benchmark is a local synthetic route on a large graph, not a guarantee for regional routes, live TomTom, or HA hardware. Timeout continues to suppress partial sensitivity values.

## Package 4 — Home Assistant

Offline tests verify four-slot preference persistence, atomic pending publication, cancellation of superseded mode results, stale GPS/zone exception, integration-only registry visibility, translated enum coverage, timestamp cleanup, and a live tracker subscription/rebind/removal test without a valid routing result. Coordinator tests use HA API stubs; actual HA entity registry, service authorization, tracker lifecycle and recorder behavior still require native HA validation. No routing changes, no new production modules or dependencies.

## v0.4.1 performance hotfix

Distinct nearby source projections are tested for walking, car and taxi, with individual legal connectors and a representative lower bound on the full split topology. A shared route is accepted only when its minimax upper-minus-representative-lower gap fits the configured tolerance; incompatible roots, closures, different closest parking domains and larger gaps use independent solves. The exact traffic lower solve does not use this approximation. Grouping may change the secondary sum tie-break within the tolerance; the approximation and local gap are exposed on status attributes. Fixed-target potentials are reused across source movements and changed traffic splits. Shifted stationary targets share the existing walking and Car batches, while Taxi keeps forward A*. A disabled/oversized persistent geometry cache still builds each required index once per pinned run (temporary memory is separate from the persistent cap). Offline tests and synthetic benchmarks do not replace regional HA and live traffic tests.

## Package 5 — slow logging, diagnostics and HACS

Tests inject a deterministic clock and verify no fast/disabled writes, per-phase totals, atomic log publication, rotation to 20 files, config fallback after media failure, exception preservation and strict privacy allowlists. Logging is optional and isolated from solver code. HACS validation is added to CI alongside strict Hassfest, with no ignored checks on main. Before merge, verify the checked-out MIT license directly because the upstream license check reads default-branch repository metadata; only that metadata check is skipped outside main. Topics must be configured in GitHub repository settings (e.g. `home-assistant`, `hacs`, `custom-integration`). Native HA diagnostics UI, filesystem behavior on the target installation and 48-hour soak remain field tests. Slow logs intentionally contain aggregate timings rather than replayable private routing inputs.


## AP6 — continuous on-topology transfer certificate

For a fixed terminal coordinate, split each shared physical edge at its OSM vertices, selected source/target attachments and every pinned traffic interval boundary. On each resulting segment the allowed walking and directed ride costs are affine in distance. For a fixed itinerary, the boarding/alighting fractions obey interval and ordering inequalities. A linear objective attains its infimum at a vertex of that polytope: at an endpoint, at the terminal fraction, or at coincident transfer fractions. Coincident transfers can eliminate a zero-distance/loop ride, and terminal transfers are represented by the existing continuous arrival lines. The minimum over each participant's affine arrival lines, followed by the maximum over participants, is piecewise affine; endpoints and all line intersections suffice for its minimum.

There is a junction exception: moving boarding to the end of an incoming stoppable shared edge can collapse the first ride piece while retaining a legal turn onto a non-stoppable outgoing edge. The production Taxi solver deliberately does not create zero-distance ride states. The proof-only relaxation permits exactly these limiting departures; it does not change Taxi access, boarding, nominal route, or verified upper witness. Moving alighting to the start of the final stoppable piece is already supported by the legal outgoing-turn stop. Closure boundaries are split and infinite costs are never traversed. The proof-only route can underestimate an attainable route, which is safe for a lower bound.

The map certificate combines the loaded continuous lower with the separate relaxed first-exit lower using a minimum (independently per source for fixed targets), not the finite route's upper time. Traffic also uses the continuous relaxation only for its lower witness and traffic-evidence scheduling. A structural gap can prevent certification; it must not be hidden by publishing the relaxed route. The argument is conditional on the compiled shared-edge topology, stable paid attachments, supported directions/restrictions, pinned piecewise-constant costs and the complete-way incidence premise. It is not a proof of arbitrary off-network transfers or unconditional real-world optimality.
