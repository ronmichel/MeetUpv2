# MeetUpv2 v0.8.3

- Load wider local-PBF connection corridors (64 instead of 24 tiles) and use 24-tile local PBF frontier batches before the first valid route. Network/Overpass batches remain capped at 8.
- Recompute snap domains after recovery, and bind cached map proofs to the actual recovered sources and target, including traffic evaluation.
- Distinguish an incomplete map/optimality proof from uncertain GPS position when restoring a valid route. Retained normal witnesses remain estimates without artificially changing the position assumption.

No solver, PBF index, graph/cache schema or deadline changes. Exact replay fixtures cover the two remaining v0.8.2 cold-start timeouts (140431/5 and 140440/5), as well as the three previous failures.

## Cleanup

- Consolidate paid snap policies and fallback metadata, name recovery phases, inline the ride adapter and remove obsolete status entries.
- Preserve all measured routing, proof, and traffic optimizations, including the traffic witness cache. No changes to logging or cache formats.
