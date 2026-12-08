# MeetUpv2 v0.9.0

- Publish validated route estimates before map proof and uncertainty analysis, including feasible routes on pinned traffic evidence before downloads. Rate-limit updates to one per second.
- Continue unfinished searches after two seconds when progress is possible; fall back to the normal refresh interval on unchanged results or budget/cooldown blockers.
- Prefer complete traffic witnesses over incomplete ones; keep retained route tile priorities and mandatory snap/target repairs within the connection area.
- Remove the frontier-minimum stagnation heuristic and stop map expansion at actual bounds or resource limits.
- Generalize directed traffic recovery to fixed targets and mixed travel modes while preserving reachable Car roots.
- Preserve unaffected vector geometry indices across append-only graph changes, increase arc tile-cache capacity and use the full allowed traffic request batch.
- Keep existing PBF, tile and prepared graph formats; no migration is required.
