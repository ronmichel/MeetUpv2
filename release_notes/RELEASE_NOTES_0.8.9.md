# MeetUpv2 v0.8.9

- Reprice retained traffic routes against the current pinned observations, including partial directed arcs, instead of discarding a route solely because its travel time changed.
- Keep separate complete and incomplete traffic witnesses. Retained routes are estimates, not optimality certificates.
- Reuse the loaded-graph last-resort snap recovery for traffic closures and avoid repeating failed local recovery candidates.
- Preserve the connection deadline when no validated route remains; retain the optimization deadline after a route is found. Confirmed closures are never ignored.
- No PBF, tile, or prepared graph schema changes.
