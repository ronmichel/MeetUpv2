# MeetUpv2 v0.8.6

- Fix traffic refresh progress after OSM graph expansion by separating snap and parking coverage checks from the full route proof.
- Fetch up to 12 needed traffic tiles per batch; retain the 20-request cap, separate 15-second fetch and optional proof budgets, and defer pessimistic routing until relevant fetchable tiles are acquired.
- Preserve the pinned traffic snapshot throughout each calculation, including across graph expansions. Refresh expired entries only in the next calculation. Regression-tested with server max-age=60.
- Prefer previously needed traffic tiles and reuse identical nominal cost models. Load a connecting corridor earlier only when the local PBF covers the disconnected seed tiles; no speculative Overpass fetches.
- Add flight-recorder cache counts, unresolved route matching details including ambiguous closures and OSM way IDs, and skipped traffic-evaluation reasons.
- Ambiguous speed-only matching remains conservative pending new live logs; no relaxation of closure uncertainty.
- 520 offline and 11 coordinator tests passed; Python 3.12–3.14, HACS and Hassfest validation passed before merge. Real TomTom end-to-end performance remains to be verified.
- No persistent cache format changes, new dependencies or PBF rebuild.
