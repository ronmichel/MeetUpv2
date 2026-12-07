# MeetUpv2 v0.8.5

- Fix routing recovery and traffic witness retention (PR #37). Bound costly last-resort searches; exclude sealed car islands and prefer a substantial connected road network only for remote uncertain snaps.
- Prioritize traffic evidence before optional proof, preserve validated nominal witnesses if relevant pinned costs remain unchanged, and retry confirmed closure-related GPS hypotheses within the configured accuracy domain.
- Add focused flight-recorder diagnostics for traffic observation changes, nominal re-solves, failed route solves, parking selection, witness invalidation and recovery timings.
- Replay requires certification within 600 seconds per GPS phase or a valid explicitly uncertain-position estimate, separately counted and audited.
- 517 offline tests, 11 coordinator tests, HACS and Hassfest passed before merge. Exact PBF replays of the eight previous failures are still running; complete resolution and end-to-end performance have not yet been established.
- No changes to production routing time/request limits, dependencies or cache schemas.
