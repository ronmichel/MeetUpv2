# MeetUpv2 v0.6.9 — Quiet refresh and gateway diagnostics

- Suppress Home Assistant's generic coordinator refresh timing message, which reports transport success even without a route. Retain all other debug messages and errors; log meaningful routing state transitions, including recovery.
- Classify HTML, XML, empty and malformed JSON responses without logging their contents. Preserve the underlying acquisition failure when subsequent batches merely encounter busy/cooling mirrors. Retain request accounting and retry throttling.
- Apply the intended 22-second socket timeout also to requests without a search deadline.

No new dependencies, cache changes or routing algorithm changes. External server failures still require a working map provider or local PBF; this release does not claim to resolve an upstream outage.
