# MeetUpv2 v0.6.8 — Honest map status and conflict recovery

- Expose exhausted Overpass quota as a dedicated meeting status, with actual rolling request/byte usage and estimated quota expiry. Cache-only recalculations preserve an actual budget blockade. No quota reset or increase.
- Log blocked and failed calculations even below the configured slow threshold, throttled per failure signature; keep 0 as explicit logging opt-out. Debug logs include sanitized HTTP outcomes, wire bytes and duration. Home Assistant's coordinator success remains a data-refresh indicator, not route success.
- Avoid repeatedly solving unchanged quota-blocked inputs every refresh; recheck after at most 60 seconds or immediately when input changes.
- Batch adjacent conflicting tiles through the existing remote acquisition path. Use the same graph-relevant normalization for compiler and repair; ignore only insignificant node-coordinate floating-point roundoff, preserving actual geometry and genuine conflicts. Rebuild stale prepared graph snapshots without deleting raw tiles.

Offline tests cover quota expiry, cache preservation, batched repair, geometry, translated states, failure-log throttling and blocked retries. A live regional route and the cause of the existing installation's conflicting ways remain unverified.
