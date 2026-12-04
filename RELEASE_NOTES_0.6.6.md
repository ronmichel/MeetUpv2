# MeetUpv2 v0.6.6 — Faster bounded Overpass acquisition

- Download independent ranked tiles in parallel, at most two requests total and one per host per shared budget. Skip cooling endpoints, fall back to serial acquisition if only one host is available, and retry transient busy tiles once within the same scheduling deadline. No duplicate hedged requests.
- Preserve the rolling request and download budgets with atomic reservations. Request gzip, charge transferred response bytes, and bound decoded response size. Existing budget entries remain conservatively charged. Interrupted reads charge received bytes plus at most the uncertain 64 KiB block, rather than the full reservation. Retain Retry-After and persistent backoff.
- Use spatial output ordering, 15 s server / 20 s HTTP socket timeouts, up to eight expansion attempts and four candidate tiles per batch before rebuilding when no route exists. A 25 s soft scheduling deadline stops new acquisition requests; an in-flight HTTP request may finish later. Existing local PBF reads remain serial.
- Keep route proof, tile coverage, turn restriction and cache format semantics. Separate conflict repair timing from graph activation. New diagnostic reasons expose busy servers, response limit and scheduling deadline.

No new runtime modules/dependencies or migrations. Live network performance depends on server load and response size. Synthetic tests only; real field validation remains open. Public Overpass is a shared service; prefer a regional PBF or a private server for sustained large workloads.
