# MeetUpv2 v0.6.7 — Diagonal batch and slicing hotfix

- Allow compact rectangles with at least half requested cells, avoiding fragmented diagonal corridors. Persist extra cells from the same response without overwriting existing cache files or expanding active routing coverage.
- Precompute way bounding boxes and barrier-node candidates before slicing; preserve antimeridian and complete restriction closure behavior.
- Accept an uncompressed response exactly at the decoded size limit even without Content-Length. Keep wire accounting and size protection.
- Avoid constructing an executor for serial downloads; cool down HTTP 504 endpoints on terminal requests or when a healthy mirror succeeds at the same rectangle size. Large failed batches can still split once.

No new dependencies, modules, settings or cache migration. Offline regressions cover diagonal rectangle count, disk-only bycatch, existing PBF and repair file protection, exact response limits, mirror fallback and dateline geometry. Live regional latency still requires field testing.
