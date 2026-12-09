# MeetUpv2 v0.9.8

- Preserve map-acquisition errors ahead of snap and routing errors.
- Stop promptly when all remaining required snap tiles are unavailable, reporting a pending map-data state rather than exhausted search.
- Keep valid routes and definitive snap failures when unavailable tiles are irrelevant.
