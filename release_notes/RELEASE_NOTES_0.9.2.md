# MeetUpv2 v0.9.2

- Refresh expired TomTom traffic during a GPS follow-up even when OSM acquisition remains cache-only; direct offline calculations still stay offline by default.
- Ignore small GPS-accuracy fluctuations while retaining significant changes and quality transitions.
- Keep unambiguous finite vector slowdowns in bounded, five-minute RAM history. Missing vector features use pinned history; missing tiles remain incomplete with conservative lower/upper intervals. Explicit free-flow and closures override history, and no closure is carried.
- Preserve server-controlled raw tile TTL, routing and cache schemas. Clearing the traffic cache also clears its history.
