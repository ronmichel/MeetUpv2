# MeetUpv2 v0.2.0 — Routing correctness

Package 1: unified CSR routing, coupled map and traffic expansion with pinned evidence, per-source fixed-target bounds, closure recovery and OSM matching corrections. Strict Car drives to the reachable legal stop with the shortest remaining mapped walking distance before optimizing ETA. Taxi uses paid access and may alight earlier; a single uncharged emergency fallback is permitted only without nearby walking or legal stopping access, never as a normal competing root. No migration or additional dependencies.

80 regression tests passed on Python 3.12–3.14 before release preparation. Regular release for field testing; regional PBF, live traffic and HA runtime validation remain open. Install fresh, not alongside the old MeetUp integration.
