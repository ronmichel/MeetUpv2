# MeetUpv2 v0.1.0 — Development preview

First installable development snapshot of the clean-slate integration, including the P0 hardening from PR #1.

- Shared CSR solver for Walking, strict Car and layered Taxi; fixed targets and 2–4 sources.
- Optional local PBF indexing with background build, Overpass fallback and persistent tile cache.
- Improved OSM access and restriction handling, geographic bounds, sparse traffic matching and conditional proof reporting.
- Native Home Assistant controls, route geometry, departure advice and GPS sensitivity estimates.
- Offline validation on Python 3.12–3.14 and Hassfest.

**Not a production-ready release.** Real Home Assistant lifecycle, full regional PBF performance and live TomTom behavior have not been validated. Remaining work includes joint traffic/map expansion, recovery and Taxi reference coverage, full slot parity and operational safeguards. Model optimality claims are conditional.

Fresh installation only; no migration from the old MeetUp integration. Both repositories use the same `meetup` integration domain, so do not install them simultaneously. Remove the old entry and component directory after backing up configuration before replacing it.

The attached TXT bundle contains the integration text sources from this exact release commit, plus HACS metadata and these notes.
