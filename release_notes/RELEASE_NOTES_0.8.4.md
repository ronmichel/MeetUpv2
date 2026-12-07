# MeetUpv2 v0.8.4

- Replace legacy slow/blocker logs with a bounded RAM flight recorder (PR #35). Independent first-route and certified-route thresholds default to 15 and 45 seconds; set both to zero to disable recording.
- Triggered reports are written locally to /media/meetup/logs/ (fallback: Home Assistant config directory, meetup/logs/), with a 25-file rotation and credential redaction. Reports contain private GPS coordinates and entity IDs; review before sharing.
- Consolidate CI workflows, with seeded synthetic and real Oberbayern PBF scenarios, simulated traffic, replay and bounded live Overpass tests (PR #36).
- No routing algorithm, traffic scheduling, dependency or cache-schema changes. The currently reported live TomTom incomplete-data/refresh-limit issue is not fixed in this release; the new recorder is intended to collect evidence for its diagnosis.
- Offline validation and paired flight-recorder performance comparisons passed. New random real-map tests and historical replay are separate diagnostic runs; no claim that all real-world cases pass.
