# MeetUpv2 v0.6.1 — Diagnostics hotfix

- Retain known snap/client errors and strictly allowlisted map issue codes in diagnostics and slow logs, including early map acquisition reasons.
- Include current PBF index status (disabled, pending, building, ready) in diagnostics and slow-run reports. Filesystem/index checks run outside the HA event loop and are not performed on fast or disabled logging runs. Pending includes unavailable local extracts or failed indexing.

No routing, cache format, configuration or dependency changes. Field-test baseline; native HA and actual regional tests remain separate.
