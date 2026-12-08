# MeetUpv2 v0.9.5

- Distinguish sequential short vector matches from overlapping parallel-road ambiguity.
- Retain dense vector matching indices and exact solve memos keyed by pinned tile and holdover evidence.
- Do not publish a distant zero-drive Car fallback before recovery; keep mandatory traffic acquisition and recovery within the connection budget.
- Restrict the two-open-endpoint interior exception to root edges, including shared transfer edges, preserving the conditional first-incidence proof.
- Keep strict-Car traffic isolation hints on the car network and use constant-time open-node membership.
