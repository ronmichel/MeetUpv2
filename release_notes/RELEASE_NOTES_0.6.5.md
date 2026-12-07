# MeetUpv2 v0.6.5 — Focused cleanup and config type fix

- Native integer number boxes reject fractional values and store integers; decimal boxes remain floats. No setup slider regression.
- Retain the small concrete ride adapter boundary for future multimodal work; remove unused speculative protocol and methods. Public transport is not yet implemented.
- Remove unused TomTom attributes, redundant overlay state and unused result cutoff fields. Keep actual route cost, split topology, matching gates and search stopping behavior. Retain the TargetSnap settled counter used by lazy-field regression tests.
- Share status tokens, simplify stationary checks and pending snapshots, avoid repeated GPS reads, remove duplicate tile protection and internal proof fields before publication.

No new runtime modules/dependencies or migrations. Existing config entries retain their saved values until options are saved again. Real regional/traffic tests remain open.
