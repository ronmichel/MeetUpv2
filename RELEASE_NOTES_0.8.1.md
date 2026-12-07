# MeetUpv2 v0.8.1 — Routing reliability and solver cleanup

Merge [PR #31](https://github.com/ronmichel/MeetUpv2/pull/31): solver and snap-recovery refinements, cleanup of graph preparation, search and zone approach, and regression coverage. Includes real-OSM stress tests, seeded Oberbayern scenarios, exact failure replay and solver ablation tooling.

The PR-head regular validation passed ([CI](https://github.com/ronmichel/MeetUpv2/actions/runs/47719480307)); the release pipeline repeats validation on main. The expanded random Oberbayern gate runs on the exact published release commit, without live traffic, with 288 scenarios (24 matrix jobs, 12 scenarios each), fresh seeds, unchanged PBF checksum and both geographic and road-near GPS strata. Results are not yet established by the regular CI.
