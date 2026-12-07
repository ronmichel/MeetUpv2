# MeetUpv2 v0.8.2

## Routing reliability and bounded recovery

- Preserve normal Car GPS recovery within the configured extended snap radius without marking it as an uncertain last-resort hypothesis.
- Preserve the completion state when restoring a valid route after optional expansion.
- Bound connection search and refresh with a 180-second cooperative deadline, including existing solver cancellation hooks; retain the 45-second online optimization limit.
- Limit last-resort recovery to eight iterations, avoid repeated exhausted Car hypotheses, and permit explicit paid alternative Walking and Taxi attachments.
- Use bounded multimodal connectivity checks to avoid futile solves; expand the corridor after a distant snap when needed.
- No changes to solver.py or PBF/cache schemas.

## Validation

PR #32: offline validation, HACS and Hassfest passed. All twelve calculations in the three exact v0.8.1 failure replays returned routes with no audit errors.

| Seed / case | v0.8.1 cold | PR #32 cold | Result |
| --- | ---: | ---: | --- |
| 130330 / 5 | 307.77 s | 43.93 s | Route |
| 130331 / 2 | 1650.99 s | 3.59 s | Route |
| 110121 / 6 | 83.76 s | 0.28 s | Route |

The 288-scenario Oberbayern gate on the PR head returned 1150/1152 routes. Two cold-start calculations reached the map time limit (25–40 km, three and four participants); all subsequent phases returned routes. The full random gate is not green and optimality is not claimed for estimated routes.

[Exact replays](https://github.com/ronmichel/MeetUpv2/actions/runs/47768998422) · [Random gate](https://github.com/ronmichel/MeetUpv2/actions/runs/47768998248) · [Offline validation](https://github.com/ronmichel/MeetUpv2/actions/runs/47768998532)
