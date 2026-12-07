# MeetUpv2 v0.1.1

First regular, non-prerelease GitHub release of the clean-slate integration.

- Declare the Home Assistant config-entry-only configuration schema while preserving offline routing imports.
- Reject Hassfest integration warnings in CI rather than treating a warning-only run as clean.
- Use native Node.js 24 GitHub Actions and attach the complete integration TXT review bundle from the exact release commit.
- No changes to routing logic since v0.1.0.

This is an early field-test version, not a production-readiness certification. Known routing and operational limitations remain as described in the v0.1.0 notes. Fresh installation only; do not install both repositories simultaneously because both use the same `meetup` domain.

The TXT bundle is generated from this release commit.
