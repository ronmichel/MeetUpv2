# MeetUpv2 v0.5.1 — Home Assistant hotfix

- Active source selectors no longer reserve sources assigned to inactive slots. Claiming an inactive source clears only its old assignment; inactive mode, speed and traffic preferences stay intact.
- Setup activates at least as many slots as selected sources, without reducing an explicitly larger count.
- Idle refreshes consider effective Car/Taxi traffic rather than stored switches belonging to walkers or zones. Incomplete active traffic still resumes normally.
- GPS age checks fall back to last_updated when last_reported is missing or None.

No routing changes, new runtime modules or dependencies. Package 5 remains separate.
