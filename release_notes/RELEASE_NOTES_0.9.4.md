# MeetUpv2 v0.9.4

- Fetch traffic before publishing a route checkpoint; prevent intermediate unavailable status and preserve mandatory connection time.
- Prefer small sealed source or destination islands; use bounded local traffic isolation hints.
- Keep five-minute slowdown history for actual route witnesses instead of unrelated matched roads.
- Prioritize current route tiles over speculative prefetch and refresh traffic when a stationary map must be recalculated.
- Avoid generator allocation in nearest-edge BVH traversal.
