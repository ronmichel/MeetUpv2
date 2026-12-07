# MeetUpv2 v0.7.6 — Fixed-target first-exit proof

Use admissible A* priorities for fixed-target first-exit lower bounds, including the existing 50,000-visit cutoff. Strict Car can enter walking egress but cannot reboard; its walking states use walking speed, while Taxi keeps the car speed cap in its relaxed walking states. Free-meeting Dijkstra priorities and the conditional certificate scope remain unchanged. No PBF index change or new dependencies.
