"""Obstacle avoidance scenarios: go around when possible, climb only when stuck.

Run:  uv run python tests/scenarios/avoidance_scenarios.py
Exits with status 1 if any scenario does not meet its expectation.

Each scenario has an expected number of vertical escapes ("climbs"):
- 0 where the drone can go around (single buildings, city blocks);
- 1 where going around cannot work (long wall, U-shaped trap) or the
  waypoint itself is occupied (accepted from directly above).
Every scenario must complete without entering a building.
"""

import random
import sys

from sim_harness import box, fly, silence_drone_logs

silence_drone_logs()

rng = random.Random(42)
city = [box(c * 2 + 1, r * 2 + 1) for r in range(3) for c in range(5) if rng.random() < 0.6]

# (name, start, waypoints, boxes, blockers, expected climbs)
SCENARIOS = [
    ("building in the way", (0, 0.1), [(4, 0)], [box(2, 0)], (), 0),
    ("diagonal across 1 block", (2, 0), [(0, 2)], [box(1, 1)], (), 0),
    ("row change across city", (10, 0), [(0, 2)], city, (), 0),
    ("row change, full row", (10, 0), [(0, 2)], [box(c * 2 + 1, 1) for c in range(5)], (), 0),
    ("long wall (8 m)", (0, 0), [(4, 0)], [box(2, 0, 0.2, 8)], (), 1),
    ("U-shaped trap", (0, 0), [(4, 0)],
     [box(1.2, 0, 0.2, 2.4), box(0.1, 1.1, 2.4, 0.2), box(0.1, -1.1, 2.4, 0.2)], (), 1),
    ("waypoint occupied by a drone", (0, 0), [(3, 0)], [], [(3.0, 0.0, 1.0)], 1),
]

failed = 0

for name, start, waypoints, boxes, blockers, expected_climbs in SCENARIOS:
    result = fly(name, start, waypoints, boxes, blockers)
    passed = result.ok and result.climbs == expected_climbs
    failed += not passed
    print(f"{'PASS' if passed else 'FAIL'}  {result}  (expected climbs={expected_climbs})")

sys.exit(1 if failed else 0)
