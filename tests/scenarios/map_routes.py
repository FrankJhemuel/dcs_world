"""Full exploration routes over generated maps.

Flies one drone through every road intersection of a generated map in
row-major order (the order mission control plans; the diagonal row changes
are intentional, they keep drones near buildings for POI detection).

Run:
    uv run python tests/scenarios/map_routes.py          # 4x4 maps, 4 seeds (~1 min)
    uv run python tests/scenarios/map_routes.py --full   # 10x10 map from config, 5 seeds (~1 min)
    uv run python tests/scenarios/map_routes.py --why    # also log where/why each climb happens

Exits with status 1 if a route does not complete or enters a building.
Climbs are reported but allowed; reference values at the time of writing:
4x4 maps 0 climbs per route; 10x10 maps 1-5 per route, all on row changes.
"""

import sys
from collections import Counter

from dcs_world.world import Map, MapConfig

from sim_harness import fly, map_boxes, silence_drone_logs

silence_drone_logs()

full = "--full" in sys.argv
why = "--why" in sys.argv

seeds = (42, 7, 123, 2024, 99) if full else (1, 2, 3, 42)
failed = 0
reasons = Counter()

for seed in seeds:
    world_map = Map() if full else Map(MapConfig(seed=seed, rows=4, cols=4))
    world_map.generate_map(seed=seed)

    waypoints = [(p.x, p.y) for p in world_map.road_network.get_intersections()]
    boxes = map_boxes(world_map)

    def on_climb(drone, index):
        previous = waypoints[index - 1] if index > 0 else (0.0, 0.0)
        target = waypoints[index]
        leg = "row change" if abs(target[1] - previous[1]) > 0.1 else "same row"
        reasons[leg] += 1
        print(f"    climb on {leg} leg {previous} -> {target} at "
              f"({drone.pose.x:.2f}, {drone.pose.y:.2f})")

    name = f"seed {seed}: {len(boxes)} bldgs, {len(waypoints)} wps"
    result = fly(name, (0.0, 0.0), waypoints, boxes,
                 t_max=20000 if full else 4000,
                 on_climb=on_climb if why else None)

    failed += not result.ok
    print(f"{'PASS' if result.ok else 'FAIL'}  {result}")

if why:
    print("climbs by leg type:", dict(reasons))

sys.exit(1 if failed else 0)
