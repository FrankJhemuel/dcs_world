"""Checks for obstacle detections in Mission Control (no broker needed).

Run:  uv run python tests/scenarios/mission_control_checks.py
Exits with status 1 if any check fails.

Covers:
- every map obstacle has a unique ID "obstacle_<n>" (its scene alias) that
  Map.get_obstacle_by_id finds;
- MissionControl.register_obstacle keeps one entry per obstacle and rejects
  unknown IDs; the menu's obstacle subscriber callback ignores them;
- obstacle_positions fed to a PathPlanner block exactly the road segments
  the obstacles stand on (for ground robot planning).
"""

import contextlib
import io

import dcs_world.mission_control as app
from dcs_world.communication.messages import ObstacleMessage
from dcs_world.geometry import Position
from dcs_world.robot.utils import PathPlanner
from dcs_world.system import MissionControl
from dcs_world.system.model.obstacle_model import ObstacleModel

from checks import check, finish

mission_control = MissionControl()
world_map = mission_control.map
obstacles = world_map.obstacles

# ------------------------------------------------------------------
# Map obstacle IDs
# ------------------------------------------------------------------

ids = [obstacle.id for obstacle in obstacles]
check("the map has obstacles", len(obstacles) > 0, len(obstacles))
check("obstacle IDs are obstacle_1..obstacle_N",
      ids == [f"obstacle_{n}" for n in range(1, len(obstacles) + 1)], ids[:3])
check("get_obstacle_by_id finds every obstacle",
      all(world_map.get_obstacle_by_id(o.id) is o for o in obstacles))
check("get_obstacle finds every obstacle by position",
      all(world_map.get_obstacle(o.position) is o for o in obstacles))
check("unknown IDs are not found", world_map.get_obstacle_by_id("obstacle_0") is None)

# ------------------------------------------------------------------
# Registration
# ------------------------------------------------------------------

first, second = obstacles[0], obstacles[1]
mission_control.register_obstacle(ObstacleModel(1.0, "drone_1", first.id))
mission_control.register_obstacle(ObstacleModel(2.0, "drone_2", first.id))
mission_control.register_obstacle(ObstacleModel(3.0, "drone_1", second.id))
check("one entry per obstacle", len(mission_control.obstacles) == 2, len(mission_control.obstacles))
check("the latest detection is kept", mission_control.obstacles[first.id].id == "drone_2")

try:
    mission_control.register_obstacle(ObstacleModel(4.0, "drone_1", "obstacle_9999"))
    rejected = False
except ValueError:
    rejected = True
check("unknown obstacle IDs are rejected", rejected)

app.mission_control = mission_control
with contextlib.redirect_stdout(io.StringIO()):
    app.on_obstacle_message(ObstacleMessage(5.0, "drone_1", "obstacle_9999"))
    app.on_obstacle_message(ObstacleMessage(6.0, "drone_3", obstacles[2].id))
    app.display_obstacles()
check("the subscriber callback ignores unknown IDs and registers known ones",
      len(mission_control.obstacles) == 3, len(mission_control.obstacles))

check("obstacle_positions gives the map positions",
      mission_control.obstacle_positions == [first.position, second.position, obstacles[2].position])

# ------------------------------------------------------------------
# A* planning with all obstacles known
# ------------------------------------------------------------------

for obstacle in obstacles:
    mission_control.register_obstacle(ObstacleModel(7.0, "drone_1", obstacle.id))

planner = PathPlanner(world_map.road_network)
for position in mission_control.obstacle_positions:
    planner.add_obstacle(position)

network = world_map.road_network
segments = {
    tuple(sorted(((a.x, a.y), (b.x, b.y))))
    for a in network.get_intersections()
    for b in network.get_neighbors(a)
}
blocked = [
    (a, b) for a, b in segments
    if planner.is_road_blocked(Position(*a), Position(*b))
]
check("each obstacle blocks exactly one road segment", len(blocked) == len(obstacles),
      f"{len(blocked)} blocked, {len(obstacles)} obstacles")

finish()
