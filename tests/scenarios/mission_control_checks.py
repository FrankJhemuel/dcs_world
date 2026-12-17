"""Checks for obstacle detections in Mission Control (no broker needed).

Run:  uv run python tests/scenarios/mission_control_checks.py
Exits with status 1 if any check fails.

Covers:
- every map obstacle has a unique ID "obstacle_<n>" (its scene alias) that
  Map.get_obstacle_by_id finds;
- MissionControl.register_obstacle keeps one entry per obstacle and rejects
  unknown IDs; the menu's obstacle subscriber callback ignores them;
- obstacle_positions fed to a PathPlanner block exactly the road segments
  the obstacles stand on (for ground robot planning);
- position estimates: the weighted mean of the measurements and its variance,
  invalid measurements, and what menu 3 shows;
- formation sweep selection: the rows of an area, which drones are
  candidates, the charge needed per formation size (less with more drones),
  eligible and ineligible drones, and the choice of the drones with the
  most charge.
"""

import contextlib
import io
import itertools
import math
import random
import time

import dcs_world.mission_control as app
from dcs_world.communication.messages import ObstacleMessage
from dcs_world.communication.serializer import deserialize, serialize
from dcs_world.geometry import Pose, Position, Twist
from dcs_world.robot.formation import area_columns, area_rows
from dcs_world.robot.obstacle_sensor import ObstacleSensor
from dcs_world.robot.utils import DeploymentState, RobotStatus
from dcs_world.robot.utils.task_status import TaskStatus
from dcs_world.system.model.robot_model import RobotModel
from dcs_world.robot.utils import PathPlanner
from dcs_world.system import MissionControl
from dcs_world.system.model.obstacle_model import ObstacleModel
from dcs_world.system.obstacle_estimate import ObstacleEstimate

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
# Position estimates
# ------------------------------------------------------------------

check("no measurement, no estimate", mission_control.obstacle_estimates == {})

DRONE, GROUND = 0.15 ** 2, 0.05 ** 2
measured = [("drone_1", 3.2, 6.1, DRONE), ("drone_2", 2.9, 5.8, DRONE), ("ground_robot_1", 3.03, 6.02, GROUND)]


def fuse(reports):
    robot, x, y, variance = reports[0]
    estimate = ObstacleEstimate.first(robot, Position(x, y), variance)
    for robot, x, y, variance in reports[1:]:
        estimate = estimate.updated(robot, Position(x, y), variance)
    return estimate


weights = [1 / m[3] for m in measured]
mean = [sum(w * m[axis] for w, m in zip(weights, measured)) / sum(weights) for axis in (1, 2)]
results = [fuse(order) for order in itertools.permutations(measured)]
check("the estimate is the mean weighted by 1 / variance, in any order",
      all(math.dist((e.position.x, e.position.y), mean) < 1e-9 and math.isclose(e.variance, 1 / sum(weights))
          for e in results))
variances = [fuse(measured[:n]).variance for n in (1, 2, 3)]
check("every report lowers the variance", variances == sorted(variances, reverse=True) and len(set(variances)) == 3,
      variances)
check("one ground robot report counts as much as nine drone reports",
      math.isclose(fuse([("drone_1", 0, 0, DRONE)] * 9).variance, GROUND))

rng = random.Random(1)
drone_sensor, ground_sensor = ObstacleSensor(0.15, 3.0, rng), ObstacleSensor(0.05, 3.0, rng)
trials, inside = 4000, 0
for _ in range(trials):
    reports = [(r, p.x, p.y, v) for r, (p, v) in (
        ("drone_1", drone_sensor.measure(first.position)), ("drone_2", drone_sensor.measure(first.position)),
        ("ground_robot_1", ground_sensor.measure(first.position)))]
    e = fuse(reports)
    inside += (abs(e.position.x - first.position.x) < e.margin) + (abs(e.position.y - first.position.y) < e.margin)
share = inside / (2 * trials)
check("the true position is within the margin 95 % of the time", 0.94 < share < 0.96, f"{share:.3f}")

for std in (0.0, -1.0, math.nan):
    try:
        ObstacleSensor(std, 3.0)
        rejected = False
    except ValueError:
        rejected = True
    check(f"a sensor with std {std} is rejected", rejected)

with contextlib.redirect_stdout(io.StringIO()) as listing:
    app.display_obstacles()
check("menu: an obstacle without a measurement", "no position measured yet" in listing.getvalue())

fourth = obstacles[3]
for variance in (0.0, -1.0, math.nan, math.inf, None):
    app.on_obstacle_message(ObstacleMessage(6.5, "drone_1", fourth.id, Position(1.0, 1.0), variance))
app.on_obstacle_message(ObstacleMessage(6.5, "drone_1", fourth.id, Position(math.nan, 1.0), DRONE))
check("invalid measurements are ignored, nothing is stored",
      fourth.id not in mission_control.obstacles and fourth.id not in mission_control.obstacle_estimates)

for robot, x, y, variance in measured:
    message = ObstacleMessage(6.6, robot, first.id, Position(x, y), variance)
    app.on_obstacle_message(deserialize(serialize(message), ObstacleMessage))
estimate = mission_control.obstacle_estimates[first.id]
check("reports through the callback (and the serializer) are combined",
      estimate == fuse(measured), estimate)
check("obstacle_positions keeps the map positions", mission_control.obstacle_positions[0] == first.position)

with contextlib.redirect_stdout(io.StringIO()) as listing:
    app.display_obstacles()
error = math.dist((estimate.position.x, estimate.position.y), (first.position.x, first.position.y))
check("menu: estimate, variance, reports and true error",
      all(text in listing.getvalue() for text in (
          f"Estimate: ({mean[0]:.2f}, {mean[1]:.2f})", "Variance: 0.0020 m² (± 0.09 m per axis, 95 %)",
          "Reports: 3 (2 drone, 1 ground robot)", f"Error to true position: {error:.2f} m",
          "Last detected by robot id: ground_robot_1")), listing.getvalue())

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

# ------------------------------------------------------------------
# Formation sweep: drone selection by charge
# ------------------------------------------------------------------

config = world_map.config
full = mission_control.get_exploration_bounds()
check("the whole map has rows+1 intersection rows and cols+1 columns",
      len(area_rows(full, config)) == config.rows + 1
      and len(area_columns(full, config)) == config.cols + 1)
check("a custom area on the grid lines includes its edge streets",
      area_rows((0.0, 4.0, 2.0, 6.0), config) == [2.0, 4.0, 6.0]
      and area_columns((0.5, 4.0, 0.0, 2.0), config) == [2.0, 4.0])

home = Pose.from_coordinates(-1.0, 0.0, 1.0, 0.0)


def drone_model(drone_id, soc, status=RobotStatus.IDLE,
                deployment=DeploymentState.STORED, task=TaskStatus.IDLE):
    return RobotModel(
        timestamp=time.time(), id=drone_id, robot_type="Drone", pose=home.copy(),
        velocity=Twist((0, 0, 0), (0, 0, 0)), soc=soc, status=status,
        task_status=task, deployment_state=deployment, base_location=home.copy(),
    )


selector = MissionControl()
for model in (
    drone_model("drone_1", 100.0),
    drone_model("drone_2", 100.0),
    drone_model("drone_10", 95.0),
    drone_model("drone_3", 40.0, status=RobotStatus.CHARGING),
    drone_model("drone_4", 30.0),
    drone_model("drone_5", 100.0, status=RobotStatus.ERROR),
    drone_model("drone_6", 100.0, status=RobotStatus.RETURNING,
                deployment=DeploymentState.DEPLOYED),
    drone_model("drone_7", 100.0, status=RobotStatus.IDLE,
                deployment=DeploymentState.DEPLOYED, task=TaskStatus.COMPLETED),
):
    selector.add_drone(model)

candidates = set(selector.sweep_candidates())
check("candidates: stored idle or charging, and deployed free drones",
      candidates == {"drone_1", "drone_2", "drone_10", "drone_3", "drone_4", "drone_7"},
      sorted(candidates))

options = selector.sweep_options(full)
needed = [option.required_soc for option in options]
check("one option per formation size up to the candidates",
      [option.n for option in options] == list(range(1, 7)), [o.n for o in options])
check("more drones never need more charge each",
      all(a >= b - 1e-9 for a, b in zip(needed, needed[1:])) and needed[0] > needed[-1], [round(x, 1) for x in needed])

one, six = options[0], options[-1]
check("N=1: low-charge drones are ineligible because of charge",
      {"drone_3", "drone_4"} <= set(one.ineligible), one.ineligible)
check("ineligible drones carry their charge and the charge they need",
      all(soc < need for soc, need in one.ineligible.values()))
check("eligible drones are sorted by charge, highest first",
      [selector.get_drone(d).soc for d in one.eligible]
      == sorted((selector.get_drone(d).soc for d in one.eligible), reverse=True))

drone_4_ok = [o.n for o in options if "drone_4" in o.eligible]
check("a 30 % drone becomes eligible once the formation is large enough",
      bool(drone_4_ok) and drone_4_ok == list(range(drone_4_ok[0], 7)), drone_4_ok)

selected = selector.select_sweep_drones(full, 3)
check("select_sweep_drones picks the drones with the most charge",
      selected == options[2].eligible[:3] and "drone_4" not in selected, selected)

infeasible = [o for o in options if not o.feasible]
if infeasible:
    try:
        selector.select_sweep_drones(full, infeasible[0].n)
        refused = False
    except ValueError:
        refused = True
    check("a formation size without enough charged drones is refused", refused)
else:
    check("every formation size is feasible with these charges", six.feasible)

try:
    selector.select_sweep_drones(full, 99)
    refused = False
except ValueError:
    refused = True
check("more drones than candidates is refused", refused)

finish()
