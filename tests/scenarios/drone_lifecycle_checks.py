"""Checks for the drone lifecycle, battery logic and smaller library fixes.

Run:  uv run python tests/scenarios/drone_lifecycle_checks.py
Exits with status 1 if any check fails.

Covers:
- task acceptance rules (rejected while stored, charging, or too low on battery);
- low battery: the task is reported FAILED immediately, the drone flies back
  to its real base (not the origin), then switches to CHARGING;
- a stored drone charges to 100 % and becomes IDLE;
- storing a drone mid-task reports the task as FAILED;
- a completed exploration reports COMPLETED, then the drone flies back to
  its base, starts CHARGING and signals return completion;
- PathPlanner (A*, blocked roads, obstacle tolerance), default Robot pose, GroundRobot import,
  Twist.copy independence, and that both mission control modules import.
"""

from dcs_world.communication.messages import ExplorationTaskMessage, MonitoringTaskMessage
from dcs_world.geometry import Pose, Position, Twist
from dcs_world.robot.drone import Drone
from dcs_world.robot.ground_robot import GroundRobot
from dcs_world.robot.utils import DeploymentState, PathPlanner, RobotStatus
from dcs_world.world import Map

import dcs_world.mission_control  # noqa: F401  (import check)
import dcs_world.system.mission_control  # noqa: F401  (import check)

from checks import check, finish

# ------------------------------------------------------------------
# Task acceptance and low-battery return
# ------------------------------------------------------------------

base = Pose.from_coordinates(5, 5, 1, 0)
drone = Drone(id="drone_1", init_pose=base, init_soc=15.0, base_location=base)

response = drone.assign_exploration(
    ExplorationTaskMessage("t0", [Pose.from_coordinates(6, 6, 1, 0)])
)
check("task rejected while stored", response.status.name == "REJECTED", response.reason)

drone.deployment_state = DeploymentState.DEPLOYED
response = drone.assign_exploration(
    ExplorationTaskMessage("t1", [Pose.from_coordinates(45, 5, 1, 0)])
)
check("task accepted when deployed", response.status.name == "ACCEPTED")

responses, steps = [], 0
while drone.status != RobotStatus.CHARGING and steps < 200000:
    drone.run(0.05)
    steps += 1
    while (r := drone.consume_exploration_response()) is not None:
        responses.append(r)

check("low battery reports the task as FAILED",
      [r.status.name for r in responses] == ["FAILED"],
      [(r.status.name, r.reason) for r in responses])
check("drone returned to its real base", abs(drone.pose.x - 5) < 0.2 and abs(drone.pose.y - 5) < 0.2,
      (round(drone.pose.x, 2), round(drone.pose.y, 2)))
check("drone is charging and signalled return completion",
      drone.status == RobotStatus.CHARGING and drone.return_completed)

response = drone.assign_monitoring(MonitoringTaskMessage("m1", Pose.from_coordinates(6, 6, 1, 0)))
check("task rejected while charging", response.status.name == "REJECTED", response.reason)

# ------------------------------------------------------------------
# Charging while stored
# ------------------------------------------------------------------

drone.deployment_state = DeploymentState.STORED
drone.stop_for_storage()

elapsed = 0.0
drone.run_stored(0.05)
while drone.status != RobotStatus.IDLE and elapsed < 1000:
    drone.run_stored(0.05)
    elapsed += 0.05

check("stored drone charges to 100 % and becomes IDLE",
      drone.soc >= 100.0 and drone.status == RobotStatus.IDLE, f"{drone.soc:.0f}% after {elapsed:.0f}s")

# ------------------------------------------------------------------
# Storing mid-task
# ------------------------------------------------------------------

drone.deployment_state = DeploymentState.DEPLOYED
drone.assign_exploration(ExplorationTaskMessage("t2", [Pose.from_coordinates(9, 9, 1, 0)]))
drone.run(0.05)
drone.deployment_state = DeploymentState.STORED
drone.stop_for_storage()
response = drone.consume_exploration_response()
check("storing mid-task reports FAILED",
      response is not None and response.status.name == "FAILED",
      response and response.reason)

# ------------------------------------------------------------------
# Return to base after a completed exploration
# ------------------------------------------------------------------

drone = Drone(id="drone_2", init_pose=base, init_soc=100.0, base_location=base)
drone.deployment_state = DeploymentState.DEPLOYED
drone.assign_exploration(ExplorationTaskMessage("t3", [
    Pose.from_coordinates(7, 5, 1, 0),
    Pose.from_coordinates(7, 7, 1, 0),
]))

responses, returning_seen, steps = [], False, 0
while drone.status != RobotStatus.CHARGING and steps < 20000:
    drone.run(0.05)
    steps += 1
    returning_seen |= drone.status == RobotStatus.RETURNING
    while (r := drone.consume_exploration_response()) is not None:
        responses.append(r)

check("completed exploration reports COMPLETED",
      [r.status.name for r in responses] == ["COMPLETED"],
      [(r.status.name, r.reason) for r in responses])
check("drone returns to base after the last waypoint", returning_seen)
check("drone is back at its base, charging, with return completion signalled",
      abs(drone.pose.x - 5) < 0.2 and abs(drone.pose.y - 5) < 0.2
      and drone.status == RobotStatus.CHARGING and drone.return_completed,
      (round(drone.pose.x, 2), round(drone.pose.y, 2), drone.status.name))

# ------------------------------------------------------------------
# Smaller fixes
# ------------------------------------------------------------------

default_pose = Drone(id="x").pose
check("Robot without init_pose starts at the origin",
      (default_pose.x, default_pose.y, default_pose.z) == (0.0, 0.0, 0.0))

world_map = Map()
world_map.generate_map()
planner = PathPlanner(world_map.road_network)
path = planner.plan_path(Position(0.0, 0.0), Position(4.0, 4.0))
check("PathPlanner finds a shortest road path", path is not None and len(path) == 5,
      path and len(path))

planner.add_obstacle(Position(1.0, 0.0))
check("PathPlanner detects a blocked road",
      planner.is_road_blocked(Position(0.0, 0.0), Position(2.0, 0.0)))

planner = PathPlanner(world_map.road_network)
planner.add_obstacle(Position(1.0, 2.2))  # 0.2 m off the road's centre line
check("an obstacle off the centre line (within tolerance) blocks its road",
      planner.is_road_blocked(Position(0.0, 2.0), Position(2.0, 2.0)))

planner = PathPlanner(world_map.road_network)
planner.add_obstacle(Position(0.4, 0.1))  # on road (0,0)-(2,0), 0.4 m from the corner
check("an obstacle near an intersection does not block the crossing road",
      not planner.is_road_blocked(Position(0.0, 0.0), Position(0.0, 2.0)))

check("GroundRobot can be created", GroundRobot(id="g").ROBOT_TYPE == "GroundRobot")

twist = Twist(linear=(1, 2, 3), angular=(0, 0, 1))
copy = twist.copy()
copy.linear.x = 99
check("Twist.copy is independent of the original", twist.linear.x == 1)

finish()
