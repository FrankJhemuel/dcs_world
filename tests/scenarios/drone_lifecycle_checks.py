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
- deploying a drone that is still charging stops the charging, so it can
  accept a formation sweep; low battery during a sweep reports FAILED and
  publishes LEFT to the other members;
- monitoring is persistent: the drone holds its station (no COMPLETED on
  arrival), uses charge at the hover rate only while holding, accepts a new
  station with the same task ID and rejects another task, and on release
  reports COMPLETED, leaves along the street, flies home and starts CHARGING;
- PathPlanner (A*, blocked roads, obstacle tolerance), default Robot pose, GroundRobot import,
  Twist.copy independence, and that both mission control modules import.
"""

from dcs_world.communication.messages import (
    ExplorationTaskMessage,
    FormationMemberState,
    FormationSweepTaskMessage,
    MonitoringTaskMessage,
)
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
# Persistent monitoring: hold, hover drain, retarget, release
# ------------------------------------------------------------------

pad = Pose.from_coordinates(-1, 0, 0.2, 0)
monitor = Drone(id="drone_5", init_pose=pad, base_location=pad)
monitor.activate()
station = Pose.from_coordinates(4, 4, 1.0, 0)

soc_before = monitor.soc
monitor.run(1.0)
check("no hover drain while idle", monitor.soc == soc_before)

response = monitor.assign_monitoring(MonitoringTaskMessage("m5", station))
check("monitoring accepted", response.status.name == "ACCEPTED", response.reason)

steps = 0
while not monitor.on_station and steps < 40000:
    monitor.run(0.05)
    steps += 1
check("the monitor reaches its station at the station altitude",
      monitor.on_station and abs(monitor.pose.z - 1.0) < 0.15,
      (round(monitor.pose.x, 2), round(monitor.pose.y, 2), round(monitor.pose.z, 2)))
check("no COMPLETED on arrival (monitoring is persistent)",
      monitor.consume_monitoring_response() is None
      and monitor.task_status.name == "MONITORING")

for _ in range(100):    # settle: moving the last centimetres costs charge too
    monitor.run(0.05)
for _ in range(100):   # settle onto the station altitude first
    monitor.run(0.05)
check("the monitor settles exactly onto the station altitude",
      abs(monitor.pose.z - 1.0) < 0.01, round(monitor.pose.z, 3))
soc_before = monitor.soc
for _ in range(200):
    monitor.run(0.05)
check("hover drain on station",
      abs((soc_before - monitor.soc) - 10 * monitor.config.charge_use_rate_per_second_idling) < 1e-6,
      f"{soc_before - monitor.soc:.3f}%")

response = monitor.assign_monitoring(MonitoringTaskMessage("other", station))
check("another monitoring task is rejected while monitoring",
      response.status.name == "REJECTED")

response = monitor.assign_monitoring(
    MonitoringTaskMessage("m5", Pose.from_coordinates(6, 4, 1.0, 0)))
check("the same task ID moves the monitor to a new station",
      response.status.name == "ACCEPTED" and not monitor.on_station, response.reason)
steps = 0
while not monitor.on_station and steps < 40000:
    monitor.run(0.05)
    steps += 1
check("the monitor holds the new station",
      monitor.on_station and abs(monitor.pose.x - 6) < 0.15, round(monitor.pose.x, 2))

check("a release for another task is ignored", not monitor.release_monitoring("other"))
check("release accepted", monitor.release_monitoring("m5"))
response = monitor.consume_monitoring_response()
check("release reports COMPLETED", response is not None and response.status.name == "COMPLETED",
      response)
monitor.run(0.05)
check("released: returning, no longer holding",
      monitor.status == RobotStatus.RETURNING and not monitor.on_station)

start_x, left_street = monitor.pose.x, False
steps = 0
while monitor.status != RobotStatus.CHARGING and steps < 40000:
    monitor.run(0.05)
    steps += 1
    if monitor.pose.z < 1.2 and abs(monitor.pose.x - start_x) >= 0.9:
        left_street = True
check("released: leaves along the street before climbing", left_street)
check("released: flies home and starts CHARGING",
      monitor.status == RobotStatus.CHARGING and monitor.return_completed
      and abs(monitor.pose.x + 1) < 0.15 and abs(monitor.pose.z - 0.2) < 0.15,
      (round(monitor.pose.x, 2), round(monitor.pose.y, 2), round(monitor.pose.z, 2)))

# ------------------------------------------------------------------
# Formation sweep: deploying while charging, low battery mid-sweep
# ------------------------------------------------------------------

sweeper = Drone(id="drone_8", init_pose=Pose.from_coordinates(2, 2, 1, 0),
                init_soc=60.0, base_location=base)
sweeper.status = RobotStatus.CHARGING          # stored and still charging
sweeper.activate()
check("a charging drone stops charging when deployed",
      sweeper.status == RobotStatus.IDLE
      and sweeper.deployment_state == DeploymentState.DEPLOYED)

sweep = FormationSweepTaskMessage("f1", ["drone_8", "drone_9"], [0.0, 8.0, 0.0, 4.0], 1.0)
response = sweeper.assign_formation_sweep(sweep)
check("the deployed drone accepts the formation sweep",
      response.status.name == "ACCEPTED", response.reason)

stranger = Drone(id="drone_42", init_pose=base, base_location=base)
stranger.activate()
check("a drone that is not a member rejects the sweep",
      stranger.assign_formation_sweep(sweep).status.name == "REJECTED")

sweeper.run(0.05)
first_state = sweeper.consume_formation_state()
check("an active member publishes its state",
      first_state is not None and first_state.state == FormationMemberState.ACTIVE)
check("state messages are rate-limited",
      sweeper.consume_formation_state() is None)

sweeper.soc = sweeper.required_return_battery - 0.5
sweeper.run(0.05)
response = sweeper.consume_exploration_response()
left = sweeper.consume_formation_state()
check("low battery mid-sweep reports FAILED",
      response is not None and response.status.name == "FAILED",
      response and response.reason)
check("low battery mid-sweep publishes LEFT for the other members",
      left is not None and left.state == FormationMemberState.LEFT)
check("after leaving, no more state messages",
      sweeper.consume_formation_state() is None and sweeper.formation is None)
check("the drone flies home", sweeper.status == RobotStatus.RETURNING)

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
