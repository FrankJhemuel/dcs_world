"""Checks for coppelia/drone.py driven by a fake `sim` (no CoppeliaSim needed).

Run:  uv run python tests/scenarios/drone_script_checks.py
Exits with status 1 if any check fails.

Covers the heap/stall fixes and the obstacle detection pipeline:
- init and task replies never block (no publisher handshake in drones);
- the drone ID comes from the model alias set by the base;
- status is rate-limited (~1 Hz stored, ~5 Hz active); POIs reported once;
- detect_objects ignores the drone's own body, ground and roads, reads
  auto-handled sensors and computes only explicitly handled ones, reports
  POIs only within DETECTION_RANGE, keeps surface normals, merges repeated
  points and forgets them after OBSTACLE_MEMORY;
- the downward sensor records ground obstacles (not roofs or the drone's own
  body) as obstacle detections, reported once per obstacle, and roofs as
  POI detections;
- cleanup closes sockets and re-attaches (or removes) the detached target.

Sockets connect to the broker endpoints but no broker is needed.
"""

import time

from dcs_world.communication.messages import ExplorationTaskMessage, RobotActivationMessage
from dcs_world.geometry import Pose

from checks import check, finish
from fake_sim import hit, load_drone_script

drone_script, sim = load_drone_script()
state = drone_script["self"]

published = []
original_publish = drone_script["Publisher"].publish


def record_publish(publisher, message):
    published.append(publisher.topic.decode())
    return original_publish(publisher, message)


drone_script["Publisher"].publish = record_publish


def count(suffix):
    return sum(1 for topic in published if topic.endswith(suffix))


def step(seconds):
    for _ in range(round(seconds / 0.05)):
        sim.t += 0.05
        drone_script["sysCall_actuation"]()


# ------------------------------------------------------------------
# Initialization
# ------------------------------------------------------------------

start = time.monotonic()
drone_script["sysCall_init"]()
check("sysCall_init does not block", time.monotonic() - start < 1.0)
check("drone ID taken from model alias", state.drone.id == "drone_7", state.drone.id)
check("own body shapes and target are ignored by own sensors",
      {1, 2, 5}.issubset(state.own_handles))
check("only the explicitly handled sensor is marked explicit", state.explicit_sensors == {14})

# ------------------------------------------------------------------
# Status rate while stored
# ------------------------------------------------------------------

published.clear()
step(5.0)
check("stored drone publishes status at ~1 Hz", 4 <= count(".status") <= 6, count(".status"))

# ------------------------------------------------------------------
# Detection pipeline
# ------------------------------------------------------------------

drone_script["on_activate"](RobotActivationMessage(id="drone_7"))
state.obstacle_memory.clear()

sim.handled.clear()
sim.hits = {11: hit(5, 0.1), 12: hit(20, 0.3), 13: hit(21, 0.3), 14: hit(23, 0.6)}
drone_script["detect_objects"]()
check("own body, ground and road hits are ignored; road obstacle kept",
      len(state.obstacles) == 1, len(state.obstacles))
check("explicitly handled sensor computed, auto-handled ones only read", sim.handled == [14])

sim.t += 0.1
sim.hits = {11: hit(22, 0.4), 12: hit(24, 0.9)}
drone_script["detect_objects"]()
check("only buildings within DETECTION_RANGE count as POI detections",
      state.detected_buildings == {"building_3"}, state.detected_buildings)
check("surface normal is kept with each obstacle point",
      all(o.normal is not None for o in state.obstacles))

before = len(state.obstacles)
sim.t += 0.1
drone_script["detect_objects"]()
check("the same points seen again are merged, not duplicated",
      len(state.obstacles) == before, f"{before} -> {len(state.obstacles)}")

sim.hits = {}
sim.t += 0.45
drone_script["detect_objects"]()
check("points older than OBSTACLE_MEMORY are forgotten", len(state.obstacles) == 2, len(state.obstacles))
sim.t += 0.2
drone_script["detect_objects"]()
check("all points forgotten once out of view long enough", len(state.obstacles) == 0, len(state.obstacles))

# Downward sensor: ground obstacle detections
sim.t += 0.1
sim.hits = {15: hit(23, 0.4)}
drone_script["detect_objects"]()
check("a ground obstacle below is recorded as an obstacle detection",
      state.detected_obstacles == {"obstacle_1"}, state.detected_obstacles)
check("below_distance is still set for a ground obstacle",
      state.drone.below_distance == 0.4, state.drone.below_distance)
check("downward hits are not added to the obstacle points", len(state.obstacles) == 0, len(state.obstacles))

for handle, what in ((22, "a roof"), (5, "the drone's own body")):
    sim.t += 0.1
    sim.hits = {15: hit(handle, 0.4)}
    drone_script["detect_objects"]()
    check(f"{what} below is not an obstacle detection",
          state.detected_obstacles == set(), state.detected_obstacles)

sim.t += 0.1
sim.hits = {15: hit(22, 0.6)}
drone_script["detect_objects"]()
check("a roof below counts as a POI detection (no DETECTION_RANGE limit)",
      state.detected_buildings == {"building_3"}, state.detected_buildings)

sim.hits = {}

# ------------------------------------------------------------------
# Active flight: task reply, status rate, POI reporting
# ------------------------------------------------------------------

start = time.monotonic()
drone_script["on_exploration_request"](
    ExplorationTaskMessage(task_id="t", targets=[Pose.from_coordinates(11, 21, 1, 0)])
)
check("exploration reply does not block", time.monotonic() - start < 1.0)

published.clear()
for _ in range(100):
    sim.t += 0.05
    state.detected_buildings = {"building_1"}  # continuously detected
    drone_script["sysCall_actuation"]()

check("active drone publishes status at ~5 Hz", 18 <= count(".status") <= 26, count(".status"))
check("a continuously detected building is reported once", count(".poi") == 1, count(".poi"))

published.clear()
for _ in range(20):
    sim.t += 0.05
    state.detected_obstacles = {"obstacle_1"}  # continuously detected
    drone_script["sysCall_actuation"]()

check("a continuously detected ground obstacle is reported once",
      count(".obstacle") == 1, count(".obstacle"))

# ------------------------------------------------------------------
# Cleanup
# ------------------------------------------------------------------

drone_script["sysCall_cleanup"]()
check("sockets are closed on cleanup",
      all(p.socket is None for p in
          (state.status_pub, state.poi_detection_pub, state.obstacle_detection_pub)))
check("target is re-attached to the drone when the drone still exists", sim.parent.get(2) == 1)

sim.handles = {2}
drone_script["sysCall_cleanup"]()
check("target is removed when the drone is already gone", 2 not in sim.handles)

finish()
