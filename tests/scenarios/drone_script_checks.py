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
  body) as obstacle detections, reported once per sighting with a
  measured position, and roofs as POI detections;
- the upward sensor (prox_up) sets above_distance for another drone,
  ignoring the drone's own body and the road; without prox_up in the model
  it stays None;
- a monitoring release is handled without blocking: COMPLETED goes out on
  monitor.response once, and the drone flies home;
- a formation sweep request is answered without blocking; the formation
  state goes out at ~5 Hz on formation.state.<id>; peer states are passed to
  the drone and its own are ignored; deactivating publishes LEFT once;
- deactivating resets the drone's pose to its home and drops a pending
  return.completed;
- cleanup closes sockets and re-attaches (or removes) the detached target.

Sockets connect to the broker endpoints but no broker is needed.
"""

import math
import time

from dcs_world.communication.messages import (
    ExplorationTaskMessage,
    FormationMemberState,
    FormationStateMessage,
    FormationSweepTaskMessage,
    MonitoringReleaseMessage,
    MonitoringTaskMessage,
    RobotActivationMessage,
    RobotDeactivationMessage,
)
from dcs_world.geometry import Pose

from checks import check, finish
from fake_sim import hit, load_drone_script

drone_script, sim = load_drone_script()
state = drone_script["self"]

published = []
messages = []  # (topic, message)
original_publish = drone_script["Publisher"].publish


def record_publish(publisher, message):
    published.append(publisher.topic.decode())
    messages.append((publisher.topic.decode(), message))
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

# Upward sensor: another drone above
sim.t += 0.1
sim.hits = {16: hit(25, 0.3)}
drone_script["detect_objects"]()
check("another drone above sets above_distance",
      state.drone.above_distance == 0.3, state.drone.above_distance)
check("upward hits are not added to the obstacle points", len(state.obstacles) == 0)

for handle, what in ((5, "the drone's own body"), (21, "the road")):
    sim.t += 0.1
    sim.hits = {16: hit(handle, 0.3)}
    drone_script["detect_objects"]()
    check(f"{what} above is ignored", state.drone.above_distance is None,
          state.drone.above_distance)

sim.t += 0.1
sim.hits = {16: hit(25, 0.3)}
saved, state.prox_up = state.prox_up, -1     # model without prox_up
drone_script["detect_objects"]()
check("without prox_up in the model, above_distance stays None",
      state.drone.above_distance is None)
state.prox_up = saved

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

check("a ground obstacle in view is reported once",
      count(".obstacle") == 1, count(".obstacle"))
reports = lambda: [m for topic, m in messages if topic.endswith(".obstacle")]
report = reports()[-1]
true = sim.getObjectPosition(23, -1)
check("the report has a measured position and a drone's variance",
      math.isclose(report.variance, 0.15 ** 2)
      and 0 < math.dist((report.position.x, report.position.y), true[:2]) < 1.0, report)

# Only the clock moves while it is out of view, so the drone doesn't finish
# its task meanwhile.
sim.t += 1.0
step(0.1)
check("out of view briefly: still the same sighting", count(".obstacle") == 1, count(".obstacle"))
sim.t += 3.5
step(0.1)
check("seen again later: reported again, measured anew",
      count(".obstacle") == 2 and reports()[-1].position != report.position, count(".obstacle"))
state.detected_obstacles = set()

# ------------------------------------------------------------------
# Formation sweep
# ------------------------------------------------------------------

state.drone.cancel_exploration_task()

start = time.monotonic()
drone_script["on_formation_request"](FormationSweepTaskMessage(
    task_id="f", members=["drone_7", "drone_8"], area=[0.0, 4.0, 0.0, 4.0], altitude=1.0,
))
check("formation request reply does not block", time.monotonic() - start < 1.0)
check("formation sweep accepted",
      state.drone.formation is not None
      and any(t.endswith(".explore.response") and m.status.name == "ACCEPTED"
              for t, m in messages[-1:]))

published.clear()
step(5.0)
check("formation state published at ~5 Hz on formation.state.drone_7",
      18 <= published.count("formation.state.drone_7") <= 26,
      published.count("formation.state.drone_7"))

peer = FormationStateMessage("f", "drone_8", 0, 0, 0.0, FormationMemberState.ACTIVE,
                             ["drone_7", "drone_8"])
drone_script["on_formation_state"](peer)
check("a peer's state reaches the drone", "drone_8" in state.drone.formation.peers)

own = FormationStateMessage("f", "drone_7", 3, 3, 0.0, FormationMemberState.LEFT,
                            ["drone_7"])
drone_script["on_formation_state"](own)
check("the drone's own state messages are ignored",
      state.drone.formation is not None
      and state.drone.formation.state == FormationMemberState.ACTIVE)

messages.clear()
state.drone.return_completed = True   # a return not yet reported
drone_script["on_deactivate"](RobotDeactivationMessage(id="drone_7"))
home = state.drone.base_location
check("deactivating puts the drone's pose back at its home",
      (state.drone.pose.x, state.drone.pose.y, state.drone.pose.z)
      == (home.x, home.y, home.z))
check("deactivating drops a return not yet reported",
      not state.drone.return_completed)
step(1.0)
check("a deactivated drone publishes no return.completed",
      not any(t.endswith(".return.completed") for t, _ in messages))
left = [m for t, m in messages if t == "formation.state.drone_7"]
check("deactivating publishes LEFT once",
      len(left) == 1 and left[0].state == FormationMemberState.LEFT, left)
check("deactivating reports the sweep as FAILED",
      any(t.endswith(".explore.response") and m.status.name == "FAILED" for t, m in messages))

# ------------------------------------------------------------------
# Monitoring release
# ------------------------------------------------------------------

drone_script["on_activate"](RobotActivationMessage(id="drone_7"))
drone_script["on_monitoring_request"](
    MonitoringTaskMessage("m", Pose.from_coordinates(12, 22, 1.0, 0)))
check("monitoring accepted",
      state.drone.task_status.name == "MONITORING")

messages.clear()
start = time.monotonic()
drone_script["on_monitoring_release"](MonitoringReleaseMessage("m", "drone_7"))
check("release does not block", time.monotonic() - start < 1.0)
released = [m for t, m in messages if t == "drone_7.monitor.response"]
check("release publishes COMPLETED on monitor.response",
      len(released) == 1 and released[0].status.name == "COMPLETED", released)
check("released drone flies home", state.drone.status.name == "RETURNING")

drone_script["on_monitoring_release"](MonitoringReleaseMessage("m", "drone_7"))
step(0.5)
check("a second release publishes nothing more",
      len([m for t, m in messages if t == "drone_7.monitor.response"]) == 1)

# ------------------------------------------------------------------
# Cleanup
# ------------------------------------------------------------------

drone_script["sysCall_cleanup"]()
check("sockets are closed on cleanup",
      all(p.socket is None for p in
          (state.status_pub, state.poi_detection_pub, state.obstacle_detection_pub,
           state.formation_state_pub, state.formation_request_sub,
           state.formation_state_sub)))
check("target is re-attached to the drone when the drone still exists", sim.parent.get(2) == 1)

sim.handles = {2}
drone_script["sysCall_cleanup"]()
check("target is removed when the drone is already gone", 2 not in sim.handles)

finish()
