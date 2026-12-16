"""Persistent monitoring missions: drones, deployment queue and manager.

Run:  uv run python tests/scenarios/monitoring_checks.py
Exits with status 1 if any check fails.

Steps real Drones on Mission Control's map (config/map_config.yaml) in the
kinematic harness, with Mission Control's model, its DeploymentQueue and its
MonitoringManager. Deployment, task and release messages are passed directly
(the base and the broker are faked); Mission Control sees the drones through
their status, at 5 Hz. Drones see each other with the side, upward and
downward sensors (sim_harness.sense / sense_vertical).

Checks:
- drones are deployed one at a time with the pad clear, fly to their
  stations above the roofs, descend to the station altitude (roof height, above
  an intersection) and hold there, using charge at the hover rate;
- relief: a replacement arrives before the occupant has to leave on low
  battery, waits above, the occupant is released, leaves and gets home; the
  replacement comes down only once it has been clear for descend_clear_time;
  the station is uncovered only briefly; drones keep apart. Also two reliefs
  at the same time;
- no drone available: one notice, the occupant stays until its battery
  forces it home, then a notice once the station is covered again;
- resize 2 -> 3 -> 2 -> 0, end with a drone still queued, end right after
  a resize (new stations not sent yet), two missions at once;
- vertical guards: a climb under a hovering drone pauses; a descent over one
  stops and resumes once it has moved; a hop onto a monitored intersection
  stays above the monitor; a drone stuck right under a monitor moves aside,
  climbs there and finishes, also out of a dead end; mutual waits are broken
  (a monitor waiting above a station that stays blocked moves aside); the
  queue does not deploy while a drone is at the pad.
"""

import math

from dcs_world.communication.messages import (
    ExplorationTaskMessage,
    MonitoringTaskMessage,
    RobotStatusMessage,
)
from dcs_world.geometry import Pose
from dcs_world.robot.drone import Drone
from dcs_world.robot.utils.deployment_state import DeploymentState
from dcs_world.robot.utils.robot_status import RobotStatus
from dcs_world.robot.utils.task_status import TaskStatus
from dcs_world.system import MissionControl
from dcs_world.system.deployment_queue import DeploymentQueue
from dcs_world.system.model.robot_model import RobotModel
from dcs_world.system.monitoring import MonitoringManager

from checks import check, finish
from sim_harness import (
    DETECTION_PERIOD,
    DOWN_REACH,
    DRONE_HALF_HEIGHT,
    MERGE_DISTANCE,
    OBSTACLE_MEMORY,
    ROOF_HEIGHT,
    SIDE_BAND,
    UP_REACH,
    box,
    inside_building,
    map_boxes,
    sense,
    sense_vertical,
    silence_drone_logs,
)

HOME = (-1.0, 0.0, 0.2)     # deployment point, west of (0, 0)
AREA = (0.0, 8.0, 0.0, 8.0)
DT = 0.05
MC_PERIOD = 0.2             # Mission Control runs at 5 Hz
MIN_SEPARATION = 0.3        # m between any two drones (3D)

nav = Drone(id="probe").navigation_controller.config
CRUISE, STATION, TRAVEL = nav.cruise_altitude, nav.station_altitude, nav.escape_altitude


def model(drone):
    return RobotModel.from_status_message(RobotStatusMessage.from_robot(drone))


class World:
    """Drones, Mission Control's model, queue and manager, stepped together."""

    def __init__(self, n_drones, socs=None):
        self.mc = MissionControl()
        self.boxes = map_boxes(self.mc.map)
        self.home = Pose.from_coordinates(*HOME, 0.0)
        socs = socs or [100.0] * n_drones

        self.drones = {
            f"drone_{i + 1}": Drone(
                id=f"drone_{i + 1}", init_pose=self.home,
                base_location=self.home, init_soc=socs[i],
            )
            for i in range(n_drones)
        }

        self.notices: list[str] = []
        self.responses: list = []
        self.deploy_times: dict[str, list[float]] = {}
        self.queue = DeploymentQueue(
            self.mc, self.mc.formation_config,
            deploy=self._deploy, send=self._send, store=self._store,
            notify=self.notices.append,
        )
        self.manager = MonitoringManager(
            self.mc, self.queue, release=self._release,
            notify=self.notices.append,
        )

        self.t = 0.0
        self.next_detection = 0.0
        self.next_mc = 0.0
        self.memory = {drone_id: [] for drone_id in self.drones}
        self.static_blockers: list[tuple[float, float, float]] = []
        self.min_separation = float("inf")
        self.hit = False
        self.max_z = {drone_id: 0.0 for drone_id in self.drones}
        self.stored_count = {drone_id: 0 for drone_id in self.drones}
        self._sync()

    # --- fake base and broker ---

    def _deploy(self, drone_id):
        drone = self.drones[drone_id]
        drone.reset_pose(drone.base_location)
        drone.activate()
        self.deploy_times.setdefault(drone_id, []).append(self.t)

    def _send(self, drone_id, message):
        response = self.drones[drone_id].assign_monitoring(message)
        self._respond(response)

    def _store(self, drone_id):
        drone = self.drones[drone_id]
        drone.stop_for_storage()
        drone.deployment_state = DeploymentState.STORED
        drone.reset_pose(drone.base_location)
        drone.return_completed = False
        self.stored_count[drone_id] += 1

    def _release(self, drone_id, message):
        self.drones[drone_id].release_monitoring(message.task_id)

    def _respond(self, response):
        self.responses.append((self.t, response))
        self.manager.on_response(response)

    def _sync(self):
        for drone_id, drone in self.drones.items():
            if drone_id in self.mc.drones:
                self.mc.update_robot(drone_id, model(drone))
            else:
                self.mc.add_drone(model(drone))

    # --- stepping ---

    def flying(self):
        return [
            drone_id for drone_id, drone in self.drones.items()
            if drone.deployment_state == DeploymentState.DEPLOYED
        ]

    def positions(self, exclude=None):
        return [
            (d.pose.x, d.pose.y, d.pose.z)
            for drone_id, d in self.drones.items()
            if drone_id != exclude and drone_id in self.flying()
        ] + list(self.static_blockers)

    def step(self):
        flying = self.flying()

        if self.t >= self.next_detection:
            for drone_id in flying:
                drone = self.drones[drone_id]
                blockers = self.positions(exclude=drone_id)
                kept = [(ts, o) for ts, o in self.memory[drone_id]
                        if self.t - ts <= OBSTACLE_MEMORY]
                for o in sense(drone, self.boxes, blockers):
                    kept = [(ts, m) for ts, m in kept
                            if (m.position - o.position).magnitude > MERGE_DISTANCE
                            ] + [(self.t, o)]
                self.memory[drone_id] = kept
                drone.above_distance, drone.below_distance = sense_vertical(
                    drone, blockers)
            self.next_detection += DETECTION_PERIOD

        for drone_id, drone in self.drones.items():
            if drone_id in flying:
                drone.run(DT, [o for _, o in self.memory[drone_id]])
                self.hit |= inside_building(drone.pose, self.boxes)
                self.max_z[drone_id] = max(self.max_z[drone_id], drone.pose.z)

                while (r := drone.consume_monitoring_response()) is not None:
                    self._respond(r)

                # Mission Control stores a drone back from its return.
                if drone.return_completed:
                    self._store(drone_id)
            else:
                drone.run_stored(DT)

        points = self.positions()
        for i, a in enumerate(points):
            for b in points[i + 1:]:
                self.min_separation = min(self.min_separation, math.dist(a, b))

        if self.t >= self.next_mc:
            self._sync()
            self.queue.tick(self.t)
            self.manager.tick(self.t)
            self.next_mc += MC_PERIOD

        self.t += DT

    def run(self, seconds, until=None):
        end = self.t + seconds
        while self.t < end:
            self.step()
            if until is not None and until():
                return True
        return until is None

    # --- helpers ---

    def on_station(self, mission):
        """Station index -> drone holding it (on station)."""
        out = {}
        for k, station in enumerate(mission.stations):
            for drone_id, drone in self.drones.items():
                p = drone.pose
                if (drone.deployment_state == DeploymentState.DEPLOYED
                        and math.hypot(p.x - station.point.x, p.y - station.point.y) < 0.2
                        and abs(p.z - station.point.z) < 0.15):
                    out[k] = drone_id
        return out

    def all_covered(self, mission):
        return len(self.on_station(mission)) == mission.n

    def all_home(self):
        return all(
            d.deployment_state == DeploymentState.STORED for d in self.drones.values()
        )


silence_drone_logs()

# ======================================================================
# Two stations: deployment, transit above the roofs, holding, hover drain
# ======================================================================

world = World(3)
mission = world.manager.create(AREA, 2)
covered = world.run(900, until=lambda: world.all_covered(mission))
holders = world.on_station(mission)

check("2 stations: both covered", covered, f"t={world.t:.0f}s {holders}")
check("2 stations: stations at the station altitude",
      all(abs(s.point.z - world.mc.station_altitude) < 1e-9 for s in mission.stations))
check("layers: sweep < roofs <= stations < travel",
      CRUISE < ROOF_HEIGHT <= STATION < TRAVEL, (CRUISE, ROOF_HEIGHT, STATION, TRAVEL))
check("layers: a waiting replacement counts as above the station, is out of "
      "the side sensors' band and sees the monitor with prox_below",
      max(MonitoringManager.HANDOVER_HEIGHT, SIDE_BAND) + nav.altitude_tolerance
      < TRAVEL - STATION < DOWN_REACH, f"{TRAVEL - STATION:.2f} m")
first, second = sorted(world.deploy_times, key=lambda d: world.deploy_times[d][0])[:2]
gap = world.deploy_times[second][0] - world.deploy_times[first][0]
check("2 stations: deployed one after the other (>= 5 s apart)", gap >= 5.0, f"{gap:.1f} s")
check("2 stations: crossed above the roofs",
      all(world.max_z[d] >= TRAVEL - 0.15 for d in holders.values()),
      {d: round(world.max_z[d], 2) for d in holders.values()})
check("2 stations: no building hit", not world.hit)
check("2 stations: drones keep apart", world.min_separation >= MIN_SEPARATION,
      f"{world.min_separation:.2f} m")
check("2 stations: the third drone stays stored",
      world.drones["drone_3"].deployment_state == DeploymentState.STORED)

holder = world.drones[holders[0]]
soc_before = holder.soc
world.run(60)
drain = soc_before - holder.soc
rate = holder.config.charge_use_rate_per_second_idling
check("hover drain: charge drops at the hover rate on station",
      abs(drain - 60 * rate) < 0.2, f"{drain:.2f}% in 60 s (expected {60 * rate:.1f}%)")
check("hover drain: still holding (not completed)",
      holder.task_status == TaskStatus.MONITORING and holder.on_station)

# ======================================================================
# Relief: the occupant runs low, a replacement takes over
# ======================================================================

world = World(2)
mission = world.manager.create(AREA, 1)
world.run(900, until=lambda: world.all_covered(mission))
occupant_id = world.on_station(mission)[0]
occupant = world.drones[occupant_id]
relief_id = next(d for d in world.drones if d != occupant_id)
occupant.soc = 34.0

uncovered, longest, last_covered = 0.0, 0.0, world.t
handed_over = False
pair_gap = float("inf")     # closest the two drones get during the handover
last_below = None           # last time the relief saw something below
came_down = None            # when the relief started its descent after that


def track():
    global longest, last_covered, handed_over, pair_gap, last_below, came_down
    new, old = world.drones[relief_id], occupant
    p, q = new.pose, old.pose
    if new.deployment_state == old.deployment_state == DeploymentState.DEPLOYED:
        pair_gap = min(pair_gap, math.dist((p.x, p.y, p.z), (q.x, q.y, q.z)))
    if came_down is None and new._route_phase == "descend":
        if new.below_distance is not None:
            last_below = world.t
        elif last_below is not None and p.z < TRAVEL - nav.altitude_tolerance - 0.1:
            came_down = world.t
    holders = world.on_station(mission)
    if holders:
        last_covered = world.t
        if holders.get(0) == relief_id:
            handed_over = True
    longest = max(longest, world.t - last_covered)
    return handed_over and world.drones[occupant_id].deployment_state == DeploymentState.STORED


world.run(900, until=track)
occupant_responses = [r.status.name for _, r in world.responses if r.id == occupant_id]

check("relief: the replacement holds the station", handed_over,
      f"t={world.t:.0f}s")
check("relief: the occupant was released (COMPLETED, not FAILED)",
      occupant_responses[-1:] == ["COMPLETED"], occupant_responses)
check("relief: the occupant got home and was stored",
      world.drones[occupant_id].deployment_state == DeploymentState.STORED)
check("relief: station uncovered only during the handover (< 30 s)",
      longest < 30.0, f"{longest:.1f} s")
check("relief: drones keep apart", world.min_separation >= MIN_SEPARATION,
      f"{world.min_separation:.2f} m")
check("relief: the replacement waited above and came down only after "
      "descend_clear_time", last_below is not None and came_down is not None
      and came_down - last_below >= occupant.monitoring_config.descend_clear_time - 2 * DT,
      f"{(came_down or 0) - (last_below or 0):.1f} s")
check("relief: old and new drone never closer than 0.45 m", pair_gap >= 0.45,
      f"{pair_gap:.2f} m")
check("relief: no notices", not world.notices, world.notices)

# ======================================================================
# Two reliefs at the same time
# ======================================================================

world = World(4)
mission = world.manager.create(AREA, 2)
world.run(900, until=lambda: world.all_covered(mission))
old = set(world.on_station(mission).values())
for d in old:
    world.drones[d].soc = 34.0
ok = world.run(900, until=lambda: world.all_covered(mission)
               and not old & set(world.on_station(mission).values())
               and all(world.drones[d].deployment_state == DeploymentState.STORED
                       for d in old))
check("two reliefs: both stations taken over, both old drones home", ok,
      f"t={world.t:.0f}s {world.on_station(mission)}")
check("two reliefs: both released, not forced home by their battery",
      not any(r.status.name == "FAILED" for _, r in world.responses),
      [(r.id, r.status.name) for _, r in world.responses])
check("two reliefs: drones keep apart, no building hit",
      world.min_separation >= MIN_SEPARATION and not world.hit,
      f"{world.min_separation:.2f} m")

# ======================================================================
# No drone available
# ======================================================================

world = World(1)
mission = world.manager.create(AREA, 1)
world.run(900, until=lambda: world.all_covered(mission))
drone = world.drones["drone_1"]
drone.soc = 30.0
went_home = world.run(1200, until=lambda: drone.deployment_state == DeploymentState.STORED)
short_notices = [n for n in world.notices if "no drone available" in n]

check("no drone: one notice", len(short_notices) == 1, world.notices)
check("no drone: the occupant held until its battery sent it home",
      went_home and any(r.status.name == "FAILED" for _, r in world.responses),
      [r.status.name for _, r in world.responses])
covered_again = world.run(1200, until=lambda: world.all_covered(mission))
check("no drone: covered again once the drone has recharged", covered_again,
      f"t={world.t:.0f}s")
check("no drone: a notice when it is covered again",
      any("sent to" in n for n in world.notices), world.notices)
# It went out again as soon as its charge allowed, so it may run short
# again later: a new notice, but never two without a recovery between them.
kinds = ["short" if "no drone available" in n else "sent" for n in world.notices]
check("no drone: no repeated shortage notice",
      all(a != b for a, b in zip(kinds, kinds[1:])), kinds)

# ======================================================================
# Resize 2 -> 3 -> 2 -> 0
# ======================================================================

world = World(4)
mission = world.manager.create(AREA, 2)
world.run(900, until=lambda: world.all_covered(mission))

world.manager.resize(mission.mission_id, 3)
points3 = {(s.point.x, s.point.y) for s in mission.stations}
expected3 = {(p.x, p.y) for p in world.mc.monitoring_points(AREA, 3)}
check("resize 2->3: stations recomputed for the area", points3 == expected3,
      sorted(points3))
ok3 = world.run(1200, until=lambda: world.all_covered(mission))
check("resize 2->3: all 3 covered", ok3, world.on_station(mission))
check("resize 2->3: only one more drone used",
      len(world.flying()) == 3, world.flying())

charges = {d: world.drones[d].soc for d in world.on_station(mission).values()}
lowest = min(charges, key=charges.get)
world.drones[lowest].soc -= 5.0   # make the choice unambiguous
world.manager.resize(mission.mission_id, 2)
ok2 = world.run(1200, until=lambda: world.all_covered(mission)
                and world.drones[lowest].deployment_state == DeploymentState.STORED)
check("resize 3->2: the lowest-charged drone went home", ok2
      and lowest not in world.on_station(mission).values(), lowest)
check("resize 3->2: both covered", world.all_covered(mission))

world.manager.resize(mission.mission_id, 0)
check("resize ->0: the task is ended", mission.mission_id not in world.manager.missions)
home = world.run(1200, until=world.all_home)
check("resize ->0: every drone home and stored", home)
check("resize: no building hit, drones keep apart",
      not world.hit and world.min_separation >= MIN_SEPARATION,
      f"{world.min_separation:.2f} m")

# ======================================================================
# End while a drone is still queued; two missions at once
# ======================================================================

world = World(3)
mission = world.manager.create(AREA, 2)
world.run(1.0)
check("end: a drone is still queued", len(world.queue.queued()) >= 1,
      world.queue.queued())
world.manager.end(mission.mission_id)
check("end: queue emptied of the mission's drones",
      not any(not e.cancelled for e in world.queue.entries))
home = world.run(600, until=world.all_home)
check("end: every drone home and stored", home)

# End right after a resize, before the queue has sent the new stations:
# the drones still hold the old ones and must be released all the same.
world = World(3)
mission = world.manager.create(AREA, 2)
world.run(900, until=lambda: world.all_covered(mission))
world.manager.resize(mission.mission_id, 3)
world.manager.end(mission.mission_id)
home = world.run(900, until=world.all_home)
check("end right after a resize: every drone home and stored", home,
      {d: (dr.task_status.name, dr.status.name) for d, dr in world.drones.items()})

world = World(4)
a = world.manager.create((0.0, 8.0, 0.0, 8.0), 2)
b = world.manager.create((0.0, 8.0, 10.0, 18.0), 2)
check("two missions: no drone in both", not set(a.drones()) & set(b.drones()),
      (a.drones(), b.drones()))
both = world.run(1500, until=lambda: world.all_covered(a) and world.all_covered(b))
check("two missions: both covered", both, f"t={world.t:.0f}s")
check("two missions: drones keep apart", world.min_separation >= MIN_SEPARATION,
      f"{world.min_separation:.2f} m")

# ======================================================================
# Vertical guards (single drones, blockers placed by hand)
# ======================================================================


def step_drone(drone, blockers, seconds, until=None, boxes=()):
    """Step one drone with blockers; returns min distance to any blocker."""
    t, closest = 0.0, float("inf")
    while t < seconds:
        current = blockers() if callable(blockers) else blockers
        drone.above_distance, drone.below_distance = sense_vertical(drone, current)
        drone.run(DT, sense(drone, boxes, current))
        for b in current:
            closest = min(closest, math.dist((drone.pose.x, drone.pose.y, drone.pose.z), b))
        t += DT
        if until is not None and until():
            break
    return closest, t


def deployed_drone(x, y, z, task_target=None):
    pose = Pose.from_coordinates(x, y, z, 0.0)
    drone = Drone(id="guard", init_pose=pose)
    # Drone() puts the base at the starting altitude; the pad is lower.
    drone.base_location = Pose.from_coordinates(*HOME, 0.0)
    drone.deployment_state = DeploymentState.DEPLOYED
    if task_target is not None:
        drone.assign_exploration(ExplorationTaskMessage(
            "t", [Pose.from_coordinates(*task_target, 0.0)]))
    return drone


# Up guard: a hop's climb under a hovering drone pauses, then continues.
drone = deployed_drone(4.0, 4.0, CRUISE, task_target=(6.0, 4.0, CRUISE))
drone.run(DT, [])
drone._escape_phase, drone._escape_xy, drone._hop_xy = "climb", (4.0, 4.0), None
above = [(4.0, 4.0, STATION)]
closest, _ = step_drone(drone, above, 5.0)
check("up guard: the climb pauses under a hovering drone",
      drone.pose.z < STATION - UP_REACH and drone._escape_phase == "climb",
      f"z={drone.pose.z:.2f}")
step_drone(drone, [], 10.0, until=lambda: drone._escape_phase == "transit")
check("up guard: the climb continues once it has gone",
      drone._escape_phase == "transit", drone._escape_phase)

# Climb breaker: a monitor stays above -> the drone moves aside along the
# street after climb_wait_timeout, climbs there and finishes.
drone = deployed_drone(4.0, 4.0, CRUISE, task_target=(6.0, 4.0, CRUISE))
drone.run(DT, [])
drone._escape_phase, drone._escape_xy, drone._hop_xy = "climb", (4.0, 4.0), None
step_drone(drone, above, nav.climb_wait_timeout + 3.0)
check("under a monitor: the drone moves aside after climb_wait_timeout",
      drone._escape_phase == "aside", drone._escape_phase)
closest, t = step_drone(drone, above, 300.0,
                        until=lambda: drone.task_status == TaskStatus.COMPLETED,
                        boxes=map_boxes(MissionControl().map))
check("under a monitor: it finishes its task, clear of the monitor",
      drone.task_status == TaskStatus.COMPLETED and closest >= MIN_SEPARATION,
      f"t={t:.0f}s closest={closest:.2f} m")

# The same in a dead end (walls on three sides), nothing forced: it gets
# stuck by itself, right under the monitor, and only a hop gets it out.
walls = [box(5.0, 4.0, 0.2, 2.2), box(4.0, 5.0, 2.2, 0.2), box(4.0, 3.0, 2.2, 0.2)]
stuck_under = (4.19, 3.82)   # where it gets stuck without the monitor
drone = deployed_drone(4.4, 4.0, CRUISE, task_target=(8.0, 4.0, CRUISE))
phases = set()


def dead_end_done():
    phases.add(drone._escape_phase)
    return drone.task_status == TaskStatus.COMPLETED


closest, t = step_drone(drone, lambda: [(*stuck_under, STATION)], 600.0,
                        until=dead_end_done, boxes=walls)
check("dead end under a monitor: blocked, moved aside and got out",
      drone.task_status == TaskStatus.COMPLETED and "aside" in phases,
      f"t={t:.0f}s phases={sorted(map(str, phases))}")
check("dead end under a monitor: clear of the monitor",
      closest >= MIN_SEPARATION, f"{closest:.2f} m")

# Down guard: descending to the pad with a drone hovering over it.
drone = deployed_drone(HOME[0], HOME[1], CRUISE)
drone.status = RobotStatus.RETURNING
hover = [(HOME[0], HOME[1], 0.6)]
closest, _ = step_drone(drone, lambda: hover, 10.0)
check("down guard: stops descending above a hovering drone",
      drone.pose.z > 0.6 + 0.4 and closest >= MIN_SEPARATION,
      f"z={drone.pose.z:.2f} closest={closest:.2f}")
hover.clear()
step_drone(drone, lambda: hover, 30.0, until=lambda: drone.return_completed)
check("down guard: lands once it has moved", drone.return_completed,
      f"z={drone.pose.z:.2f}")

# A hop onto a monitored intersection stays above the monitor.
drone = deployed_drone(2.0, 4.0, CRUISE, task_target=(6.0, 4.0, CRUISE))
drone.run(DT, [])
drone._escape_phase, drone._escape_xy, drone._hop_xy = "climb", (2.0, 4.0), (4.0, 4.0)
monitor = [(4.0, 4.0, STATION)]
closest, _ = step_drone(
    drone, monitor, 300.0,
    until=lambda: drone.task_status == TaskStatus.COMPLETED,
    boxes=map_boxes(MissionControl().map),
)
check("hop onto a monitored intersection: never near the monitor",
      closest >= MIN_SEPARATION + 0.1, f"{closest:.2f} m")
check("hop onto a monitored intersection: the task completes",
      drone.task_status == TaskStatus.COMPLETED, drone.task_status.name)

# A hop climbing while a monitor comes down onto the station right above.
boxes = map_boxes(MissionControl().map)
sweeper = deployed_drone(4.0, 4.0, CRUISE, task_target=(6.0, 4.0, CRUISE))
monitor = Drone(id="monitor", init_pose=Pose.from_coordinates(4.0, 4.0, TRAVEL, 0.0),
                base_location=Pose.from_coordinates(*HOME, 0.0))
monitor.deployment_state = DeploymentState.DEPLOYED
monitor.assign_monitoring(MonitoringTaskMessage("m", Pose.from_coordinates(4.0, 4.0, STATION, 0.0)))
sweeper.run(DT, [])
sweeper._escape_phase, sweeper._escape_xy, sweeper._hop_xy = "climb", (4.0, 4.0), None
t, closest = 0.0, float("inf")
while t < 200.0 and not (sweeper.task_status == TaskStatus.COMPLETED and monitor.on_station):
    for me, other in ((sweeper, monitor), (monitor, sweeper)):
        blocker = [(other.pose.x, other.pose.y, other.pose.z)]
        me.above_distance, me.below_distance = sense_vertical(me, blocker)
        me.run(DT, sense(me, boxes, blocker))
    closest = min(closest, math.dist(
        (sweeper.pose.x, sweeper.pose.y, sweeper.pose.z),
        (monitor.pose.x, monitor.pose.y, monitor.pose.z)))
    t += DT
check("hop under an arriving monitor: both finish",
      sweeper.task_status == TaskStatus.COMPLETED and monitor.on_station,
      f"t={t:.0f}s sweeper={sweeper.task_status.name} monitor on station={monitor.on_station}")
check("hop under an arriving monitor: kept apart",
      closest >= MIN_SEPARATION, f"{closest:.2f} m")

# Mutual wait: a station that stays occupied -> the monitor moves aside.
monitor = Drone(id="monitor", init_pose=Pose.from_coordinates(4.0, 4.0, TRAVEL, 0.0),
                base_location=Pose.from_coordinates(*HOME, 0.0))
monitor.deployment_state = DeploymentState.DEPLOYED
monitor.assign_monitoring(MonitoringTaskMessage("m", Pose.from_coordinates(4.0, 4.0, STATION, 0.0)))
squatter = [(4.0, 4.0, STATION)]
config = monitor.monitoring_config
soc_before = monitor.soc
aside = {"moved": False}


def moved_aside():
    if monitor.pose.z > STATION + 0.3 and abs(monitor.pose.x - 4.0) >= config.leave_offset - 0.15:
        aside["moved"] = True
    return False


closest, _ = step_drone(monitor, squatter, config.station_wait_timeout + 25.0,
                        until=moved_aside, boxes=boxes)
check("blocked station: the monitor moves aside after station_wait_timeout",
      aside["moved"])
check("blocked station: never descends onto it", closest >= MIN_SEPARATION,
      f"{closest:.2f} m")
check("blocked station: hover drain while waiting above",
      soc_before - monitor.soc > 0.5 * config.station_wait_timeout
      * monitor.config.charge_use_rate_per_second_idling,
      f"{soc_before - monitor.soc:.2f}%")

# Deployment queue: no deployment while a drone is on the pad.
world = World(2)
landing = world.drones["drone_1"]
landing.deployment_state = DeploymentState.DEPLOYED
landing.status = RobotStatus.RETURNING
landing.reset_pose(Pose.from_coordinates(HOME[0], HOME[1], 0.8, 0.0))
world._sync()
world.queue.add("drone_2", MonitoringTaskMessage("x", Pose.from_coordinates(4, 4, 1, 0)), "test")
for k in range(int(10 / MC_PERIOD)):
    world.queue.tick(k * MC_PERIOD)
check("queue: waits while a drone is on the pad",
      world.drones["drone_2"].deployment_state == DeploymentState.STORED)
landing.reset_pose(Pose.from_coordinates(3.0, 0.0, 1.4, 0.0))
world._sync()
world.queue.tick(10.0)
check("queue: deploys once the pad is clear",
      world.drones["drone_2"].deployment_state == DeploymentState.DEPLOYED)

finish()
