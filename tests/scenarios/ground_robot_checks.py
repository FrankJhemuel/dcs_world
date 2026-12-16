"""Ground robots: driving, right of way, and investigations with Mission Control.

Run:  uv run python tests/scenarios/ground_robot_checks.py [--full]
Exits with status 1 if any check fails.

Real GroundRobots in the kinematic sim of ground_harness.py (real footprint,
wheel slip, contacts tested every step), on the config map. Covers:
- one robot to every POI and home, with no, half and all obstacles known;
- deployment in the air: no driving before it has landed, home reached
  although it is higher than the road;
- low battery on the way and inside, storing while inside, an unreachable
  building, a robot that can't move;
- jams at the base: one robot goes first and the others clear its way; a road
  claimed by two robots at once;
- three and five robots at once for a long time, also with strong wheel slip:
  no contact, no street shared, nobody waits forever (--full: more seeds,
  also four and six robots);
- investigations with Mission Control's model, the DeploymentQueue and the
  InvestigationManager (broker and base faked): shared clearing time, fewer,
  equal and more robots than buildings, replacement, ending early.
"""

import itertools
import math
import random
import sys
import types

from dcs_world.communication.messages import (
    GroundRobotStateMessage,
    InvestigationFinishMessage,
    InvestigationResponseStatus,
    InvestigationTaskMessage,
    RobotStatusMessage,
)
from dcs_world.geometry import Pose, Position, Twist
from dcs_world.robot.formation import FormationConfig
from dcs_world.robot.ground_robot import GroundRobot
from dcs_world.robot.ground_robot_config import GroundRobotConfig
from dcs_world.robot.navigation.diff_drive import wheel_speeds
from dcs_world.robot.navigation.road_map import RoadMap
from dcs_world.robot.navigation.road_navigator import RoadNavigator
from dcs_world.robot.navigation.road_traffic import RoadTraffic
from dcs_world.robot.utils import DeploymentState, RobotStatus
from dcs_world.system import MissionControl
from dcs_world.system.deployment_queue import DeploymentQueue
from dcs_world.system.investigation import InvestigationManager
from dcs_world.system.model.civilian_model import CivilianModel
from dcs_world.system.model.obstacle_model import ObstacleModel
from dcs_world.system.model.poi_model import POIModel
from dcs_world.system.model.robot_model import RobotModel
from dcs_world.world import Map

from checks import check, finish
from ground_harness import DT, HOME_Z, GroundSim

FULL = "--full" in sys.argv
Status = InvestigationResponseStatus

world = Map()
world.generate_map()
pois = [b for b in world.buildings if b.poi_status.is_poi]
all_obstacles = [o.id for o in world.obstacles]


def responses(robot):
    out = []
    while (msg := robot.consume_investigation_response()) is not None:
        out.append(msg)
    return out


def run_until(sim, condition, limit=1200.0):
    end = sim.t + limit
    while sim.t < end:
        if condition():
            return True
        sim.step()
    return condition()


def task(building_id, task_id="t", obstacles=()):
    return InvestigationTaskMessage(task_id, building_id, list(obstacles))


# ------------------------------------------------------------------
print("--- wheel speeds")
left, right = wheel_speeds(Twist((0.2, 0, 0), (0, 0, 0)), 0.4, 0.1)
check("forward: both sides forward at v/r", math.isclose(left, 2) and math.isclose(right, 2))
left, right = wheel_speeds(Twist((0, 0, 0), (0, 0, 1.0)), 0.4, 0.1, 1.5)
check("left turn on the spot: left side back, right side forward, with the gain",
      math.isclose(left, -3) and math.isclose(right, 3), (left, right))

# ------------------------------------------------------------------
print("--- every POI and home, one robot")
for label, known in (("none", []), ("half", all_obstacles[::2]), ("all", all_obstacles)):
    sim = GroundSim(world)
    robot = sim.add("ground_robot_1")
    missed = []

    for building in pois:
        robot.soc = 100.0
        robot.assign_investigation(task(building.id, building.id, known))
        ok = run_until(sim, lambda: robot.hidden)
        robot.finish_investigation(InvestigationFinishMessage(building.id, robot.id))
        ok = ok and run_until(sim, lambda: robot.return_completed)
        if not ok:
            missed.append(building.id)
            break
        arrived_z = sim.actual[robot.id].z
        sim.store(robot.id)
        robot.soc = 100.0
        robot.run_stored(DT)
        sim.deploy(robot.id)

    found = [o for _, o in sim.reported]
    check(f"obstacles known: {label}: all {len(pois)} POIs reached, and home", not missed, missed)
    check(f"obstacles known: {label}: no contact", not sim.contacts, sim.contacts[:3])
    check(f"obstacles known: {label}: new obstacles reported once, known ones never",
          len(found) == len(set(found)) and not set(found) & set(known)
          and bool(found) == (label != "all"), len(found))
check("no driving before the robot has landed", not sim.drove_in_air)
check("home counts as reached below its height",
      robot.base_location.z == HOME_Z and arrived_z < HOME_Z)

# ------------------------------------------------------------------
print("--- single robot cases")
far = max(pois, key=lambda b: b.position.x + b.position.y)
sim = GroundSim(world)
robot = sim.add("ground_robot_1")
check("accepts a task", robot.assign_investigation(task(far.id)).status == Status.ACCEPTED)
check("rejects a second task", robot.assign_investigation(task(pois[0].id, "u")).status == Status.REJECTED)
run_until(sim, lambda: sim.actual[robot.id].x + sim.actual[robot.id].y > 12)
robot.soc = robot.required_return_battery - 0.1
sim.step()
check("low battery on the way: FAILED and returning",
      [m.status for m in responses(robot)] == [Status.FAILED] and robot.status == RobotStatus.RETURNING)
check("gets home with charge left", run_until(sim, lambda: robot.return_completed) and robot.soc > 0,
      f"{robot.soc:.1f}%")
check("charging at home", robot.status == RobotStatus.CHARGING)

sim = GroundSim(world)
robot = sim.add("ground_robot_1")
robot.assign_investigation(task(pois[0].id))
run_until(sim, lambda: robot.hidden)
place = sim.actual[robot.id].copy()
run_until(sim, lambda: False, 10.0)
work = []
while (msg := robot.consume_progress()) is not None:
    work.append(msg.work)
check("reports its work while inside", work == sorted(work) and 9 < work[-1] <= 10.1, work[-1:])
check("doesn't move while inside", robot.velocity.linear.x == 0
      and math.hypot(sim.actual[robot.id].x - place.x, sim.actual[robot.id].y - place.y) < 1e-9)
robot.soc = robot.required_return_battery - 0.1
sim.step()
check("low battery inside: FAILED, comes out and gets home",
      [m.status for m in responses(robot)] == [Status.FAILED]
      and run_until(sim, lambda: robot.return_completed))

sim = GroundSim(world)
robot = sim.add("ground_robot_1")
robot.assign_investigation(task(pois[0].id))
run_until(sim, lambda: robot.hidden)
sim.store(robot.id)
check("stored while inside: FAILED, visible again, holds no street",
      [m.status for m in responses(robot)] == [Status.FAILED] and not robot.hidden
      and not robot.traffic_state().held)

sim = GroundSim(world)
robot = sim.add("ground_robot_1")
for site in robot.navigator.roads.sites(far.id):
    robot.navigator.roads.add_position(site.point)
robot.assign_investigation(task(far.id))
run_until(sim, lambda: robot.return_completed, 60)
answer = responses(robot)
check("unreachable building: FAILED with unreachable set",
      [m.status for m in answer] == [Status.FAILED] and answer[0].unreachable)

sim = GroundSim(world)
robot = sim.add("ground_robot_1")
robot.assign_investigation(task(far.id))
run_until(sim, lambda: sim.actual[robot.id].x + sim.actual[robot.id].y > 3)
sim.frozen.add(robot.id)
run_until(sim, lambda: robot.status == RobotStatus.RETURNING, 60)
check("can't move: FAILED", [m.status for m in responses(robot)] == [Status.FAILED])
sim.frozen.clear()
check("drives home once it can move again", run_until(sim, lambda: robot.return_completed))

# ------------------------------------------------------------------
print("--- jams and claims")


class Streets:
    """Navigators alone, moving exactly as told. A robot that arrives is gone,
    like one that is stored or inside a building."""

    def __init__(self, **robots):   # number -> (start, goal)
        self.t, self.mail, self.shared, self.arrived = 0.0, [], set(), []
        self.navigators, self.poses = {}, {}
        for name, (start, goal) in robots.items():
            robot_id = f"ground_robot_{name[1:]}"
            roads = RoadMap(world)
            for obstacle in all_obstacles:
                roads.add_obstacle(obstacle)
            navigator = RoadNavigator(robot_id, roads, GroundRobotConfig())
            self.poses[robot_id] = Pose.from_coordinates(*start, 0.0, 0.0)
            navigator.place(self.poses[robot_id])
            if isinstance(goal, str):
                navigator.go_to_building(goal)
            else:
                navigator.go_to_node(roads.nearest_node(*goal))
            self.navigators[robot_id] = navigator

    def step(self):
        self.t += DT
        for msg in self.mail:
            for navigator in self.navigators.values():
                navigator.traffic.on_peer(msg)
        self.mail = []
        for robot_id, navigator in self.navigators.items():
            pose = self.poses[robot_id]
            velocity = navigator.step(pose, DT)
            pose.yaw += velocity.angular.z * DT
            pose.x += velocity.linear.x * math.cos(pose.yaw) * DT
            pose.y += velocity.linear.x * math.sin(pose.yaw) * DT
            if navigator.arrived and robot_id not in self.arrived:
                self.arrived.append(robot_id)
                navigator.clear()
        if round(self.t / DT) % 4 == 0:
            self.mail = [
                GroundRobot.traffic_state(types.SimpleNamespace(id=i, navigator=v))
                for i, v in self.navigators.items()]
        for a, b in itertools.combinations(self.navigators.values(), 2):
            self.shared |= a.traffic.held & b.traffic.held

    def run(self, limit=600.0):
        while self.t < limit and len(self.arrived) < len(self.navigators):
            self.step()
        return len(self.arrived) == len(self.navigators)


BASE = (0.0, 0.0)
OUT = "building_3"      # its way out of the base: (0, 2), (2, 2), (2, 4)
for label, robots in (
    ("leaving the base against a queue of three",
     dict(r4=(BASE, OUT), r1=((0, 2), BASE), r2=((2, 2), BASE), r3=((2, 4), BASE))),
    ("the same, the side street is taken: its robot moves up",
     dict(r5=(BASE, OUT), r1=((0, 2), BASE), r2=((2, 2), BASE), r3=((2, 4), BASE), r4=((0, 4), BASE))),
    ("the same, the robot leaving has the lowest number",
     dict(r1=(BASE, OUT), r2=((0, 2), BASE), r3=((2, 2), BASE), r4=((2, 4), BASE), r5=((0, 4), BASE))),
):
    streets = Streets(**robots)
    done = streets.run()
    check(f"{label}: all arrive", done, f"{streets.t:.0f} s, arrived {streets.arrived}")
    check(f"{label}: nothing held twice", not streets.shared, streets.shared)


def state(robot_id, **values):
    return GroundRobotStateMessage(**{"id": robot_id, "held": [], "want": [], "route": []} | values)


traffic = RoadTraffic("ground_robot_2")
traffic.on_peer(state("ground_robot_3", urgent=1, route=["a"]))
traffic.on_peer(state("ground_robot_4", urgent=2, route=["b"]))
check("the most urgent robot goes first, its route is taken",
      traffic.first().id == "ground_robot_4" and traffic.taken() == {"b"})
traffic.now = RoadTraffic.SILENT + 0.1
check("a silent robot no longer goes first", traffic.first() is None and not traffic.taken())

# Both ask and get the road before they hear of each other.
pair = [RoadTraffic("ground_robot_1"), RoadTraffic("ground_robot_2")]
now, used, both_held = 0.0, [], False
while now < 10.0 and not used:
    now += DT
    for traffic in pair:
        traffic.now = now
        if traffic.request({"road"}, now):
            used.append(traffic.id)
    both_held |= all(t.held for t in pair)
    if now > RoadTraffic.SETTLE + 0.2 and round(now / DT) % 4 == 0:
        messages = [state(t.id, held=sorted(t.held), want=sorted(t.want)) for t in pair]
        for traffic in pair:
            for msg in messages:
                traffic.on_peer(msg)
check("a road claimed by two at once: exactly one uses it",
      both_held and len(used) == 1 and not (pair[0].held & pair[1].held), used)

# ------------------------------------------------------------------
print("--- several robots, random buildings")


def traffic_run(seed, slip, duration, buildings, n=3):
    """Keep n robots busy. Returns (sim, buildings visited, longest trip)."""
    rng = random.Random(seed)
    sim = GroundSim(world, slip=slip, seed=seed)
    for k in range(1, n + 1):
        sim.add(f"ground_robot_{k}", deploy=False)
    since = dict.fromkeys(sim.robots, 0.0)
    inside = {}
    visited = count = 0
    longest = 0.0

    while sim.t < duration:
        for robot_id, robot in sim.robots.items():
            robot.soc = 100.0
            if robot.deployment_state == DeploymentState.STORED:
                since[robot_id] = sim.t
                if all(math.hypot(sim.actual[r.id].x, sim.actual[r.id].y) >= 2.5
                       for r in sim.in_street()):
                    robot.run_stored(DT)
                    sim.deploy(robot_id)
                    count += 1
                    robot.assign_investigation(task(rng.choice(buildings).id, str(count)))
            elif robot.return_completed:
                sim.store(robot_id)
            elif robot.hidden and robot.current_task_id is not None \
                    and inside.get(robot_id) != robot.current_task_id and robot._work > 15:
                inside[robot_id] = robot.current_task_id
                count += 1
                visited += 1
                since[robot_id] = sim.t
                robot.finish_investigation(InvestigationFinishMessage(
                    robot.current_task_id, robot_id,
                    next_task=task(rng.choice(buildings).id, str(count)) if rng.random() < 0.5 else None))
            elif robot.status == RobotStatus.RETURNING and robot._task is None:
                for msg in responses(robot):
                    if msg.status == Status.FAILED and not msg.unreachable:
                        sim.contacts.append(f"{robot_id} failed: {msg.reason}")
            longest = max(longest, sim.t - since[robot_id])
        sim.step()
        while sim.reported:   # ground.obstacles
            _, obstacle = sim.reported.pop()
            for robot in sim.robots.values():
                robot.add_known_obstacles([obstacle])
    return sim, visited, longest


# Close to the base the robots meet far more often.
near = sorted(pois, key=lambda b: b.position.x + b.position.y)[:6]
# 5 robots is the fleet of base.py. Before robots cleared the way for one that
# goes first, they jammed on nearly every seed.
RUNS = [(3, seed) for seed in range(20 if FULL else 4)] + [(5, seed) for seed in range(8 if FULL else 4)]
if FULL:
    RUNS += [(n, seed) for n in (4, 6) for seed in range(4)]
for n, seed in RUNS:
    slip = (0.9, 0.6)[seed % 2]
    buildings = (near, pois)[seed // 2 % 2]
    sim, visited, longest = traffic_run(seed, slip, 4000 if FULL else 1500, buildings, n)
    label = f"{n} robots, seed {seed}, {'near' if buildings is near else 'all'} POIs, slip {slip}"
    check(f"{label}: no contact, no failure", not sim.contacts, sim.contacts[:3])
    check(f"{label}: nothing held but its place and the road ahead",
          sim.max_held <= 3, sim.max_held)
    check(f"{label}: no street shared", not sim.shared, sim.shared[:2])
    check(f"{label}: nobody waits forever", longest < (900 if n <= 5 else 1500), f"{visited} visits, longest trip {longest:.0f} s")

# ------------------------------------------------------------------
print("--- investigations with Mission Control")


class Control:
    """Mission Control with a fleet in the sim. Status arrives at 5 Hz."""

    def __init__(self, socs=(100.0, 100.0, 100.0), known=()):
        self.mc = MissionControl()
        self.sim = GroundSim(self.mc.map)
        self.notes = []
        self.cleared_at = {}
        self.responses = []
        self.lose_finish = 0
        for k, soc in enumerate(socs, start=1):
            self.sim.add(f"ground_robot_{k}", soc=soc, deploy=False)
        for building in self.mc.map.buildings:
            self.mc.register_poi(POIModel(0.0, "drone_1", building.id))
        for obstacle_id in known:
            self.mc.register_obstacle(ObstacleModel(0.0, "drone_1", obstacle_id))
        self.queue = DeploymentQueue(
            self.mc, FormationConfig(pad_clearance=self.mc.ground_robot_config.pad_clearance),
            deploy=self.sim.deploy, send=self.send, store=self.sim.store,
            notify=self.notes.append, fleet=lambda: self.mc.ground_robots,
            in_the_way=lambda robot: self.manager.blocks_pad(robot), wait_for_pad=True)
        self.manager = InvestigationManager(
            self.mc, self.queue, finish=self.finish, store=self.sim.store,
            notify=self.notes.append)
        self.status()

    def send(self, robot_id, msg):
        self.manager.on_response(self.sim.robots[robot_id].assign_investigation(msg))

    def finish(self, robot_id, msg):
        if self.lose_finish > 0:
            self.lose_finish -= 1
            return
        self.sim.robots[robot_id].finish_investigation(msg)

    def status(self):
        for robot in self.sim.robots.values():
            model = RobotModel.from_status_message(RobotStatusMessage.from_robot(robot))
            if robot.id in self.mc.ground_robots:
                self.mc.update_robot(robot.id, model)
            else:
                self.mc.add_ground_robot(model)

    def run(self, condition=lambda: False, limit=3000.0):
        end = self.sim.t + limit
        step = 0
        while self.sim.t < end and not condition():
            self.sim.step()
            step += 1
            for robot in self.sim.robots.values():
                while (msg := robot.consume_progress()) is not None:
                    self.manager.on_progress(msg)
                while (msg := robot.consume_civilians()) is not None:
                    self.mc.register_civilians(CivilianModel.from_status_message(msg))
                for msg in responses(robot):
                    self.responses.append(msg)
                    self.manager.on_response(msg)
                if robot.return_completed:
                    self.sim.store(robot.id)
            for robot_id, obstacle in self.sim.reported:
                if obstacle not in self.mc.obstacles:
                    self.mc.register_obstacle(ObstacleModel(0.0, robot_id, obstacle))
                    for robot in self.sim.robots.values():   # ground.obstacles
                        robot.add_known_obstacles(list(self.mc.obstacles))
            if step % 4 == 0:
                self.status()
                self.queue.tick(self.sim.t)
                self.manager.tick(self.sim.t)
                for building in self.mc.cleared:
                    self.cleared_at.setdefault(building, self.sim.t)
        return condition()

    def all_home(self):
        return not self.manager.investigations and not self.queue.queued() and all(
            r.deployment_state == DeploymentState.STORED for r in self.sim.robots.values())

    def clean(self):
        return not self.sim.contacts and not self.sim.shared


ids = [b.id for b in pois]
near_ids = [b.id for b in near]
longest = max(near, key=lambda b: b.poi_status.clear_time)

control = Control()
control.manager.create([longest.id], 1)
done = control.run(control.all_home)
one = control.cleared_at.get(longest.id, math.inf)
check("1 robot, 1 building: cleared, robot home", done and control.mc.cleared == {longest.id})
check("civilians reported", control.mc.civilians_in(longest.id) == longest.poi_status.n_civ)
check("a cleared building can't be investigated again", longest.id not in control.mc.open_pois)

control = Control()
options = control.manager.options([longest.id])
check("options: 3 eligible robots", options.max_robots == 3, options)
control.manager.create([longest.id], 3)
seen = set()


def watch():
    seen.add(sum(r._inside for r in control.sim.robots.values()))
    return control.all_home()


done = control.run(watch)
work = sum(1 for m in control.responses if m.status == Status.COMPLETED)
check("3 robots, 1 building: cleared sooner, all home", done
      and control.cleared_at.get(longest.id, math.inf) < one,
      f"{control.cleared_at.get(longest.id, 0):.0f} s instead of {one:.0f} s, "
      f"up to {max(seen)} inside")
check("3 robots, 1 building: several inside at once, all COMPLETED", max(seen) >= 2 and work == 3, work)
check("3 robots, 1 building: no contact", control.clean(), control.sim.contacts[:3])

for n, count in ((1, 4), (2, 6), (3, 3), (3, 2), (5, 5), (5, 12)):
    control = Control(socs=(100.0,) * max(3, n))
    chosen = (near_ids if count <= len(near_ids) else ids)[:count]
    control.manager.create(chosen, n)
    used = set()

    def watch():
        used.update(control.manager.busy())
        return control.all_home()

    done = control.run(watch, 6000)
    accepted = [m for m in control.responses if m.status == Status.COMPLETED]
    check(f"{n} robots, {count} buildings: exactly those cleared, all home",
          done and control.mc.cleared == set(chosen), (sorted(control.mc.cleared), control.notes[-2:]))
    check(f"{n} robots, {count} buildings: {n} robots used, no contact",
          len(used) == n and control.clean(), (sorted(used), control.sim.contacts[:3]))
    check(f"{n} robots, {count} buildings: civilians known for all",
          all(control.mc.civilians_in(b) is not None for b in chosen))

control = Control()
investigation = control.manager.create(near_ids[:2], 3)
extra = max(investigation.jobs.values(), key=lambda job: len(job.robots))
alone = min(investigation.jobs.values(), key=lambda job: len(job.robots))


def finish_alone(job):
    robot = control.mc.ground_robots["ground_robot_1"]
    return control.manager.travel_time(robot, job.building_id) + job.clear_time


check("the extra robot joins the building that takes longest",
      len(extra.robots) == 2 and finish_alone(extra) >= finish_alone(alone))

control = Control(socs=(100.0, 99.0))
control.manager.create([longest.id], 1)
control.run(lambda: any(r._inside and r._work > 5 for r in control.sim.robots.values()))
first = next(r for r in control.sim.robots.values() if r._inside)
first.soc = first.required_return_battery - 0.1
done = control.run(control.all_home)
failed = [m.id for m in control.responses if m.status == Status.FAILED]
finished = [m.id for m in control.responses if m.status == Status.COMPLETED]
check("low battery inside: another robot finishes the job",
      done and failed == [first.id] and finished and finished != failed
      and longest.id in control.mc.cleared, (failed, finished))

control = Control(socs=(15.0,))
check("a robot without enough charge is ineligible", control.manager.options([far.id]).max_robots == 0
      and "ground_robot_1" in control.manager.options([far.id]).ineligible)
control.manager.create([far.id], 1)
control.run(limit=5.0)
check("one notice that no robot is available", sum("no robot available" in n for n in control.notes) == 1)
check("sent once charged, and cleared",
      control.run(lambda: far.id in control.mc.cleared), control.notes)

control = Control()
control.lose_finish = 3
control.manager.create(near_ids[:1], 1)
check("lost finish messages are repeated", control.run(control.all_home) and control.mc.cleared == {near_ids[0]})

control = Control()
investigation = control.manager.create([longest.id, far.id], 3)
control.run(lambda: any(r._inside and r._work > 5 for r in control.sim.robots.values()))
control.manager.end(investigation.investigation_id)
check("ended early: all robots home, nothing cleared",
      control.run(control.all_home) and not control.mc.cleared and not control.mc.civilians)
check("ended early: the work is kept", any(control.manager.progress(b) > 0 for b in (longest.id, far.id)))

control = Control(known=all_obstacles)
sites = control.manager.roads.sites(far.id)
control.manager.create([far.id, near_ids[0]], 2)
for robot in control.sim.robots.values():
    for site in sites:
        robot.navigator.roads.add_position(site.point)
check("a building no robot can reach is skipped, the other cleared",
      control.run(control.all_home) and control.mc.cleared == {near_ids[0]}
      and any("skipped" in n for n in control.notes), control.notes)

control = Control()
a = control.manager.create(near_ids[:1], 1)
b = control.manager.create(near_ids[1:2], 1)
check("two investigations never share a robot", not set(a.robots()) & set(b.robots()))
try:
    control.manager.create(near_ids[:1], 1)
    check("a building belongs to one investigation", False)
except ValueError:
    check("a building belongs to one investigation", True)
control.manager.add_robots(near_ids[0], 1)
check("robots can be added to a building in progress", len(a.robots()) == 2)
check("both finish", control.run(control.all_home) and control.mc.cleared == set(near_ids[:2]))

finish()
