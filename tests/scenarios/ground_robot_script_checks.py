"""Checks for coppelia/ground_robot.py and base.py with Mission Control.

Run:  uv run python tests/scenarios/ground_robot_script_checks.py
Exits with status 1 if any check fails.

The real scripts and the real Mission Control application run in one process
against a fake sim and an in-process broker (fake_world.py). Covers:
- base.py loads both kinds of robots at their own deployment points, and
  skips the ground robots when the model or the dummy is missing;
- the ground robot measures its wheels, whatever the model's frame; wheel
  signs; no publisher handshake; status and state rates;
- a whole investigation through the menu's commands: deployed, driven,
  hidden inside, shown again at the same place, driven home, stored;
- an obstacle found by one robot reaches Mission Control and the others; it
  is reported once per sighting, with a measured position, also when known;
- the base stores a robot that is hidden inside a building;
- cleanup closes everything and removes the models;
- the menu: numbering, selection of buildings;
- generate_map.py: cleared buildings turn blue, and only those;
- Mission Control's messages go to the log, not to the menu's terminal; the
  log file and its viewer.
"""

import contextlib
import io
import logging
import math
import tempfile
from pathlib import Path

import dcs_world.mission_control as app
from dcs_world.communication.messages import ObstacleMessage
from dcs_world.geometry import Position
from dcs_world.mission_log import CLEARED, clear_logs, follow, setup_logging
from dcs_world.robot.navigation.road_navigator import FrontHit
from dcs_world.system.model.poi_model import POIModel
from dcs_world.world import Map

from checks import check, finish
from fake_world import HALF_TRACK, WHEEL_RADIUS, Bus, FakeMapSim, FakeWorld, load_map_script, load_script

# Keeps warnings off stderr; the checks below look at the log themselves.
app.logger.addHandler(logging.NullHandler())

GREEN, GREY, BLUE = [0.0, 1.0, 0.0], [0.65, 0.65, 0.70], [0.0, 0.3, 1.0]

world_map = Map()
world_map.generate_map()


class Simulation:
    """The scene with its scripts, and Mission Control."""

    def __init__(self, **options):
        self.bus = Bus()
        self.bus.install(app)
        self.output = io.StringIO()
        with contextlib.redirect_stdout(self.output):
            app.initialization()
            self.world = FakeWorld(world_map, **options)
            self.base = load_script("base.py", self.world, self.world.base)
            self.base["sysCall_init"]()
            self.scripts = {}
            for root in self.world.models:
                script = load_script("ground_robot.py", self.world, root)
                script["sysCall_init"]()
                self.scripts[self.world.objects[root].alias] = script
        self.robots = {i: s["self"].robot for i, s in self.scripts.items()}
        self.steps = 0
        self.menu_output = io.StringIO()   # what Mission Control's main loop prints
        self.restart_map()

    def restart_map(self):
        self.map_sim = FakeMapSim()
        self.map_script = load_map_script(self.map_sim)
        with contextlib.redirect_stdout(self.output):
            self.map_script["sysCall_init"]()

    def root(self, robot_id):
        return self.base["self"].robots[robot_id]

    def run(self, condition=lambda: False, limit=1500.0):
        end = self.world.t + limit
        with contextlib.redirect_stdout(self.output):
            while self.world.t < end and not condition():
                self.steps += 1
                self.base["sysCall_actuation"]()
                self.map_script["sysCall_actuation"]()
                for script in self.scripts.values():
                    script["sysCall_actuation"]()
                self.world.advance()
                for script in self.scripts.values():
                    script["sysCall_sensing"]()
                if self.steps % 4 == 0:   # 5 Hz
                    with contextlib.redirect_stdout(self.menu_output):
                        app.receive_messages()
                        app.process_commands()
                        app.ground_deployments.tick(self.world.t)
                        app.investigations.tick(self.world.t)
                        app.publish_cleared(self.world.t)
        return condition()

    def count(self, topic):
        return sum(1 for t, _ in self.bus.log if t == topic)


# ------------------------------------------------------------------
print("--- loading")
sim = Simulation()
robots, state = sim.robots, sim.base["self"]
check("8 drones and 5 ground robots loaded",
      sorted(state.robots) == [f"drone_{n}" for n in range(1, 9)] + [f"ground_robot_{n}" for n in range(1, 6)])
check("each kind at its own deployment point",
      sim.world.objects[sim.root("drone_1")].position == [10.0, 10.0, 1.0]
      and sim.world.objects[sim.root("ground_robot_1")].position == [0.0, 0.0, 0.5])
check("only the ground robots are scaled, once each",
      sim.world.scaled == [("ground_robot", sim.base["GROUND_ROBOT_SCALE"])] * 5, sim.world.scaled)
check("all stored out of sight", not any(sim.world.present(h) for h in state.robots.values()))
check("no ground robot publisher uses a handshake",
      not any(p.handshake for s in sim.scripts.values() for p in s["self"].publishers))
script = sim.scripts["ground_robot_1"]["self"]
check("track and wheel radius measured",
      math.isclose(script.track, 2 * HALF_TRACK) and math.isclose(script.wheel_radius, WHEEL_RADIUS))
check("body size measured from the shapes",
      "body 0.651 x 0.385 m (0.325 m ahead and 0.325 m behind" in sim.output.getvalue()
      and "turning radius 0.38 m" in sim.output.getvalue() and "to turn, but" not in sim.output.getvalue())
pose = sim.scripts["ground_robot_1"]["read_pose"]()
check("heading and centre come from the wheels, not the model frame",
      math.isclose(pose.yaw, math.pi / 2) and math.isclose(pose.y, 0.2) and abs(pose.orientation.x) < 1e-6, pose)

for mirrored, right in ((True, -1), (False, 1)):
    other = Simulation(mirrored=mirrored)
    other.scripts["ground_robot_1"]["set_wheels"](2.0, 3.0)
    wheels = other.world.models[other.root("ground_robot_1")].wheels
    speeds = {name: other.world.objects[w].speed for name, w in wheels.items()}
    check(f"all wheels turn forward, right joints {'mirrored' if mirrored else 'not mirrored'}",
          speeds == {"front_left_wheel": 2.0, "back_left_wheel": 2.0,
                     "front_right_wheel": 3.0 * right, "back_right_wheel": 3.0 * right}, speeds)
sim = Simulation()
robots = sim.robots

sim.bus.log.clear()
sim.run(limit=10)
check("registered with Mission Control", set(app.mission_control.ground_robots) == set(robots))
check("stored: status ~1 Hz", 9 <= sim.count("ground_robot_1.status") <= 11, sim.count("ground_robot_1.status"))

for label, options in (("no dummy", {"ground_point": False}),):
    other = Simulation(**options)
    check(f"{label}: drones still load, with a warning",
          len(other.base["self"].robots) == 8 and "WARNING" in other.output.getvalue())
other = Simulation(prox=False)
check("no prox_front: a warning, no error", "no prox_front" in other.output.getvalue())

# ------------------------------------------------------------------
print("--- investigation, one robot")
sim = Simulation()
robots = sim.robots
sim.run(limit=2)
building = max((b for b in world_map.buildings if b.poi_status.is_poi), key=lambda b: b.position.x + b.position.y)
for b in world_map.buildings:
    app.mission_control.register_poi(POIModel(0.0, "drone_1", b.id))
with contextlib.redirect_stdout(sim.output):
    app.command_queue.put(("investigate", ([building.id], 1)))
logged = []
handler = logging.Handler()
handler.emit = lambda record: logged.append(record.getMessage())
app.logger.addHandler(handler)
app.logger.setLevel(logging.INFO)
first_colors = {b.id: GREEN if b.poi_status.is_poi else GREY for b in world_map.buildings}
check("map: POIs start green, other buildings grey", sim.map_sim.colors("building_") == first_colors)
color_calls = sim.map_sim.color_calls
check("robot goes inside", sim.run(lambda: any(r.hidden for r in robots.values())))
robot = next(r for r in robots.values() if r.hidden)
root = sim.root(robot.id)
sim.run(limit=1)
place = list(sim.world.objects[root].position)
check("inside: model not visible, not simulated, not detectable", not sim.world.present(root))
check("inside: wheels stopped",
      all(sim.world.objects[w].speed == 0 for w in sim.world.models[root].wheels.values()))
check("beside the building, in the middle of the street",
      math.isclose(math.hypot(robot.pose.x - building.position.x, robot.pose.y - building.position.y), 1.0, abs_tol=0.06))
with contextlib.redirect_stdout(io.StringIO()) as listing:
    app.display_pois()
    app.display_robots()
check("lists show the progress and the robot's building",
      f"IN PROGRESS" in listing.getvalue() and f"INVESTIGATING ({building.id})" in listing.getvalue())
check("map: still green during the investigation", sim.map_sim.colors("building_") == first_colors)
check("cleared", sim.run(lambda: building.id in app.mission_control.cleared))
check("appears again at the same place", sim.run(lambda: sim.world.present(root), 60)
      and math.dist(place, sim.world.objects[root].position) < 0.03)
check("home and stored by the base", sim.run(lambda: robot.id not in sim.base["self"].deployed)
      and sim.world.objects[root].position == [0.0, 0.0, 0.5] and not sim.world.present(root))
sim.run(limit=2)
with contextlib.redirect_stdout(io.StringIO()) as listing:
    app.display_pois()
check("civilians reach the POI list", f"CLEARED, civilians: {building.poi_status.n_civ}" in listing.getvalue())
blue = first_colors | {building.id: BLUE}
check("map: the cleared building is blue, the others unchanged", sim.map_sim.colors("building_") == blue)
check("map: colored once, although the message is repeated",
      sim.count("map.cleared") > 5 and sim.map_sim.color_calls == color_calls + 1, sim.map_sim.color_calls - color_calls)
sim.restart_map()
sim.run(limit=3)
check("map: blue again after the simulation is restarted", sim.map_sim.colors("building_") == blue)
app.mission_control.cleared.clear()
sim.run(limit=1)
check("map: green again if Mission Control was restarted", sim.map_sim.colors("building_") == first_colors)
app.mission_control.cleared.add(building.id)
subscriber = sim.map_script["sysCall_init"].__globals__["cleared_subscriber"]
sim.map_script["sysCall_cleanup"]()
check("map: cleanup closes the subscriber and removes the shapes", subscriber.closed and not sim.map_sim.shapes)
sim.restart_map()
check("menu terminal: the main loop and the callbacks print nothing", sim.menu_output.getvalue() == "",
      sim.menu_output.getvalue()[:200])
check("log: command, responses and notices",
      all(any(text in line for line in logged) for text in (
          "Investigation 1 started", f"Deployment requested: {robot.id}", "Deployment response", "Investigation response",
          f"{building.id} is cleared.", f"{robot.id} has returned to base", "Storage response")), logged)
app.logger.removeHandler(handler)
check("no contact with the map", not sim.world.contacts, sim.world.contacts[:3])
reports = [m for t, m in sim.bus.log if t == f"{robot.id}.obstacle"]
found = [m.obstacle_id for m in reports]
times = {i: [m.timestamp for m in reports if m.obstacle_id == i] for i in found}
check("obstacles are reported once per sighting and registered",
      found and all(b - a > 3.0 for t in times.values() for a, b in zip(t, t[1:]))
      and set(found) <= set(app.mission_control.obstacles), times)
check("reports carry a position close to the obstacle and a ground robot's variance",
      all(math.isclose(m.variance, 0.05 ** 2) and m.position != world_map.get_obstacle_by_id(m.obstacle_id).position
          and math.dist((m.position.x, m.position.y),
                        (lambda p: (p.x, p.y))(world_map.get_obstacle_by_id(m.obstacle_id).position)) < 0.3
          for m in reports), reports[:2])
estimates = app.mission_control.obstacle_estimates
check("Mission Control's variance falls with every report",
      all(math.isclose(estimates[i].variance, 0.05 ** 2 / len(times[i])) for i in times),
      {i: estimates[i].variance for i in times})

# A drone saw the obstacle first: the ground robots know it, and one that
# comes across it still reports it.
spotter = sim.scripts[robot.id]
known = next(o for o in world_map.obstacles if o.id not in found)
app.on_obstacle_message(ObstacleMessage(sim.world.t, "drone_1", known.id, Position(known.position.x, known.position.y), 0.15 ** 2))
sim.run(limit=1)
check("an obstacle found by a drone reaches the ground robots", known.id in robot.navigator.roads.known)
before = estimates[known.id].variance
spotter["publish_obstacle"](FrontHit("obstacle", 0.3, known.id, known.position))
sim.run(limit=1)
check("a ground robot reports a known obstacle too, which lowers the variance",
      estimates[known.id].reports == {"drone_1": 1, robot.id: 1} and estimates[known.id].variance < before / 5,
      estimates[known.id])
check("the other robots know them", all(set(found) <= r.navigator.roads.known for r in robots.values()))

sim.bus.log.clear()
with contextlib.redirect_stdout(sim.output):
    app.command_queue.put(("deployment", robot.id))
sim.run(lambda: robot.id in sim.base["self"].deployed, 5)
sim.bus.log.clear()
sim.run(limit=10)
check("active: status and state ~5 Hz",
      40 <= sim.count(f"{robot.id}.status") <= 55 and 40 <= sim.count(f"ground.state.{robot.id}") <= 55,
      (sim.count(f"{robot.id}.status"), sim.count(f"ground.state.{robot.id}")))
calls = sim.world.wheel_calls
sim.run(limit=5)
check("standing still: no wheel commands sent", sim.world.wheel_calls == calls)

# ------------------------------------------------------------------
print("--- several robots and buildings, and storing one inside")
sim = Simulation()
robots = sim.robots
sim.run(limit=2)
for b in world_map.buildings:
    app.mission_control.register_poi(POIModel(0.0, "drone_1", b.id))
near = sorted(app.mission_control.open_pois, key=lambda i: sum(
    vars(world_map.get_building_by_id(i).position).values()))[:4]
app.command_queue.put(("investigate", (near, 3)))
sim.run(lambda: any(r.hidden for r in robots.values()))
inside = next(r for r in robots.values() if r.hidden)
sim.run(limit=5)
app.command_queue.put(("storage", inside.id))
check("a robot inside a building can be stored",
      sim.run(lambda: inside.id not in sim.base["self"].deployed, 5) and not sim.world.present(sim.root(inside.id)))
check("its building is cleared by another one, and all others too",
      sim.run(lambda: set(near) <= app.mission_control.cleared, 3000), app.mission_control.cleared)
check("all robots end up stored", sim.run(lambda: not sim.base["self"].deployed)
      and not any(sim.world.present(sim.root(i)) for i in robots))
check("no contact between robots or with the map", not sim.world.contacts, sim.world.contacts[:3])

# ------------------------------------------------------------------
print("--- cleanup")
with contextlib.redirect_stdout(sim.output):
    endpoints = [e for s in sim.scripts.values() for e in s["self"].subscribers + s["self"].publishers]
    for script in sim.scripts.values():
        script["sysCall_cleanup"]()
    sim.base["sysCall_cleanup"]()
check("all sockets closed", endpoints and all(e.closed for e in endpoints))
check("all models removed", not sim.world.models)

# ------------------------------------------------------------------
print("--- menu")
with contextlib.redirect_stdout(io.StringIO()) as menu:
    app.display_menu()
labels = [label for _, options in app.MENU for label, _ in options]
check("options are numbered 1-12 in the order shown",
      list(app.MENU_ACTIONS) == [str(n) for n in range(1, 13)]
      and all(f"{n:2d}. {label}" in menu.getvalue() for n, label in enumerate(labels, start=1)))
check("selection: one, several, all",
      app.parse_selection("2", 4) == [1] and app.parse_selection("1, 3,3", 4) == [0, 2]
      and app.parse_selection("all", 3) == [0, 1, 2])
for text in ("", "0", "5", "x"):
    try:
        app.parse_selection(text, 4)
        check(f"selection {text!r} is rejected", False)
    except ValueError:
        check(f"selection {text!r} is rejected", True)

sim = Simulation()
sim.run(limit=2)
for b in world_map.buildings:
    app.mission_control.register_poi(POIModel(0.0, "drone_1", b.id))
answers = iter(["1,2", "2"])
app.input = lambda prompt="": next(answers)
with contextlib.redirect_stdout(io.StringIO()) as shown:
    app.MENU_ACTIONS["9"]()
check("the menu says where the result appears", "appears in the log" in shown.getvalue())
check("option 9 queues the chosen buildings and robots",
      app.command_queue.get_nowait() == ("investigate", (app.mission_control.open_pois[:2], 2)))

with contextlib.redirect_stdout(io.StringIO()) as shown:
    app.MENU_ACTIONS["1"]()
check("option 1 lists the robots at once", "ground_robot_1" in shown.getvalue() and app.command_queue.empty())

# ------------------------------------------------------------------
print("--- log file and viewer")


def read_new(viewer):
    """Everything the viewer has until it runs out (a rotation gives one more try)."""
    text = ""
    while new := next(viewer):
        text += new
    return text


root_logger = logging.getLogger("dcs_world")
with tempfile.TemporaryDirectory() as folder:
    path = Path(folder) / "logs" / "mission_control.log"
    viewer = follow(path, history=2)
    check("viewer waits for the file", next(viewer) == "")
    with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(out):
        setup_logging(path)
        for n in range(3):
            app.logger.info(f"old {n}")
        app.logger.warning("[MissionControl] failed 100% %s")
    check("logging prints nothing on the terminal", out.getvalue() == "", out.getvalue())
    lines = path.read_text().splitlines()
    check("file: session line, then a line per message with level",
          len(lines) == 5 and "Session" in lines[0] and "INFO" in lines[1] and "WARNING" in lines[4]
          and lines[4].endswith("failed 100% %s"), lines)
    text = read_new(viewer)
    check("viewer shows the last lines", "old 2" in text and "100%" in text and "old 1" not in text, text)
    app.logger.info("new")
    check("viewer shows new lines", read_new(viewer).endswith("new\n"))
    app.logger.info("before rotation")
    root_logger.handlers[-1].doRollover()
    app.logger.info("after rotation")
    text = read_new(viewer)
    check("viewer follows a rotation without losing lines",
          "before rotation" in text and "after rotation" in text and text.count("\n") == 2, text)
    clear_logs(path)
    check("clearing empties the log and deletes the old ones",
          path.read_text() == "" and list(path.parent.iterdir()) == [path])
    check("an open viewer notices", read_new(viewer) == CLEARED)
    app.logger.info("after clearing")
    text = read_new(viewer)
    check("Mission Control goes on writing at the start of the file",
          text.endswith("after clearing\n") and path.read_text() == text, text)
    clear_logs(Path(folder) / "none.log")
    viewer.close()
    handler = root_logger.handlers[-1]
    root_logger.removeHandler(handler)
    handler.close()

finish()
