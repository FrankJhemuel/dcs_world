"""A kinematic sim for ground robots (helper, not run directly).

Real GroundRobots on the generated map, stepped together. Each has the real
footprint (0.65 x 0.385 m), a front ray of 0.8 m, loses part of its turn rate
to wheel slip, and drifts a little. Every step the footprints are tested
against the buildings, the obstacles and each other. State messages go
through the serializer and arrive one step later.
"""

import math
import random

from dcs_world.communication.messages import GroundRobotStateMessage
from dcs_world.communication.serializer import deserialize, serialize
from dcs_world.geometry import Pose, Position
from dcs_world.robot.ground_robot import GroundRobot
from dcs_world.robot.navigation.road_navigator import FrontHit
from dcs_world.robot.obstacle_sensor import ObstacleSensor
from dcs_world.robot.utils import DeploymentState

LENGTH, WIDTH = 0.65062, 0.3852
SENSOR_RANGE = 0.8
ROAD_Z = 0.31       # height of the model's origin when driving
HOME_Z = 0.5        # height of the deployment point
DT = 0.05
STATE_PERIOD = 0.2


def box(x, y, length, width, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((length / 2, width / 2), (-length / 2, width / 2),
                         (-length / 2, -width / 2), (length / 2, -width / 2))]


def overlap(p, q):
    """Separating axis test for two convex polygons."""
    for poly in (p, q):
        for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
            nx, ny = y1 - y2, x2 - x1
            a = [nx * x + ny * y for x, y in p]
            b = [nx * x + ny * y for x, y in q]
            if max(a) <= min(b) or max(b) <= min(a):
                return False
    return True


def ray(origin, angle, poly):
    """Distance along the ray to the polygon, or None."""
    ox, oy = origin
    dx, dy = math.cos(angle), math.sin(angle)
    best = None
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        ex, ey = x2 - x1, y2 - y1
        det = ex * dy - ey * dx
        if abs(det) < 1e-12:
            continue
        t = (ex * (y1 - oy) - ey * (x1 - ox)) / det
        u = (dx * (y1 - oy) - dy * (x1 - ox)) / det
        if t >= 0 and 0 <= u <= 1 and (best is None or t < best):
            best = t
    return best


class GroundSim:

    def __init__(self, world_map, home=(0.0, 0.0), slip=0.9, seed=0):
        self.map = world_map
        self.home = Pose.from_coordinates(home[0], home[1], HOME_Z, 0.0)
        self.slip = slip
        self.rng = random.Random(seed)
        self.t = 0.0
        size = world_map.config.obstacle_size
        self.static = [
            ("building", b.id, box(b.position.x, b.position.y, 1.0, 1.0))
            for b in world_map.buildings
        ] + [
            ("obstacle", o.id, box(o.position.x, o.position.y, size, size))
            for o in world_map.obstacles
        ]
        self.robots: dict[str, GroundRobot] = {}
        self.actual: dict[str, Pose] = {}
        self.frozen: set[str] = set()
        self.contacts: list[str] = []
        self.reported: list[tuple[str, str]] = []   # (robot, obstacle), one per sighting
        self.sensors: dict[str, ObstacleSensor] = {}
        self.shared: list[str] = []      # resources held by two robots
        self.max_held = 0                # most roads and crossings one robot held
        self.min_gap = math.inf
        self._mail: list[str] = []
        self._next_state = 0.0

    def add(self, robot_id, soc=100.0, deploy=True):
        robot = GroundRobot(id=robot_id, init_pose=self.home, init_soc=soc,
                            base_location=self.home, world_map=self.map)
        self.robots[robot_id] = robot
        self.actual[robot_id] = self.home.copy()
        if deploy:
            self.deploy(robot_id)
        return robot

    def deploy(self, robot_id):
        robot = self.robots[robot_id]
        self.actual[robot_id] = self.home.copy()
        robot.reset_pose(self.home)
        robot.activate()

    def store(self, robot_id):
        robot = self.robots[robot_id]
        robot.stop_for_storage()
        self.actual[robot_id] = self.home.copy()
        robot.reset_pose(self.home)

    def in_street(self):
        return [r for r in self.robots.values()
                if r.deployment_state == DeploymentState.DEPLOYED and not r.hidden]

    def footprint(self, robot):
        p = self.actual[robot.id]
        return box(p.x, p.y, LENGTH, WIDTH, p.yaw)

    def front(self, robot):
        p = self.actual[robot.id]
        origin = (p.x + math.cos(p.yaw) * LENGTH / 2, p.y + math.sin(p.yaw) * LENGTH / 2)
        best = None
        others = [("robot", r.id, self.footprint(r))
                  for r in self.in_street() if r is not robot]
        for kind, name, poly in self.static + others:
            cx, cy = poly[0]
            if abs(cx - p.x) > 2.5 or abs(cy - p.y) > 2.5:
                continue
            d = ray(origin, p.yaw, poly)
            if d is not None and d <= SENSOR_RANGE and (best is None or d < best.distance):
                best = FrontHit(kind, d, name, Position(
                    origin[0] + math.cos(p.yaw) * d, origin[1] + math.sin(p.yaw) * d))
        return best

    def step(self):
        self.t += DT

        for data in self._mail:
            msg = deserialize(data, GroundRobotStateMessage)
            for robot in self.robots.values():
                robot.on_peer_state(msg)
        self._mail = []

        for robot in self.robots.values():
            if robot.deployment_state == DeploymentState.STORED:
                robot.run_stored(DT)
                continue

            p = self.actual[robot.id]
            p.z = max(ROAD_Z, p.z - 1.0 * DT)      # falls onto the road
            airborne = p.z > ROAD_Z
            front = self.front(robot) if not robot.hidden else None
            robot.run(DT, p, front)

            v, w = robot.velocity.linear.x, robot.velocity.angular.z
            if airborne:
                self.drove_in_air = getattr(self, "drove_in_air", False) or v != 0 or w != 0
            if robot.id not in self.frozen:
                # Friction: turning on the spot too slowly doesn't turn at
                # all, as in CoppeliaSim.
                if v == 0.0 and abs(w) < 0.3:
                    w = 0.0
                w = w * self.slip + (self.rng.gauss(0, 0.02) if v else 0.0)
                p.x += v * math.cos(p.yaw) * DT
                p.y += v * math.sin(p.yaw) * DT
                p.yaw = math.atan2(math.sin(p.yaw + w * DT), math.cos(p.yaw + w * DT))

            # As in coppelia/ground_robot.py; nothing here uses the position.
            if front is not None and front.kind == "obstacle":
                sensor = self.sensors.setdefault(robot.id, ObstacleSensor(0.05, 3.0))
                if sensor.sighted(front.name, self.t):
                    self.reported.append((robot.id, front.name))

        if self.t >= self._next_state:
            self._next_state = self.t + STATE_PERIOD
            self._mail = [serialize(r.traffic_state()) for r in self.robots.values()]

        self._test_contacts()

    def _test_contacts(self):
        robots = self.in_street()
        prints = {r.id: self.footprint(r) for r in robots}
        for i, r in enumerate(robots):
            p = self.actual[r.id]
            self.max_held = max(self.max_held, len(r.navigator.traffic.held))
            for kind, name, poly in self.static:
                if abs(poly[0][0] - p.x) < 1.8 and abs(poly[0][1] - p.y) < 1.8 \
                        and overlap(prints[r.id], poly):
                    self.contacts.append(f"{r.id}-{name} t={self.t:.0f}")
            for q in robots[i + 1:]:
                both = r.navigator.traffic.held & q.navigator.traffic.held
                if both:
                    self.shared.append(f"{r.id},{q.id}: {both} t={self.t:.0f}")
                o = self.actual[q.id]
                self.min_gap = min(self.min_gap, math.hypot(p.x - o.x, p.y - o.y))
                if overlap(prints[r.id], prints[q.id]):
                    self.contacts.append(f"{r.id}-{q.id} t={self.t:.0f}")
