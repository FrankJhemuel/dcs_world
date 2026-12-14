"""Headless flight harness for testing drone navigation without CoppeliaSim.

Flies a `dcs_world.robot.drone.Drone` through a 2D world of axis-aligned
boxes (buildings, walls) using a sensor model close to the real drone:

- 4 horizontal rays (front, left, back, right in the body frame), range 1 m,
  returning the hit point and the surface normal, like the proximity sensors;
- nothing is seen above the roofs (z > 2.0 m);
- other drones are seen by the side rays only within SIDE_BAND in height
  (the real side sensors are thin fans); `sense_vertical` models the
  upward and downward sensors (prox_up, prox_below) seeing other drones;
- detection at 10 Hz with a 0.5 s memory and 0.1 m merging of repeated
  points, matching `detect_objects` in `coppelia/drone.py`.

Used by the scenario scripts in this folder. Not collected by pytest.
"""

import builtins
import math
from dataclasses import dataclass

from dcs_world.communication.messages import ExplorationTaskMessage
from dcs_world.geometry import Pose, Vector3
from dcs_world.robot.drone import Drone
from dcs_world.robot.navigation.navigation_controller import ObstaclePoint
from dcs_world.robot.utils import DeploymentState

SENSOR_RANGE = 1.0        # m
ROOF_HEIGHT = 2.0         # m, building_height in map_config.yaml
FLIGHT_ALTITUDE = 1.0     # m
DETECTION_PERIOD = 0.1    # s, as in coppelia/drone.py
OBSTACLE_MEMORY = 0.5     # s, as in coppelia/drone.py
MERGE_DISTANCE = 0.1      # m, as in coppelia/drone.py

SIDE_BAND = 0.3           # m: side rays see a drone this close in height
DRONE_HALF_HEIGHT = 0.05  # m: body above/below the drone's centre
UP_REACH = 0.6            # m, prox_up
DOWN_REACH = 1.0          # m, prox_below
VERTICAL_RADIUS = 0.25    # m: how far off-centre prox_up/prox_below see a drone


def box(cx, cy, w=1.0, h=1.0):
    """Axis-aligned box (x0, y0, x1, y1) centered at (cx, cy)."""
    return (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)


def map_boxes(world_map):
    """Boxes for the buildings of a generated dcs_world Map (1 x 1 m)."""
    return [box(b.position.x, b.position.y) for b in world_map.buildings]


def ray_box(ox, oy, dx, dy, b):
    """Return (distance, face normal) of the first hit of a ray on a box, or None."""
    x0, y0, x1, y1 = b
    t0, t1, normal = 0.0, SENSOR_RANGE, None

    for axis, (o, d, lo, hi) in enumerate(((ox, dx, x0, x1), (oy, dy, y0, y1))):
        if abs(d) < 1e-12:
            if not lo <= o <= hi:
                return None
        else:
            a, c = (lo - o) / d, (hi - o) / d
            enter = min(a, c)
            if enter > t0:
                t0 = enter
                sign = -1.0 if d > 0 else 1.0
                normal = (sign, 0.0) if axis == 0 else (0.0, sign)
            t1 = min(t1, max(a, c))

    return (t0, normal) if t0 <= t1 and normal is not None else None


def sense(drone, boxes, blockers=()):
    """One sensor reading: hits of the 4 body-frame rays, plus nearby blockers."""
    p = drone.pose
    out = []

    if p.z > ROOF_HEIGHT:
        boxes = []  # above the roofs nothing is at sensor height

    for k in range(4):
        angle = p.yaw + k * math.pi / 2
        dx, dy = math.cos(angle), math.sin(angle)
        hits = [h for b in boxes if (h := ray_box(p.x, p.y, dx, dy, b)) is not None]

        if hits:
            t, n = min(hits)
            out.append(ObstaclePoint(
                Vector3(p.x + dx * t, p.y + dy * t, p.z),
                Vector3(n[0], n[1], 0.0),
            ))

    # Point obstacles such as another drone hovering in place (no normal).
    for bx, by, bz in blockers:
        if math.hypot(bx - p.x, by - p.y) < SENSOR_RANGE and abs(bz - p.z) < SIDE_BAND:
            out.append(ObstaclePoint(Vector3(bx, by, bz)))

    return out


def sense_vertical(drone, blockers):
    """(above_distance, below_distance) to other drones, like prox_up and
    prox_below; None when nothing is in reach. Distances are body to body."""
    p = drone.pose
    above = below = None

    for bx, by, bz in blockers:
        if math.hypot(bx - p.x, by - p.y) > VERTICAL_RADIUS:
            continue

        gap = abs(bz - p.z) - 2 * DRONE_HALF_HEIGHT

        if bz > p.z and gap <= UP_REACH:
            above = gap if above is None else min(above, gap)
        elif bz <= p.z and gap <= DOWN_REACH:
            below = gap if below is None else min(below, gap)

    return above, below


def inside_building(pose, boxes):
    return pose.z < ROOF_HEIGHT and any(
        b[0] < pose.x < b[2] and b[1] < pose.y < b[3] for b in boxes
    )


@dataclass
class FlightResult:
    name: str
    status: str            # COMPLETED, FAILED or TIMEOUT
    time: float            # s of simulated time
    climbs: int            # number of vertical escapes
    max_z: float
    hit_building: bool

    @property
    def ok(self) -> bool:
        return self.status == "COMPLETED" and not self.hit_building

    def __str__(self) -> str:
        return (
            f"{self.name:32s} {self.status:9s} t={self.time:7.1f}s "
            f"climbs={self.climbs} max_z={self.max_z:.2f} "
            f"hit_building={self.hit_building}"
        )


def fly(name, start, targets, boxes, blockers=(), t_max=900.0, dt=0.05, on_climb=None):
    """Fly one exploration task through the given waypoints.

    Args:
        name: Label for the result.
        start: (x, y) start position, also the drone's base.
        targets: Waypoints [(x, y), ...] in visiting order.
        boxes: Buildings/walls as (x0, y0, x1, y1).
        blockers: Point obstacles [(x, y, z), ...] (e.g. a hovering drone).
        t_max: Simulated time limit in seconds.
        dt: Control step in seconds.
        on_climb: Optional callback(drone, waypoint_index) called when an
            escape starts, for diagnostics.
    """
    start_pose = Pose.from_coordinates(*start, FLIGHT_ALTITUDE, 0)
    drone = Drone(id="d", init_pose=start_pose, base_location=start_pose)
    drone.deployment_state = DeploymentState.DEPLOYED
    drone.assign_exploration(ExplorationTaskMessage(
        "task",
        [Pose.from_coordinates(x, y, FLIGHT_ALTITUDE, 0) for x, y in targets],
    ))

    memory, next_detection = [], 0.0
    climbs, max_z, hit, previous_phase = 0, FLIGHT_ALTITUDE, False, None
    t = 0.0

    while t < t_max:
        if t >= next_detection:
            memory = [(ts, o) for ts, o in memory if t - ts <= OBSTACLE_MEMORY]
            for o in sense(drone, boxes, blockers):
                memory = [
                    (ts, m) for ts, m in memory
                    if (m.position - o.position).magnitude > MERGE_DISTANCE
                ] + [(t, o)]
            next_detection += DETECTION_PERIOD

        drone.run(dt, [o for _, o in memory])
        t += dt

        max_z = max(max_z, drone.pose.z)
        hit |= inside_building(drone.pose, boxes)

        if drone._escape_phase == "climb" and previous_phase is None:
            climbs += 1
            if on_climb is not None:
                on_climb(drone, len(targets) - drone.remaining_targets - 1)
        previous_phase = drone._escape_phase

        response = drone.consume_exploration_response()
        if response is not None:
            return FlightResult(name, response.status.name, t, climbs, max_z, hit)

    return FlightResult(name, "TIMEOUT", t, climbs, max_z, hit)


def silence_drone_logs():
    """Hide the drone's "[Drone] ..." prints so results stay readable."""
    original = builtins.print

    def filtered(*args, **kwargs):
        if args and str(args[0]).startswith("[Drone]"):
            return
        original(*args, **kwargs)

    builtins.print = filtered
