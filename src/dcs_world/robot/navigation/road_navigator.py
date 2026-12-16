"""Drive a ground robot along the roads, from intersection to intersection.

The goal is an intersection (home) or a side of a building (Site). Routes
come from A* (RoadMap) and are worked out again at every intersection, so
they always use the obstacles known by then.

- At an intersection the robot turns on the spot towards the next road, so
  the front sensor looks down it, and asks for the road and the intersection
  at its end (RoadTraffic). It drives once it has both. It keeps the
  intersection behind it until it has arrived, so it can always reverse.
- An obstacle on the road ahead: reverse to the last intersection and plan
  again.
- Two robots head-on: the one with the higher number steps aside to an
  intersection the other doesn't need, and waits there until it has passed.
- A jam (waiting for JAM_TIMEOUTS x claim_timeout, or no closer to the goal
  for STALL_TIME): one robot goes first, and the others clear its route. A
  robot that can't get off it has the robots in its way move up.
- Any other road a robot holds for longer than claim_timeout: plan around it.
- At a building the robot drives to the middle of the street and turns to
  the wall. The owner then hides it (hide()) and later calls leave().

Pure: step() gets the pose and the front sensor and returns the velocity.
"""

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum, auto

from dcs_world.communication.messages import GroundRobotStateMessage
from dcs_world.geometry import Pose, Position, Twist
from dcs_world.robot.ground_robot_config import GroundRobotConfig

from .road_map import RoadMap, Site, node_key, road_key
from .road_traffic import RoadTraffic, rank


@dataclass
class FrontHit:
    """What the front sensor sees. kind: obstacle (name is its map ID),
    building, robot or other. point is in world coordinates."""

    kind: str
    distance: float
    name: str = ""
    point: Position | None = None


@dataclass
class _Leg:
    """A straight drive. end_node is None when it ends at a site."""

    start: Position
    end: Position
    end_node: Position | None
    road: tuple[Position, Position] | None

    @property
    def length(self) -> float:
        return math.hypot(self.end.x - self.start.x, self.end.y - self.start.y)

    @property
    def heading(self) -> float:
        return math.atan2(self.end.y - self.start.y, self.end.x - self.start.x)


class _Mode(Enum):
    AT_NODE = auto()    # deciding, or nothing to do
    TURN = auto()       # on the spot, towards the leg
    DRIVE = auto()
    REVERSE = auto()    # back to the leg's start
    FACE = auto()       # at the site, turning to the wall
    AT_SITE = auto()    # arrived at the site
    LEAVE = auto()      # at the site, getting the road to leave


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class RoadNavigator:

    POSITION_TOLERANCE = 0.03   # m
    HEADING_TOLERANCE = 0.06    # rad; the drive corrects the rest
    LOOK_AHEAD = 0.4            # m, how gently it returns to the centre line
    MIN_SPEED = 0.05            # m/s, enough to keep moving
    # rad/s, turning on the spot. Below about 0.3 the wheels can't overcome
    # the friction of the ground: the robot stands still just before it faces
    # the road, until it counts as stuck.
    MIN_TURN = 0.45
    TURN_SLOWDOWN = 3.0         # 1/s, turn rate per rad still to turn
    SLOWDOWN = 2.0              # 1/s, speed per metre still to drive
    LOOK_TIME = 0.3             # s standing still after a turn, to look
    STOP_DISTANCE = 0.3         # m to another robot or something unknown
    MAX_STUCK = 3
    RETRY_PERIOD = 5.0          # s between tries when there is no route
    MAX_YIELD = 60.0            # s a robot that stepped aside waits at most
    # A jam: waiting this many claim_timeouts for a road, or this long (s)
    # without getting closer to the goal (stepping aside again and again).
    JAM_TIMEOUTS = 3.0
    STALL_TIME = 90.0

    def __init__(self, robot_id: str, roads: RoadMap,
                 config: GroundRobotConfig):
        self.roads = roads
        self.config = config
        self.traffic = RoadTraffic(robot_id)

        self.now = 0.0
        self.node: Position | None = None   # last intersection
        self.goal: Position | str | None = None   # node, or a building ID
        self.site: Site | None = None
        self.mode = _Mode.AT_NODE
        self.hidden = False

        # Set once when the goal can't be reached: (reason, unreachable).
        self.failure: tuple[str, bool] | None = None

        # Obstacle IDs found with the front sensor, for the owner to report.
        self.discovered: list[str] = []

        self._leg: _Leg | None = None
        self._route: list[str] = []         # still to pass, after the leg
        self._retreat: list[Position] = []  # intersections, stepping aside
        # While stepping aside: the other robot, the intersection it has to
        # pass, and when to stop waiting for it.
        self._yield_to: tuple[str, str, float] | None = None
        self._look_since: float | None = None
        self._pause_until = 0.0
        self._blocked_since: float | None = None
        self._leave_end: Position | None = None
        self._stuck_count = 0
        # The closest it has been to the goal (m), and when.
        self._closest: tuple[float, float] | None = None
        self._reset_stuck()

    # * ========================================================
    # * COMMANDS
    # * ========================================================

    def place(self, pose: Pose) -> None:
        """Start from the deployment point (the nearest intersection)."""

        self._end_claim()
        self.node = self.roads.nearest_node(pose.x, pose.y)
        self.traffic.hold_only({node_key(self.node)})
        self.goal = self.site = self._leg = self.failure = None
        self._retreat = []
        self._yield_to = None
        self._route = []
        self.mode = _Mode.AT_NODE
        self.hidden = False
        self._stuck_count = 0
        self._reset_stuck()

        if self._offset(pose, self.node) > self.POSITION_TOLERANCE:
            self._leg = _Leg(
                Position(pose.x, pose.y), self.node, self.node, None
            )
            self._set_mode(_Mode.TURN)

    def clear(self) -> None:
        """Stored: no goal, and nothing held."""

        self._end_claim()
        self.goal = self.site = self._leg = self.failure = None
        self._retreat = []
        self._yield_to = None
        self._route = []
        self.mode = _Mode.AT_NODE
        self.hidden = False
        self.traffic.hold_only(set())

    def go_to_building(self, building_id: str) -> None:
        self._set_goal(building_id)

    def go_to_node(self, node: Position) -> None:
        self._set_goal(node)

    def _end_claim(self) -> None:
        """A new start: this robot doesn't go first any more."""

        self.traffic.urgent = 0
        self.traffic.push = []
        self._closest = None

    def _set_goal(self, goal: Position | str) -> None:
        self._end_claim()
        self.goal = goal
        self.failure = None
        self._stuck_count = 0

        at_site = self.mode in (_Mode.FACE, _Mode.AT_SITE, _Mode.LEAVE) or (
            self.mode == _Mode.TURN and self._leaving()
        )

        if at_site:
            self._leave_end = None
            self._set_mode(_Mode.LEAVE)
            return

        if self._leaving():
            return   # already on its way to an intersection

        self.site = None

        if self.mode == _Mode.DRIVE and self._leg.end_node is None:
            self._set_mode(_Mode.REVERSE)   # on its way to the old site
        elif self.mode == _Mode.TURN and self._leg.road is not None:
            self._give_up_leg()

    def hide(self) -> None:
        """The robot has gone into the building: the street is free."""

        self.hidden = True
        self._end_claim()
        self.traffic.hold_only(set())

    @property
    def arrived(self) -> bool:
        if self.goal is None:
            return False
        if isinstance(self.goal, str):
            return self.mode == _Mode.AT_SITE
        return self.mode == _Mode.AT_NODE and self.node == self.goal

    @property
    def at_site(self) -> bool:
        return self.mode in (_Mode.FACE, _Mode.AT_SITE, _Mode.LEAVE)

    def add_obstacle(self, obstacle_id: str) -> None:
        """An obstacle became known. Routes are planned again at the next
        intersection; a robot on the blocked road goes back right away."""

        if not self.roads.add_obstacle(obstacle_id):
            return

        self._check_leg()

    def distance_to(self, goal: Position, pose: Pose) -> float | None:
        """Road distance (m) from the robot to an intersection."""

        if self.node is None:
            return None

        if self.site is not None and (self.at_site or self._leaving()):
            starts = self.site.ends
        elif self._leg is not None and self.mode == _Mode.DRIVE \
                and self._leg.end_node is not None:
            starts = (self._leg.end_node,)
        else:
            starts = (self.node,)

        lengths = [
            length + self._offset(pose, start)
            for start in starts
            if (length := self.roads.length(start, goal)) is not None
        ]

        return min(lengths, default=None)

    # * ========================================================
    # * CONTROL STEP
    # * ========================================================

    def step(self, pose: Pose, dt: float,
             front: FrontHit | None = None) -> Twist:
        self.now += dt
        self.traffic.now = self.now
        self.traffic.clearing = (
            bool(self._retreat) and self.traffic.first() is not None
        )
        if self.mode != _Mode.AT_NODE:
            self.traffic.push = []

        if front is not None and not self.hidden:
            self._look(front)

        if self.mode == _Mode.AT_NODE:
            self._at_node()
            return self._twist()

        if self.mode == _Mode.AT_SITE:
            return self._twist()

        if self.mode == _Mode.LEAVE:
            self._leave()
            return self._twist()

        if self.mode == _Mode.FACE:
            velocity = self._turn(pose, self.site.heading)
            if velocity is None:
                self._set_mode(_Mode.AT_SITE)
        elif self.mode == _Mode.TURN:
            velocity = self._turn_to_leg(pose)
        elif self.mode == _Mode.DRIVE:
            velocity = self._drive(pose, front)
        else:
            velocity = self._reverse(pose)

        velocity = velocity or self._twist()
        self._detect_stuck(pose, velocity)
        return velocity

    # ------------------------------------------------------
    # DECIDING
    # ------------------------------------------------------

    def _at_node(self) -> None:
        """Choose the next leg."""

        if self.goal is None or self.failure or self.now < self._pause_until:
            return

        if self.arrived:
            self._end_claim()
            return

        self._check_progress()
        first = self.traffic.first()

        if first is None:
            self.traffic.push = []
        elif not self._make_room(first):
            return

        if self._retreat:
            target = self._retreat[0]
            if self.roads.is_blocked(self.node, target):
                self._retreat = []
            else:
                self._route = []
                self._start_leg(self._road_leg(self.node, target))
            return

        if self._yielding():
            return

        leg = self._next_leg()

        if leg is not None:
            # Stay off the route of the robot that goes first.
            if first is None or not (
                self._resources(leg).intersection(first.route)
            ):
                self._start_leg(leg)
            return

        self.traffic.urgent = 0

        if isinstance(self.goal, str):
            # Sides taken by robots may come free, but then those robots are
            # clearing it: this one is not needed.
            self.failure = ("No free side of the building is reachable.", True)
            return

        self._pause_until = self.now + self.RETRY_PERIOD

    def _next_leg(self, avoid_traffic: bool = False) -> _Leg | None:
        avoid = None

        if avoid_traffic:
            taken = self.traffic.taken()

            def avoid(a: Position, b: Position) -> bool:
                return road_key(a, b) in taken or node_key(b) in taken

        if not isinstance(self.goal, str):
            path = self.roads.route(self.node, self.goal, avoid)
            if path is None or len(path) < 2:
                return None
            self._set_route(path)
            return self._road_leg(path[0], path[1])

        best = None

        for site in self.roads.open_sites(self.goal):
            if self.traffic.site_taken(site.id, at_site=False):
                continue
            if avoid_traffic and road_key(*site.ends) in taken:
                continue

            for end in site.ends:
                path = self.roads.route(self.node, end, avoid)
                if path is None:
                    continue
                length = self.roads.path_length(path)
                if best is None or length < best[0]:
                    best = (length, site, path)

        if best is None:
            return None

        _, self.site, path = best
        self._set_route(path, self.site)

        if len(path) > 1:
            return self._road_leg(path[0], path[1])

        return _Leg(self.node, self.site.point, None, self.site.ends)

    def _set_route(self, path: list[Position], site: Site | None = None) -> None:
        """Note what is left to pass after the first leg of the path."""

        self._route = [
            key
            for a, b in zip(path[1:], path[2:])
            for key in (road_key(a, b), node_key(b))
        ]
        if site is not None and len(path) > 1:
            self._route.append(road_key(*site.ends))

    @property
    def route_ahead(self) -> list[str]:
        """Roads and intersections this robot still has to pass."""

        # Between two roads: the others must stay off the route meanwhile.
        if self.traffic.urgent and self._leg is None and not self.hidden:
            return list(self._route)

        if self.hidden or self._leg is None or self.mode not in (
            _Mode.TURN, _Mode.DRIVE
        ):
            return []

        return sorted(self._leg_resources()) + self._route

    @staticmethod
    def _road_leg(a: Position, b: Position) -> _Leg:
        return _Leg(a, b, b, (a, b))

    def _start_leg(self, leg: _Leg) -> None:
        self._leg = leg
        self._look_since = None
        self._set_mode(_Mode.TURN)

    @staticmethod
    def _resources(leg: _Leg) -> set[str]:
        resources = set()
        if leg.road is not None:
            resources.add(road_key(*leg.road))
        if leg.end_node is not None:
            resources.add(node_key(leg.end_node))
        return resources

    def _leg_resources(self) -> set[str]:
        return self._resources(self._leg)

    def _leaving(self) -> bool:
        """Whether the current leg starts at a site."""
        return (
            self._leg is not None and self.site is not None
            and self._leg.start is self.site.point
        )

    def _wait_for_road(self) -> None:
        """Another robot has the road or intersection this one needs."""

        waited = self.traffic.waiting(self.now)
        here = node_key(self.node)
        first = self.traffic.first()

        if first is not None and not self._retreat and (
            here in first.route
            or self._leg_resources().intersection(first.route)
            or self.traffic.pushed_by(here)
        ):
            self._give_up_leg()     # make room, or wait off its route
            return

        if self.traffic.is_first or waited < self.traffic.SETTLE:
            return

        if (
            first is None and not self._retreat
            and waited > self.JAM_TIMEOUTS * self.config.claim_timeout
        ):
            self.traffic.urgent = 1
            return

        if self._retreat:
            # Can't step aside this way; decide again.
            if waited > self.config.claim_timeout:
                self._retreat = []
                self._set_mode(_Mode.AT_NODE)
            return

        # Head-on: the other robot has to come through here. The one with
        # the higher rank number clears the way; if it can't, the other does.
        for peer in self.traffic.blockers():
            if here not in peer.route:
                continue

            goes_first = rank(self.traffic.id) < rank(peer.id)

            if goes_first and waited < 2 * self.config.claim_timeout:
                return

            if self._step_aside(peer.id):
                return

        if waited < self.config.claim_timeout:
            return

        leg = self._next_leg(avoid_traffic=True)

        if leg is not None:
            self._start_leg(leg)

    # ------------------------------------------------------
    # JAMS
    # ------------------------------------------------------

    def _check_progress(self) -> None:
        """Ask to go first after STALL_TIME without getting closer."""

        if isinstance(self.goal, str):
            left = self.roads.distance_to_building(self.node, self.goal)
        else:
            left = self.roads.length(self.node, self.goal)

        if left is None:
            return

        if self._closest is None or left < self._closest[0] - 0.1:
            self._closest = (left, self.now)
        elif self.traffic.first() is not None:
            # Waiting for the robot that goes first doesn't count.
            self._closest = (self._closest[0], self.now)
        elif self.now - self._closest[1] > self.STALL_TIME:
            self.traffic.urgent = max(1, self.traffic.urgent)

    def _make_room(self, first: GroundRobotStateMessage) -> bool:
        """Get off the route of the robot that goes first, or move up for one
        that can't. False if this robot has to wait here for now."""

        self._yield_to = None
        self._retreat = []
        self.traffic.push = []

        here = node_key(self.node)
        occupied = self.traffic.occupied()
        keep_clear = set(first.route)
        push = self.traffic.pushed_by(here)

        if push:
            up = push[push.index(here) + 1]

            for neighbour in self._open_neighbors(self.node):
                if node_key(neighbour) == up:
                    if occupied & {up, road_key(self.node, neighbour)}:
                        return False    # that robot moves up first
                    self._retreat = [neighbour]
                    return True

            # An obstacle only this robot knows of: find another way.
            keep_clear.update(push)

        if here not in keep_clear:
            return True

        self._route = []
        path = self._way_out(keep_clear, occupied, occupied)

        if path is not None:
            self._retreat = path[1:]
            return True

        path = self._way_out(keep_clear, occupied, set(first.held))

        if path is not None:
            self.traffic.push = [node_key(node) for node in path]
            return False

        # The only way out is past the first robot: it has to make room.
        self.traffic.urgent = first.urgent + 1
        return True

    def _open_neighbors(self, node: Position) -> list[Position]:
        return [
            neighbour
            for neighbour in self.roads.map.road_network.get_neighbors(node)
            if not self.roads.is_blocked(node, neighbour)
        ]

    def _way_out(self, keep_clear: set[str], occupied: set[str],
                 closed: set[str]) -> list[Position] | None:
        """Way to the nearest free intersection outside keep_clear, without
        using anything that is closed."""

        found = {node_key(self.node): [self.node]}
        queue = deque([self.node])

        while queue:
            node = queue.popleft()
            path = found[node_key(node)]

            if node_key(node) not in keep_clear | occupied:
                return path

            for neighbour in self._open_neighbors(node):
                key = node_key(neighbour)

                if key not in found and not (
                    closed & {key, road_key(node, neighbour)}
                ):
                    found[key] = path + [neighbour]
                    queue.append(neighbour)

        return None

    def _step_aside(self, peer_id: str) -> bool:
        """Drive to the nearest intersection the other robot does not need,
        and wait there until it has passed."""

        taken = self.traffic.taken()
        found = {node_key(self.node): [self.node]}
        queue = deque([self.node])

        while queue:
            node = queue.popleft()
            path = found[node_key(node)]

            if len(path) > 1 and not self.traffic.needed_by_peer(node_key(node)):
                self._yield_to = (
                    peer_id, node_key(self.node), self.now + self.MAX_YIELD
                )
                self._retreat = path[1:]
                self._give_up_leg()
                return True

            for neighbour in self.roads.map.road_network.get_neighbors(node):
                key = node_key(neighbour)
                road = road_key(node, neighbour)

                if (
                    key in found or key in taken or road in taken
                    or self.roads.is_blocked(node, neighbour)
                ):
                    continue

                found[key] = path + [neighbour]
                queue.append(neighbour)

        return False

    def _yielding(self) -> bool:
        """Whether to keep waiting for a robot to pass."""

        if self._yield_to is None:
            return False

        peer_id, place, until = self._yield_to

        if self.now < until and self.traffic.needed_by_peer(place, peer_id):
            # Its route changed and it now has to come through here.
            if self.traffic.needed_by_peer(node_key(self.node), peer_id):
                self._step_aside(peer_id)
            return True

        self._yield_to = None
        return False

    # ------------------------------------------------------
    # LEAVING A BUILDING
    # ------------------------------------------------------

    def _leave(self) -> None:
        """Get the street and one of its intersections, then appear."""

        if self.goal is None:
            return

        if isinstance(self.goal, str):
            def cost(end):
                return self.roads.distance_to_building(end, self.goal)
        else:
            def cost(end):
                return self.roads.length(end, self.goal)

        ends = sorted(
            self.site.ends,
            key=lambda end: math.inf if (c := cost(end)) is None else c,
        )

        if self._leave_end is None:
            self._leave_end = ends[0]

        granted = self.traffic.request(
            {road_key(*self.site.ends), node_key(self._leave_end)}, self.now
        )

        if granted:
            self.hidden = False
            self._route = []
            self._leg = _Leg(
                self.site.point, self._leave_end, self._leave_end,
                self.site.ends,
            )
            self._look_since = None
            self._set_mode(_Mode.TURN)

        elif self.traffic.waiting(self.now) > self.config.claim_timeout:
            self._leave_end = (
                ends[1] if self._leave_end == ends[0] else ends[0]
            )

    # ------------------------------------------------------
    # SENSOR
    # ------------------------------------------------------

    def _look(self, front: FrontHit) -> None:
        if front.kind != "obstacle":
            return

        if front.name not in self.roads.known:
            if self.roads.add_obstacle(front.name):
                self.discovered.append(front.name)
                self._check_leg()

    def _check_leg(self) -> None:
        """Give up the current road if it turned out to be blocked."""

        if (
            self._leg is None or self._leg.road is None or self._leaving()
            or not self.roads.is_blocked(*self._leg.road)
        ):
            return

        if self.mode == _Mode.DRIVE:
            self._set_mode(_Mode.REVERSE)
        elif self.mode == _Mode.TURN:
            self._give_up_leg()

    def _give_up_leg(self) -> None:
        """Still at the intersection: let go of the road ahead and decide
        again. Keeping it would block other robots for nothing."""

        self.traffic.hold_only({node_key(self.node)})
        self._set_mode(_Mode.AT_NODE)

    # ------------------------------------------------------
    # MOVING
    # ------------------------------------------------------

    @staticmethod
    def _offset(pose: Pose, point: Position) -> float:
        return math.hypot(pose.x - point.x, pose.y - point.y)

    @staticmethod
    def _twist(forward: float = 0.0, turn: float = 0.0) -> Twist:
        return Twist(linear=(forward, 0.0, 0.0), angular=(0.0, 0.0, turn))

    def _turn_rate(self, error: float) -> float:
        limit = self.config.max_turn_rate
        return max(-limit, min(limit, self.TURN_SLOWDOWN * error))

    def _turn(self, pose: Pose, heading: float) -> Twist | None:
        """Turn on the spot. None once facing the heading."""

        error = wrap(heading - pose.yaw)

        if abs(error) <= self.HEADING_TOLERANCE:
            return None

        rate = self._turn_rate(error)
        if abs(rate) < self.MIN_TURN:
            rate = math.copysign(self.MIN_TURN, error)
        return self._twist(turn=rate)

    def _turn_to_leg(self, pose: Pose) -> Twist | None:
        # Ask for the road while turning already.
        granted = self.traffic.request(self._leg_resources(), self.now)

        velocity = self._turn(pose, self._leg.heading)

        if velocity is not None and self._look_since is None:
            return velocity

        if self._look_since is None:
            self._look_since = self.now

        if self.now - self._look_since < self.LOOK_TIME:
            return None

        # Another robot took this side of the building in the meantime.
        if (
            self._leg.end_node is None
            and self.traffic.site_taken(self.site.id, at_site=False)
        ):
            self._give_up_leg()
            return None

        if granted:
            self._set_mode(_Mode.DRIVE)
        elif not self._leaving():
            self._wait_for_road()

        return None

    def _along(self, pose: Pose) -> tuple[float, float]:
        """Distance along the leg, and to the left of its line."""

        heading = self._leg.heading
        dx, dy = pose.x - self._leg.start.x, pose.y - self._leg.start.y

        return (
            dx * math.cos(heading) + dy * math.sin(heading),
            dy * math.cos(heading) - dx * math.sin(heading),
        )

    def _drive(self, pose: Pose, front: FrontHit | None) -> Twist | None:
        along, left = self._along(pose)
        remaining = self._leg.length - along

        if remaining <= self.POSITION_TOLERANCE:
            self._finish_leg()
            return None

        # Claims keep robots apart; this is the fallback, also for things
        # that are not on the map.
        if (
            front is not None
            and front.kind in ("robot", "other")
            and front.distance < min(self.STOP_DISTANCE, remaining)
        ):
            if self._blocked_since is None:
                self._blocked_since = self.now
            elif self.now - self._blocked_since > self.config.claim_timeout:
                self._blocked_since = None
                if front.kind == "other" and front.point is not None:
                    self.roads.add_position(front.point)
                self._set_mode(_Mode.REVERSE)
            return None

        self._blocked_since = None

        error = wrap(
            self._leg.heading - math.atan2(left, self.LOOK_AHEAD) - pose.yaw
        )
        turn = self._turn_rate(error)

        if abs(error) > 0.6:
            return self._twist(turn=turn)

        speed = max(self.MIN_SPEED, min(
            self.config.max_speed, self.SLOWDOWN * remaining
        ))
        return self._twist(speed * math.cos(error), turn)

    def _reverse(self, pose: Pose) -> Twist | None:
        along, left = self._along(pose)

        if along <= self.POSITION_TOLERANCE:
            leaving = self._leaving()
            self._leg = None
            if leaving:
                self._leave_end = None
                self._set_mode(_Mode.LEAVE)
            else:
                self.traffic.hold_only({node_key(self.node)})
                self._set_mode(_Mode.AT_NODE)
            return None

        error = wrap(
            self._leg.heading + math.atan2(left, self.LOOK_AHEAD) - pose.yaw
        )
        speed = max(self.MIN_SPEED, min(
            self.config.max_speed, self.SLOWDOWN * along
        ))
        return self._twist(-speed, self._turn_rate(error))

    def _finish_leg(self) -> None:
        self._stuck_count = 0

        if self._leg.end_node is None:
            self._set_mode(_Mode.FACE)
            return

        self.node = self._leg.end_node

        if self._retreat and self._retreat[0] == self.node:
            self._retreat.pop(0)

        self._leg = None
        self.site = None
        self.traffic.hold_only({node_key(self.node)})
        self._set_mode(_Mode.AT_NODE)

    def _set_mode(self, mode: _Mode) -> None:
        self.mode = mode
        self._blocked_since = None
        self._reset_stuck()

    # ------------------------------------------------------
    # STUCK
    # ------------------------------------------------------

    def _reset_stuck(self) -> None:
        self._anchor: tuple[float, float, float] | None = None
        self._anchor_time = 0.0

    def _detect_stuck(self, pose: Pose, velocity: Twist) -> None:
        moving = velocity.linear.x != 0.0 or velocity.angular.z != 0.0

        if (
            not moving
            or self._anchor is None
            or self._offset(pose, Position(*self._anchor[:2])) > 0.03
            or abs(wrap(pose.yaw - self._anchor[2])) > 0.1
        ):
            self._anchor = (pose.x, pose.y, pose.yaw)
            self._anchor_time = self.now
            return

        if self.now - self._anchor_time < self.config.stuck_time:
            return

        self._stuck_count += 1
        self._reset_stuck()

        if self._stuck_count > self.MAX_STUCK:
            self._stuck_count = 0
            self.failure = ("The robot is stuck.", False)

        if self.mode == _Mode.DRIVE:
            self._set_mode(_Mode.REVERSE)
        elif self.mode == _Mode.REVERSE:
            self._set_mode(_Mode.DRIVE)
