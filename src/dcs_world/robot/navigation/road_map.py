"""Road routes for ground robots: A* around known obstacles, building sides.

Shared by the robots and Mission Control (charge and time estimates). Pure.
"""

import math
from dataclasses import dataclass
from typing import Callable

from dcs_world.geometry import Position
from dcs_world.robot.utils.path_planner import PathPlanner
from dcs_world.world import Map


@dataclass(frozen=True)
class Site:
    """The middle of a street beside a building, where a robot enters it."""

    id: str
    building_id: str
    ends: tuple[Position, Position]   # intersections at either end
    point: Position
    heading: float                    # towards the wall


def node_key(node: Position) -> str:
    return f"{node.x:g},{node.y:g}"


def road_key(a: Position, b: Position) -> str:
    """Name of the road between two intersections, in either direction."""
    return "|".join(sorted((node_key(a), node_key(b))))


class RoadMap:

    def __init__(self, world_map: Map):
        self.map = world_map
        self.planner = PathPlanner(world_map.road_network)
        self.known: set[str] = set()

        # Blocked roads and route lengths, worked out once per set of
        # obstacles: PathPlanner tests every obstacle for every road.
        self._blocked: set[str] = set()
        self._lengths: dict[tuple[str, str], float | None] = {}

    # ------------------------------------------------------
    # OBSTACLES
    # ------------------------------------------------------

    def add_obstacle(self, obstacle_id: str) -> bool:
        """Add a map obstacle by ID. True if it was not known yet."""

        if obstacle_id in self.known:
            return False

        obstacle = self.map.get_obstacle_by_id(obstacle_id)

        if obstacle is None:
            return False

        self.known.add(obstacle_id)
        self.add_position(obstacle.position)
        return True

    def add_position(self, position: Position) -> None:
        """Add something that is not on the map, at a sensed position."""

        self.planner.add_obstacle(position)
        self._lengths.clear()

        for a, neighbours in self.map.road_network.roads.items():
            for b in neighbours:
                if self.planner._is_between(
                    position, a, b, self.planner.tolerance
                ):
                    self._blocked.add(road_key(a, b))

    def is_blocked(self, a: Position, b: Position) -> bool:
        return road_key(a, b) in self._blocked

    # ------------------------------------------------------
    # ROUTES
    # ------------------------------------------------------

    def nearest_node(self, x: float, y: float) -> Position:
        return min(
            self.map.road_network.get_intersections(),
            key=lambda node: math.hypot(node.x - x, node.y - y),
        )

    def route(
        self,
        start: Position,
        goal: Position,
        avoid: Callable[[Position, Position], bool] | None = None,
    ) -> list[Position] | None:
        return self.planner.plan_path(start, goal, avoid)

    @staticmethod
    def path_length(path: list[Position]) -> float:
        return sum(PathPlanner.distance(a, b) for a, b in zip(path, path[1:]))

    def length(self, start: Position, goal: Position) -> float | None:
        """Route length (m), or None if there is no route."""

        key = (node_key(start), node_key(goal))

        if key not in self._lengths:
            path = self.route(start, goal)
            self._lengths[key] = (
                None if path is None else self.path_length(path)
            )

        return self._lengths[key]

    # ------------------------------------------------------
    # BUILDINGS
    # ------------------------------------------------------

    def sites(self, building_id: str) -> list[Site]:
        """The four sides of a building."""

        building = self.map.get_building_by_id(building_id)

        if building is None:
            raise ValueError(f"No building found with ID '{building_id}'.")

        x, y = building.position.x, building.position.y
        half = self.map.config.spacing / 2

        sw, se, ne, nw = (
            self.nearest_node(x + dx * half, y + dy * half)
            for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        )

        return [
            Site(
                id=f"{building_id}:{name}",
                building_id=building_id,
                ends=ends,
                point=Position(
                    (ends[0].x + ends[1].x) / 2, (ends[0].y + ends[1].y) / 2
                ),
                heading=heading,
            )
            for name, ends, heading in (
                ("south", (sw, se), math.pi / 2),
                ("east", (se, ne), math.pi),
                ("north", (ne, nw), -math.pi / 2),
                ("west", (nw, sw), 0.0),
            )
        ]

    def open_sites(self, building_id: str) -> list[Site]:
        """The sides not known to be blocked by an obstacle."""

        return [
            site for site in self.sites(building_id)
            if not self.is_blocked(*site.ends)
        ]

    def distance_to_building(
        self, start: Position, building_id: str
    ) -> float | None:
        """Route length to the closest open side, or None if unreachable."""

        half = self.map.config.spacing / 2
        lengths = [
            length + half
            for site in self.open_sites(building_id)
            for end in site.ends
            if (length := self.length(start, end)) is not None
        ]

        return min(lengths, default=None)
