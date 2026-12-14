"""Geometry of a formation sweep, shared by the drones and Mission Control.

The drones use it to work out their own rows during a sweep. Mission Control
uses it to estimate, before the mission, how much battery a sweep with a given
number of drones needs.

Layout:
- Rows are the intersection rows (y = row * spacing) inside the area, sorted
  by y. Columns are the intersection x-values inside the area.
- With n active members, a strip is the next n rows. The member of rank s
  (its position in the sorted member list) sweeps row strip_start + s.
- Strips alternate direction (snake order): even strips run from the lowest
  to the highest column, odd strips back. Between strips every member moves
  up the same edge street, so the members never cross.
- A last strip with fewer rows than members goes to the highest ranks. The
  members left without a row are then the ones nearest the start, and fly
  home without crossing the members still sweeping.
"""

import math
import re

from dcs_world.geometry import Pose
from dcs_world.world.map import MapConfig

# Intersections closer than this outside the area still count as inside, so
# an area given exactly on the grid lines includes its edge streets.
GRID_EPSILON = 1e-6

Area = tuple[float, float, float, float]  # x_min, x_max, y_min, y_max


def sort_members(member_ids: list[str]) -> list[str]:
    """Sort drone IDs in natural order (drone_2 before drone_10).

    Every member must rank the formation the same way, so this is the only
    ordering used for slots.
    """

    def key(member_id: str):
        match = re.search(r"(\d+)$", member_id)
        number = int(match.group(1)) if match else -1
        return (member_id[: match.start()] if match else member_id, number, member_id)

    return sorted(set(member_ids), key=key)


def _grid_values(low: float, high: float, count: int, spacing: float) -> list[float]:
    return [
        index * spacing
        for index in range(count + 1)
        if low - GRID_EPSILON <= index * spacing <= high + GRID_EPSILON
    ]


def area_rows(area: Area, map_config: MapConfig) -> list[float]:
    """y-values of the intersection rows inside the area, ascending."""

    _, _, y_min, y_max = area
    return _grid_values(y_min, y_max, map_config.rows, map_config.spacing)


def area_columns(area: Area, map_config: MapConfig) -> list[float]:
    """x-values of the intersection columns inside the area, ascending."""

    x_min, x_max, _, _ = area
    return _grid_values(x_min, x_max, map_config.cols, map_config.spacing)


def strip_row(strip_start: int, n: int, rank: int, total_rows: int) -> int | None:
    """Row index swept by the member of the given rank, or None if none."""

    remaining = total_rows - strip_start
    offset = max(0, n - remaining)  # partial last strip: top ranks sweep

    if rank < offset:
        return None

    row_index = strip_start + rank - offset

    return row_index if row_index < total_rows else None


def row_waypoints(
    row_y: float,
    columns: list[float],
    strip_index: int,
    altitude: float,
) -> list[Pose]:
    """Waypoints of one row, in sweep order for the given strip (snake)."""

    ordered = columns if strip_index % 2 == 0 else list(reversed(columns))
    yaw = 0.0 if strip_index % 2 == 0 else math.pi

    return [
        Pose.from_coordinates(x=x, y=row_y, z=altitude, yaw=yaw)
        for x in ordered
    ]


def slot_route(
    area: Area,
    n: int,
    slot: int,
    map_config: MapConfig,
    altitude: float,
) -> list[Pose]:
    """Full route of one slot when all n members stay to the end."""

    rows = area_rows(area, map_config)
    columns = area_columns(area, map_config)

    route: list[Pose] = []
    strip = 0

    for start in range(0, len(rows), n):
        row_index = strip_row(start, n, slot, len(rows))

        if row_index is None:
            break

        route.extend(row_waypoints(rows[row_index], columns, strip, altitude))
        strip += 1

    return route


def start_point(
    area: Area,
    members: list[str],
    member_id: str,
    map_config: MapConfig,
) -> tuple[float, float]:
    """Where a member starts the sweep: the first waypoint of its first row."""

    order = sort_members(members)
    rows = area_rows(area, map_config)
    columns = area_columns(area, map_config)

    row_index = strip_row(0, len(order), order.index(member_id), len(rows))

    if row_index is None:
        raise ValueError(f"{member_id} has no row in the first strip.")

    return columns[0], rows[row_index]


def deployment_order(
    area: Area,
    members: list[str],
    pad_xy: tuple[float, float],
    map_config: MapConfig,
) -> list[str]:
    """Order in which to deploy the members from the deployment point (pad).

    Farthest start first. Early members wait at their start until everyone
    has arrived (assembly), so a member waiting on or next to the pad would
    be in the way of the drones deployed after it. Deployed this way, each
    member's start is nearer the pad than those already waiting, and the
    member whose start is the pad itself is deployed last. Ties go to the
    higher rank.
    """

    order = sort_members(members)

    def distance(member_id: str) -> float:
        x, y = start_point(area, order, member_id, map_config)
        return abs(x - pad_xy[0]) + abs(y - pad_xy[1])

    return sorted(
        order,
        key=lambda member_id: (-distance(member_id), -order.index(member_id)),
    )


def route_length(
    start_xy: tuple[float, float],
    route: list[Pose],
    home_xy: tuple[float, float],
) -> float:
    """Length of start → route → home along the streets, in metres.

    Legs are measured as Manhattan distances: a drone follows the street grid
    around the buildings, so a diagonal leg (to the first row, home from the
    last) is about that long. Legs along a row or an edge street are
    straight, so for them this is the exact length.
    """

    points = [start_xy, *((pose.x, pose.y) for pose in route), home_xy]

    return sum(
        abs(b[0] - a[0]) + abs(b[1] - a[1])
        for a, b in zip(points, points[1:])
    )


def required_soc(
    start_xy: tuple[float, float],
    home_xy: tuple[float, float],
    area: Area,
    n: int,
    map_config: MapConfig,
    altitude: float,
    use_rate_per_meter: float,
    energy_margin: float,
    battery_reserve: float,
) -> float:
    """Estimated charge (%) a drone needs to fly a sweep with n members.

    The drone's slot is only known once the formation is set, so this is the
    worst slot: length x consumption x margin + reserve. A drone with this much
    charge should finish its rows and get home without triggering the
    low-battery return.
    """

    longest = max(
        route_length(start_xy, slot_route(area, n, slot, map_config, altitude), home_xy)
        for slot in range(n)
    )

    return longest * use_rate_per_meter * energy_margin + battery_reserve
