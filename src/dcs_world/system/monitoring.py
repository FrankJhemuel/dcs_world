"""Persistent monitoring missions, managed by Mission Control.

A monitoring mission covers an area with n stations (road intersections,
see MissionControl.monitoring_points). Each station is held by one drone
hovering at the station altitude. Mission Control keeps it covered without
the user's involvement:

- vacancy: a station without a drone (never staffed, or its drone failed,
  was stored or went home) gets the eligible drone with the most charge;
- relief: a drone's hover time left (its charge above what it needs to get
  home, at charge_use_rate_per_second_idling) is compared with how long a
  replacement takes to get there from the pad. When it is at most
  relief_factor x that + relief_margin, a replacement is sent;
- handover: the replacement waits above the station (the occupant is below
  it). Once it is there, the occupant is released: it leaves along the
  street, climbs and flies home, and the replacement descends once the
  space below has been clear for descend_clear_time;
- if no drone is available, the user is told once; the occupant stays
  until its battery forces it home. The user is told again once the
  station is covered.

Missions can be resized (the stations are recomputed for the same area and
the drones matched to them) and ended (every drone is released).

Pure: no I/O. Deployment and task messages go through a DeploymentQueue,
releases and notices through callbacks.
"""

import math
import uuid
from dataclasses import dataclass, field
from typing import Callable

from dcs_world.communication.messages import (
    MonitoringReleaseMessage,
    MonitoringResponseMessage,
    MonitoringResponseStatus,
    MonitoringTaskMessage,
)
from dcs_world.geometry.pose import Pose
from dcs_world.robot.monitoring_config import MonitoringConfig
from dcs_world.robot.utils.deployment_state import DeploymentState
from dcs_world.robot.utils.robot_status import RobotStatus
from dcs_world.robot.utils.task_status import TaskStatus
from dcs_world.system.deployment_queue import DeploymentQueue
from dcs_world.system.mission_control import MissionControl, SweepOption
from dcs_world.system.model.robot_model import RobotModel


@dataclass
class Station:
    point: Pose
    occupant: str | None = None    # holds the station, or is on its way
    incoming: str | None = None    # relief on its way while occupant holds
    short: bool = False            # the user was told no drone is available


@dataclass
class MonitoringMission:
    mission_id: int
    task_id: str
    area: tuple[float, float, float, float]
    stations: list[Station] = field(default_factory=list)

    @property
    def n(self) -> int:
        return len(self.stations)

    @property
    def owner(self) -> str:
        return f"monitoring:{self.mission_id}"

    def drones(self) -> list[str]:
        return [
            drone_id
            for station in self.stations
            for drone_id in (station.occupant, station.incoming)
            if drone_id is not None
        ]


class MonitoringManager:

    # Mission Control sees a replacement above the station when it is this
    # close (m, horizontal) to it and above the station altitude by at least
    # HANDOVER_HEIGHT.
    HANDOVER_RADIUS = 0.2
    HANDOVER_HEIGHT = 0.3

    # A drone sent a task, out of the deployment queue, still counts as
    # holding its station this long (s) before its status shows MONITORING.
    STATUS_GRACE = 10.0

    def __init__(
        self,
        mission_control: MissionControl,
        queue: DeploymentQueue,
        release: Callable[[str, MonitoringReleaseMessage], None],
        notify: Callable[[str], None] = print,
        config: MonitoringConfig | None = None,
    ):
        self.mc = mission_control
        self.queue = queue
        self._release_cb = release
        self._notify = notify
        self.config = config or MonitoringConfig()

        self.missions: dict[int, MonitoringMission] = {}
        self._next_id = 1
        self._now = 0.0

        # Drones seen monitoring (their status showed MONITORING since the
        # assignment), and when an assigned drone left the deployment queue.
        self._seen: set[str] = set()
        self._unqueued_at: dict[str, float] = {}

    # ======================================================
    # ENERGY
    # ======================================================

    def _hover_rate(self) -> float:
        return self.mc.drone_config.charge_use_rate_per_second_idling

    def _route_length(self, start: Pose, point: Pose) -> float:
        """Climb to the escape altitude, cross, descend (m)."""

        escape = self.mc.nav_config.escape_altitude

        return (
            max(0.0, escape - start.z)
            + math.hypot(point.x - start.x, point.y - start.y)
            + max(0.0, escape - point.z)
        )

    def required_soc(self, drone: RobotModel, point: Pose) -> float:
        """Charge (%) a drone needs to hold point for min_monitor_time.

        Its flight there and home over the roofs (with the leave step),
        x consumption x energy_margin + battery_reserve, plus the hovering.
        """

        home = drone.base_location or drone.pose
        there = self._route_length(drone.pose, point)
        back = self.config.leave_offset + self._route_length(point, home)

        return (
            (there + back)
            * self.mc.drone_config.charge_use_rate_per_meter
            * self.mc.formation_config.energy_margin
            + self.mc.drone_config.battery_reserve
            + self.config.min_monitor_time * self._hover_rate()
        )

    def hover_time_left(self, drone: RobotModel) -> float:
        """Seconds of hovering before the drone's own low-battery return
        (Drone.should_return_to_base)."""

        home = drone.base_location or drone.pose
        distance = math.dist(
            (drone.pose.x, drone.pose.y, drone.pose.z),
            (home.x, home.y, home.z),
        )
        config = self.mc.drone_config
        needed = (
            distance * config.charge_use_rate_per_meter
            * config.return_safety_factor
            + config.battery_reserve
        )

        return (drone.soc - needed) / max(self._hover_rate(), 1e-9)

    def relief_lead_time(self, occupant: RobotModel, point: Pose) -> float:
        """How long before the occupant must leave a replacement is sent."""

        pad = occupant.base_location or occupant.pose
        eta = (
            self._route_length(pad, point) / self.mc.drone_config.max_speed
            + self.config.deploy_overhead
        )

        return self.config.relief_factor * eta + self.config.relief_margin

    # ======================================================
    # CANDIDATES AND OPTIONS
    # ======================================================

    def busy(self) -> set[str]:
        return {
            drone_id
            for mission in self.missions.values()
            for drone_id in mission.drones()
        }

    def candidates(self) -> dict[str, RobotModel]:
        """Drones free for a station: like a sweep's, minus the ones that
        are already on a monitoring mission or queued for deployment."""

        reserved = self.busy() | self.queue.queued()

        return {
            drone_id: drone
            for drone_id, drone in self.mc.sweep_candidates().items()
            if drone_id not in reserved
        }

    def _pick(self, point: Pose) -> str | None:
        """The eligible free drone with the most charge, or None."""

        eligible = [
            drone
            for drone in self.candidates().values()
            if drone.soc >= self.required_soc(drone, point)
        ]

        if not eligible:
            return None

        return max(eligible, key=lambda drone: drone.soc).id

    def monitoring_options(
        self,
        area: tuple[float, float, float, float],
        keep: list[str] = (),
    ) -> list[SweepOption]:
        """Per number of stations, the charge needed (worst station and
        drone) and the eligible and ineligible drones.

        Drones in `keep` (a mission's own, when resizing it) are listed as
        eligible whatever their charge: they are already there and are
        relieved in time.
        """

        candidates = self.candidates()
        kept = {
            drone_id: self.mc.get_drone(drone_id)
            for drone_id in keep
            if self.mc.get_drone(drone_id) is not None
        }
        everyone = {**candidates, **kept}

        self.mc.validate_monitoring_area(area)

        n_intersections = sum(
            area[0] <= p.x <= area[1] and area[2] <= p.y <= area[3]
            for p in self.mc.map.road_network.get_intersections()
        )
        max_n = min(len(everyone), n_intersections)

        options = []

        for n in range(1, max_n + 1):
            points = self.mc.monitoring_points(area, n)

            if len(points) < n:
                continue

            requirements = {
                drone_id: max(self.required_soc(drone, p) for p in points)
                for drone_id, drone in candidates.items()
            }

            option = SweepOption(
                n=n,
                required_soc=max(requirements.values(), default=None),
            )
            option.eligible.extend(kept)

            for drone_id, drone in sorted(
                candidates.items(), key=lambda item: -item[1].soc
            ):
                if drone.soc >= requirements[drone_id]:
                    option.eligible.append(drone_id)
                else:
                    option.ineligible[drone_id] = (
                        drone.soc, requirements[drone_id],
                    )

            options.append(option)

        return options

    # ======================================================
    # MISSIONS
    # ======================================================

    def create(
        self,
        area: tuple[float, float, float, float],
        n: int,
    ) -> MonitoringMission:
        """Start a monitoring mission; tick() staffs its stations."""

        points = self.mc.monitoring_points(area, n)

        if len(points) < n:
            raise ValueError(
                f"The area has room for only {len(points)} monitoring points."
            )

        mission = MonitoringMission(
            mission_id=self._next_id,
            task_id=uuid.uuid4().hex,
            area=tuple(area),
            stations=[Station(point) for point in points],
        )
        self.missions[mission.mission_id] = mission
        self._next_id += 1

        self._staff(mission)

        return mission

    def resize(self, mission_id: int, n: int) -> None:
        """Cover the same area with n drones. n = 0 ends the mission.

        With fewer stations, the stations whose drone has the least charge
        are given up first (their drones go home). The remaining drones are
        matched to the new stations, closest pair first, and moved where
        needed; new stations are staffed from the free drones.
        """

        mission = self._mission(mission_id)

        if n <= 0:
            self.end(mission_id)
            return

        points = self.mc.monitoring_points(mission.area, n)

        if len(points) < n:
            raise ValueError(
                f"The area has room for only {len(points)} monitoring points."
            )

        stations = list(mission.stations)

        # Give up the stations with the least charge.
        if len(stations) > n:
            stations.sort(key=self._station_charge)
            for station in stations[: len(stations) - n]:
                self._release_station(mission, station)
            stations = stations[len(stations) - n:]

        # Closest pair first.
        pairs = sorted(
            (
                math.hypot(s.point.x - p.x, s.point.y - p.y), i, j
            )
            for i, s in enumerate(stations)
            for j, p in enumerate(points)
        )
        matched_station: dict[int, int] = {}
        used_points: set[int] = set()

        for _, i, j in pairs:
            if i in matched_station or j in used_points:
                continue
            matched_station[i] = j
            used_points.add(j)

        new_stations: list[Station] = []

        for i, station in enumerate(stations):
            point = points[matched_station[i]]
            moved = math.hypot(
                point.x - station.point.x, point.y - station.point.y
            ) > 1e-6
            station.point = point

            if moved:
                for drone_id in (station.occupant, station.incoming):
                    if drone_id is not None:
                        self._assign(mission, drone_id, point)

            new_stations.append(station)

        for j, point in enumerate(points):
            if j not in used_points:
                new_stations.append(Station(point))

        mission.stations = new_stations

        self._staff(mission)

    def end(self, mission_id: int) -> None:
        """Release every drone of the mission and forget it."""

        mission = self._mission(mission_id)

        for station in mission.stations:
            self._release_station(mission, station)

        self.queue.cancel(mission.owner)
        del self.missions[mission_id]

    def mission_of(self, drone_id: str) -> MonitoringMission | None:
        for mission in self.missions.values():
            if drone_id in mission.drones():
                return mission
        return None

    def on_station(self, drone_id: str, station: Station) -> bool:
        drone = self.mc.get_drone(drone_id)

        return (
            drone is not None
            and math.hypot(drone.pose.x - station.point.x,
                           drone.pose.y - station.point.y) <= self.HANDOVER_RADIUS
            and abs(drone.pose.z - station.point.z)
            <= self.mc.nav_config.altitude_tolerance * 2
        )

    # ======================================================
    # RESPONSES AND TICK
    # ======================================================

    def on_response(self, msg: MonitoringResponseMessage) -> None:
        """A drone rejected, failed or completed its task: it no longer
        holds its station."""

        if msg.status == MonitoringResponseStatus.ACCEPTED:
            return

        for mission in self.missions.values():
            if mission.task_id != msg.task_id:
                continue

            for station in mission.stations:
                if station.occupant == msg.id:
                    station.occupant = None
                if station.incoming == msg.id:
                    station.incoming = None

    def tick(self, now: float) -> None:
        self._now = now

        queued = self.queue.queued()
        for drone_id in self.busy():
            if drone_id in queued:
                self._unqueued_at.pop(drone_id, None)
            else:
                self._unqueued_at.setdefault(drone_id, now)

        for mission in list(self.missions.values()):
            self._staff(mission)

    # ======================================================
    # INTERNALS
    # ======================================================

    def _mission(self, mission_id: int) -> MonitoringMission:
        mission = self.missions.get(mission_id)
        if mission is None:
            raise ValueError(f"No monitoring task {mission_id}.")
        return mission

    def _station_charge(self, station: Station) -> float:
        drone_id = station.incoming or station.occupant
        drone = self.mc.get_drone(drone_id) if drone_id else None
        return drone.soc if drone is not None else -1.0

    def _holds(self, drone_id: str | None) -> bool:
        """Whether the drone still holds (or is on its way to) its station."""

        if drone_id is None:
            return False

        drone = self.mc.get_drone(drone_id)

        if drone is None or drone.status == RobotStatus.ERROR:
            return False

        if drone_id in self.queue.queued():
            return True

        if drone.task_status == TaskStatus.MONITORING:
            self._seen.add(drone_id)
            return drone.status == RobotStatus.EXECUTING

        if drone_id in self._seen:
            return False   # was monitoring, now not: it left

        # Task just sent; its status has not caught up yet.
        since = self._unqueued_at.get(drone_id)
        return since is None or self._now - since < self.STATUS_GRACE

    def _assign(self, mission: MonitoringMission, drone_id: str,
                point: Pose) -> None:
        self.queue.add(
            drone_id,
            MonitoringTaskMessage(task_id=mission.task_id, target=point.copy()),
            mission.owner,
        )

    def _send_new(self, mission: MonitoringMission, station: Station,
                  drone_id: str) -> None:
        self._seen.discard(drone_id)
        self._unqueued_at.pop(drone_id, None)
        self._assign(mission, drone_id, station.point)

    def _release(self, mission: MonitoringMission, drone_id: str) -> None:
        self._seen.discard(drone_id)
        self._unqueued_at.pop(drone_id, None)

        # Not deployed yet: taking it out of the queue is enough. A deployed
        # drone may already hold the task even if queued (a new station still
        # to be sent), so it is released too; a drone without the task
        # ignores the release.
        self.queue.cancel_drone(drone_id)

        drone = self.mc.get_drone(drone_id)

        if drone is None or drone.deployment_state != DeploymentState.DEPLOYED:
            return

        self._release_cb(
            drone_id,
            MonitoringReleaseMessage(task_id=mission.task_id, id=drone_id),
        )

    def _release_station(self, mission: MonitoringMission,
                         station: Station) -> None:
        for drone_id in (station.occupant, station.incoming):
            if drone_id is not None:
                self._release(mission, drone_id)
        station.occupant = None
        station.incoming = None

    def _label(self, mission: MonitoringMission, k: int) -> str:
        point = mission.stations[k].point
        return f"point {k + 1} ({point.x:.0f}, {point.y:.0f})"

    def _staff(self, mission: MonitoringMission) -> None:
        for k, station in enumerate(mission.stations):
            self._staff_station(mission, k, station)

    def _staff_station(self, mission: MonitoringMission, k: int,
                       station: Station) -> None:
        name = f"Monitoring task {mission.mission_id}"

        if station.incoming is not None and not self._holds(station.incoming):
            station.incoming = None

        if station.occupant is not None and not self._holds(station.occupant):
            station.occupant = None

        # Vacancy: the relief (if any) takes over, otherwise a new drone.
        if station.occupant is None:
            if station.incoming is not None:
                station.occupant, station.incoming = station.incoming, None
                return

            drone_id = self._pick(station.point)

            if drone_id is None:
                if not station.short:
                    station.short = True
                    self._notify(
                        f"[MissionControl] {name}: no drone available to "
                        f"cover {self._label(mission, k)}."
                    )
                return

            station.occupant = drone_id
            self._send_new(mission, station, drone_id)

            if station.short:
                station.short = False
                self._notify(
                    f"[MissionControl] {name}: {drone_id} sent to "
                    f"{self._label(mission, k)}."
                )
            return

        occupant = self.mc.get_drone(station.occupant)

        # Handover: the relief is above the station, release the occupant.
        if station.incoming is not None:
            relief = self.mc.get_drone(station.incoming)

            if (
                math.hypot(relief.pose.x - station.point.x,
                           relief.pose.y - station.point.y)
                <= self.HANDOVER_RADIUS
                and relief.pose.z >= station.point.z + self.HANDOVER_HEIGHT
            ):
                self._release(mission, station.occupant)
                station.occupant, station.incoming = station.incoming, None
            return

        # Relief due?
        if (
            self.hover_time_left(occupant)
            > self.relief_lead_time(occupant, station.point)
        ):
            return

        drone_id = self._pick(station.point)

        if drone_id is None:
            if not station.short:
                station.short = True
                self._notify(
                    f"[MissionControl] {name}: no drone available to relieve "
                    f"{station.occupant} at {self._label(mission, k)}; it "
                    f"stays until its battery runs low."
                )
            return

        station.incoming = drone_id
        self._send_new(mission, station, drone_id)

        if station.short:
            station.short = False
            self._notify(
                f"[MissionControl] {name}: {drone_id} sent to relieve "
                f"{station.occupant} at {self._label(mission, k)}."
            )
