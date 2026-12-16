"""Investigations: ground robots clearing POI buildings, for Mission Control.

An investigation covers one or more buildings with at most n robots.

- Dividing the load: every building gets one robot first. Robots left over
  join the building with the longest estimated finish time. With more
  buildings than robots, the rest wait, and a robot that is done gets the
  waiting building it can reach soonest with its charge.
- Clearing: robots in the same building share the work. Each reports the time
  it has spent inside (simulation time). Once the sum reaches the building's
  clear time, all its robots are told to finish, with their next building if
  there is one.
- A robot that fails (low battery, stored, stuck) is replaced once one is
  eligible. Its work counts. If none is eligible the user is told once.

Pure: no I/O. Deployments and tasks go through a DeploymentQueue, finish
messages, storage requests and notices through callbacks.
"""

import uuid
from dataclasses import dataclass, field
from typing import Callable

from dcs_world.communication.messages import (
    InvestigationFinishMessage,
    InvestigationProgressMessage,
    InvestigationResponseMessage,
    InvestigationResponseStatus,
    InvestigationTaskMessage,
)
from dcs_world.robot.navigation.road_map import RoadMap
from dcs_world.robot.utils.deployment_state import DeploymentState
from dcs_world.robot.utils.robot_status import RobotStatus
from dcs_world.robot.utils.task_status import TaskStatus
from dcs_world.system.deployment_queue import DeploymentQueue
from dcs_world.system.mission_control import MissionControl
from dcs_world.system.model.robot_model import RobotModel


@dataclass
class Job:
    """One building of an investigation."""

    building_id: str
    clear_time: float
    work: dict[str, float] = field(default_factory=dict)     # per task ID
    robots: dict[str, str] = field(default_factory=dict)     # ID -> task ID
    max_robots: int = 4
    failures: int = 0           # in a row without any work done
    given_up: bool = False

    @property
    def done(self) -> float:
        return sum(self.work.values())

    @property
    def remaining(self) -> float:
        return max(0.0, self.clear_time - self.done)

    @property
    def progress(self) -> float:
        """0 to 1."""
        if self.clear_time <= 0:
            return 1.0
        return min(1.0, self.done / self.clear_time)


@dataclass
class Investigation:
    investigation_id: int
    n: int
    jobs: dict[str, Job] = field(default_factory=dict)       # open buildings
    cleared: list[str] = field(default_factory=list)
    given_up: list[str] = field(default_factory=list)
    short: bool = False         # the user was told no robot is available

    @property
    def owner(self) -> str:
        return f"investigation:{self.investigation_id}"

    def robots(self) -> list[str]:
        return [robot for job in self.jobs.values() for robot in job.robots]


@dataclass
class InvestigationOptions:
    """Robots for a set of buildings. eligible is sorted by charge, highest
    first; ineligible maps to (charge, charge needed)."""

    eligible: list[str]
    ineligible: dict[str, tuple[float, float]]
    unreachable: list[str]      # buildings
    max_robots: int


class InvestigationManager:

    STATUS_GRACE = 10.0     # s until a robot's status shows its new task
    FINISH_PERIOD = 2.0     # s between repeated finish messages
    MAX_FAILURES = 3

    def __init__(
        self,
        mission_control: MissionControl,
        queue: DeploymentQueue,
        finish: Callable[[str, InvestigationFinishMessage], None],
        store: Callable[[str], None],
        notify: Callable[[str], None] = print,
    ):
        self.mc = mission_control
        self.queue = queue
        self._finish_cb = finish
        self._store = store
        self._notify = notify
        self.config = mission_control.ground_robot_config
        self.roads = RoadMap(mission_control.map)

        self.investigations: dict[int, Investigation] = {}
        self._next_id = 1
        self._now = 0.0

        # Work done in buildings whose investigation was ended early.
        self._earlier_work: dict[str, float] = {}

        self._assigned_at: dict[str, float] = {}
        self._inside: set[str] = set()

        # Finish messages not answered yet, and when they were last sent.
        self._finishing: dict[str, tuple[InvestigationFinishMessage, float]] = {}

    # ======================================================
    # ESTIMATES
    # ======================================================

    def _sync_obstacles(self) -> None:
        for obstacle_id in list(self.mc.obstacles):
            self.roads.add_obstacle(obstacle_id)

    def _distance(self, robot: RobotModel, building_id: str) -> float | None:
        start = self.roads.nearest_node(robot.pose.x, robot.pose.y)
        return self.roads.distance_to_building(start, building_id)

    def _distance_home(self, robot: RobotModel, building_id: str) -> float | None:
        home = robot.base_location or robot.pose
        return self.roads.distance_to_building(
            self.roads.nearest_node(home.x, home.y), building_id
        )

    def required_soc(self, robot: RobotModel, job: Job) -> float | None:
        """Charge (%) to drive there, clear the building alone and drive home.
        None if there is no known route."""

        there = self._distance(robot, job.building_id)
        back = self._distance_home(robot, job.building_id)

        if there is None or back is None:
            return None

        return (
            (there + back) * self.config.charge_use_rate_per_meter
            * self.config.route_margin
            + job.remaining * self.config.charge_use_rate_per_second_idling
            + self.config.battery_reserve
        )

    def travel_time(self, robot: RobotModel, building_id: str) -> float:
        distance = self._distance(robot, building_id)
        if distance is None:
            return float("inf")
        return distance / self.config.max_speed * self.config.route_margin

    # ======================================================
    # OPTIONS
    # ======================================================

    def busy(self) -> set[str]:
        return {
            robot_id
            for investigation in self.investigations.values()
            for robot_id in investigation.robots()
        } | set(self._finishing)

    def candidates(self) -> dict[str, RobotModel]:
        reserved = self.busy() | self.queue.queued()

        return {
            robot_id: robot
            for robot_id, robot in self.mc.ground_candidates().items()
            if robot_id not in reserved
        }

    def job_of_building(self, building_id: str) -> Job | None:
        for investigation in self.investigations.values():
            if building_id in investigation.jobs:
                return investigation.jobs[building_id]
        return None

    def job_of_robot(self, robot_id: str) -> Job | None:
        for investigation in self.investigations.values():
            for job in investigation.jobs.values():
                if robot_id in job.robots:
                    return job
        return None

    def progress(self, building_id: str) -> float:
        job = self.job_of_building(building_id) or self._new_job(building_id)
        return job.progress

    def _new_job(self, building_id: str) -> Job:
        building = self.mc.map.get_building_by_id(building_id)

        if building is None:
            raise ValueError(f"No building found with ID '{building_id}'.")

        job = Job(building_id, building.poi_status.clear_time)
        job.max_robots = len(self.roads.open_sites(building_id))

        if building_id in self._earlier_work:
            job.work["earlier"] = self._earlier_work[building_id]

        return job

    def options(self, building_ids: list[str]) -> InvestigationOptions:
        """Which robots have the charge for at least one of the buildings,
        and how many can be sent (at most one per open side)."""

        self._sync_obstacles()

        jobs = [
            self.job_of_building(building_id) or self._new_job(building_id)
            for building_id in building_ids
        ]
        candidates = self.candidates()
        eligible, ineligible = [], {}

        for robot_id, robot in sorted(
            candidates.items(), key=lambda item: -item[1].soc
        ):
            needed = [
                soc for job in jobs
                if (soc := self.required_soc(robot, job)) is not None
            ]
            if not needed:
                continue
            if robot.soc >= min(needed):
                eligible.append(robot_id)
            else:
                ineligible[robot_id] = (robot.soc, min(needed))

        unreachable = [
            job.building_id for job in jobs
            if candidates and all(
                self.required_soc(robot, job) is None
                for robot in candidates.values()
            )
        ]
        room = sum(
            job.max_robots - len(job.robots) for job in jobs
            if job.building_id not in unreachable
        )

        return InvestigationOptions(
            eligible, ineligible, unreachable, min(len(eligible), max(0, room))
        )

    # ======================================================
    # INVESTIGATIONS
    # ======================================================

    def create(self, building_ids: list[str], n: int) -> Investigation:
        """Start an investigation of the buildings with n robots.

        Only buildings without an investigation; see add_robots for others.
        """

        self._sync_obstacles()
        building_ids = list(dict.fromkeys(building_ids))

        if not building_ids:
            raise ValueError("At least one building is needed.")

        if n < 1:
            raise ValueError("At least one robot is needed.")

        for building_id in building_ids:
            if building_id in self.mc.cleared:
                raise ValueError(f"{building_id} is already cleared.")
            if self.job_of_building(building_id) is not None:
                raise ValueError(f"{building_id} is already being investigated.")

        investigation = Investigation(self._next_id, n, {
            building_id: self._new_job(building_id)
            for building_id in building_ids
        })
        self.investigations[self._next_id] = investigation
        self._next_id += 1

        self._staff(investigation, send_all=True)

        return investigation

    def add_robots(self, building_id: str, n: int) -> Investigation:
        """Send n more robots to a building being investigated."""

        self._sync_obstacles()

        for investigation in self.investigations.values():
            job = investigation.jobs.get(building_id)

            if job is None:
                continue

            sent = 0
            while sent < n and len(job.robots) < job.max_robots:
                robot_id = self._pick(job)
                if robot_id is None:
                    break
                self._send(investigation, job, robot_id)
                sent += 1

            investigation.n += sent
            if sent < n:
                self._notify(
                    f"[MissionControl] Only {sent} of {n} robots could be "
                    f"sent to {building_id}."
                )
            return investigation

        raise ValueError(f"{building_id} is not being investigated.")

    def end(self, investigation_id: int) -> None:
        """Call all robots home. Work done so far is kept."""

        investigation = self.investigations.get(investigation_id)

        if investigation is None:
            raise ValueError(f"No investigation {investigation_id}.")

        for job in investigation.jobs.values():
            self._earlier_work[job.building_id] = job.done
            for robot_id, task_id in list(job.robots.items()):
                self._finish(robot_id, task_id, None, cleared=False)

        del self.investigations[investigation_id]

    def blocks_pad(self, robot: RobotModel) -> bool:
        """A robot inside a building is not in the street."""
        return robot.id not in self._inside

    # ======================================================
    # MESSAGES AND TICK
    # ======================================================

    def on_progress(self, msg: InvestigationProgressMessage) -> None:
        for investigation in self.investigations.values():
            for job in investigation.jobs.values():
                if job.robots.get(msg.id) == msg.task_id:
                    self._inside.add(msg.id)
                elif msg.task_id not in job.work:
                    continue
                job.work[msg.task_id] = max(
                    msg.work, job.work.get(msg.task_id, 0.0)
                )
                job.failures = 0
                return

    def on_response(self, msg: InvestigationResponseMessage) -> None:
        if msg.status == InvestigationResponseStatus.ACCEPTED:
            return

        finishing = self._finishing.get(msg.id)

        if finishing is not None and finishing[0].task_id == msg.task_id:
            del self._finishing[msg.id]
            self._inside.discard(msg.id)

            next_task = finishing[0].next_task
            if (
                msg.status != InvestigationResponseStatus.COMPLETED
                and next_task is not None
            ):
                # It failed just before, so it never got the next building.
                self._drop(msg.id, next_task.task_id)
            return

        job = self._drop(msg.id, msg.task_id)

        if msg.status == InvestigationResponseStatus.REJECTED:
            robot = self.mc.get_ground_robot(msg.id)
            if (
                robot is not None
                and robot.status == RobotStatus.IDLE
                and robot.deployment_state == DeploymentState.DEPLOYED
            ):
                self._store(msg.id)

        if job is None:
            return

        if msg.unreachable:
            job.max_robots = len(job.robots)
            job.given_up = not job.robots
        else:
            job.failures += 1
            job.given_up = (
                job.failures >= self.MAX_FAILURES and not job.robots
            )

    def tick(self, now: float) -> None:
        self._now = now
        self._sync_obstacles()

        for robot_id, (msg, sent) in list(self._finishing.items()):
            robot = self.mc.get_ground_robot(robot_id)

            if robot is None or (
                robot.deployment_state == DeploymentState.STORED
            ):
                del self._finishing[robot_id]
            elif now - sent >= self.FINISH_PERIOD:
                self._finishing[robot_id] = (msg, now)
                self._finish_cb(robot_id, msg)

        for investigation in list(self.investigations.values()):
            self._update(investigation)

    # ======================================================
    # INTERNALS
    # ======================================================

    def _update(self, investigation: Investigation) -> None:
        for job in investigation.jobs.values():
            for robot_id, task_id in list(job.robots.items()):
                if not self._holds(robot_id):
                    self._drop(robot_id, task_id)

        for job in list(investigation.jobs.values()):
            if job.remaining <= 0.0:
                self._clear(investigation, job)
            elif job.given_up:
                del investigation.jobs[job.building_id]
                self._earlier_work[job.building_id] = job.done
                investigation.given_up.append(job.building_id)
                self._notify(
                    f"[MissionControl] Investigation "
                    f"{investigation.investigation_id}: {job.building_id} "
                    f"can't be reached and is skipped."
                )

        if investigation.jobs:
            self._staff(investigation)
            return

        del self.investigations[investigation.investigation_id]
        self._notify(
            f"[MissionControl] Investigation "
            f"{investigation.investigation_id} finished: "
            f"{len(investigation.cleared)} cleared, "
            f"{len(investigation.given_up)} skipped."
        )

    def _holds(self, robot_id: str) -> bool:
        """Whether the robot still works on its building (or is about to)."""

        robot = self.mc.get_ground_robot(robot_id)

        if robot is None or robot.status == RobotStatus.ERROR:
            return False

        if robot_id in self.queue.queued():
            self._assigned_at[robot_id] = self._now
            return True

        if (
            robot.status == RobotStatus.EXECUTING
            and robot.task_status == TaskStatus.INVESTIGATING
        ):
            return True

        since = self._assigned_at.setdefault(robot_id, self._now)
        return self._now - since < self.STATUS_GRACE

    def _drop(self, robot_id: str, task_id: str) -> Job | None:
        for investigation in self.investigations.values():
            for job in investigation.jobs.values():
                if job.robots.get(robot_id) == task_id:
                    del job.robots[robot_id]
                    self._inside.discard(robot_id)
                    return job
        return None

    def _task(self, job: Job) -> InvestigationTaskMessage:
        return InvestigationTaskMessage(
            task_id=uuid.uuid4().hex,
            building_id=job.building_id,
            obstacles=sorted(self.mc.obstacles),
        )

    def _send(self, investigation: Investigation, job: Job,
              robot_id: str) -> None:
        task = self._task(job)
        job.robots[robot_id] = task.task_id
        self._assigned_at[robot_id] = self._now
        self.queue.add(robot_id, task, investigation.owner)

    def _finish(self, robot_id: str, task_id: str,
                next_task: InvestigationTaskMessage | None,
                cleared: bool = True) -> None:
        # Not deployed yet: it has no task to finish.
        if self.queue.cancel_drone(robot_id):
            return

        msg = InvestigationFinishMessage(task_id, robot_id, cleared, next_task)
        self._finishing[robot_id] = (msg, self._now)
        self._assigned_at[robot_id] = self._now
        self._finish_cb(robot_id, msg)

    def _clear(self, investigation: Investigation, job: Job) -> None:
        """The building is cleared: its robots go to the next one or home."""

        del investigation.jobs[job.building_id]
        investigation.cleared.append(job.building_id)
        self.mc.cleared.add(job.building_id)
        self._earlier_work.pop(job.building_id, None)
        self._notify(f"[MissionControl] {job.building_id} is cleared.")

        for robot_id, task_id in list(job.robots.items()):
            robot = self.mc.get_ground_robot(robot_id)
            queued = robot_id in self.queue.queued()
            next_job = self._soonest(
                robot, self._waiting(investigation)
            ) if robot is not None else None

            if next_job is None:
                self._finish(robot_id, task_id, None)
            elif queued:
                self._send(investigation, next_job, robot_id)
            else:
                task = self._task(next_job)
                next_job.robots[robot_id] = task.task_id
                self._finish(robot_id, task_id, task)

    def _waiting(self, investigation: Investigation) -> list[Job]:
        return [
            job for job in investigation.jobs.values()
            if not job.robots and not job.given_up and job.remaining > 0.0
        ]

    def _affordable(self, robot: RobotModel, job: Job) -> bool:
        needed = self.required_soc(robot, job)
        return needed is not None and robot.soc >= needed

    def _soonest(self, robot: RobotModel, jobs: list[Job]) -> Job | None:
        """The building the robot can reach soonest with its charge."""

        return min(
            (job for job in jobs if self._affordable(robot, job)),
            key=lambda job: self.travel_time(robot, job.building_id),
            default=None,
        )

    def _pick(self, job: Job) -> str | None:
        """The free robot with the most charge that can do the job."""

        robot = max(
            (r for r in self.candidates().values() if self._affordable(r, job)),
            key=lambda r: r.soc,
            default=None,
        )
        return robot.id if robot is not None else None

    def _finish_time(self, job: Job, extra: RobotModel | None = None) -> float:
        """Estimated time (s) until the job is done, with one more robot."""

        robots = [self.mc.get_ground_robot(r) for r in job.robots]
        if extra is not None:
            robots.append(extra)
        arrivals = sorted(
            0.0 if r.id in self._inside
            else self.travel_time(r, job.building_id)
            for r in robots if r is not None
        )
        if not arrivals:
            return float("inf")

        remaining, time = job.remaining, arrivals[0]
        for k, _ in enumerate(arrivals, start=1):
            until = arrivals[k] if k < len(arrivals) else float("inf")
            if remaining <= k * (until - time):
                return time + remaining / k
            remaining -= k * (until - time)
            time = until
        return time

    def _staff(self, investigation: Investigation, send_all: bool = False) -> None:
        """Send free robots, up to the number the user chose.

        Buildings without a robot first. A robot beyond that joins the one
        that takes longest; send_all sends it even if it would arrive too
        late to help, because the user asked for that many.
        """

        while len(investigation.robots()) < investigation.n:
            waiting = self._waiting(investigation)

            if waiting:
                robot = max(
                    (r for r in self.candidates().values()
                     if any(self._affordable(r, job) for job in waiting)),
                    key=lambda r: r.soc,
                    default=None,
                )

                if robot is None:
                    self._no_robot(investigation, waiting)
                    return

                self._send(investigation, self._soonest(robot, waiting), robot.id)
                investigation.short = False
                continue

            jobs = sorted(
                (job for job in investigation.jobs.values()
                 if len(job.robots) < job.max_robots),
                key=self._finish_time,
                reverse=True,
            )

            for job in jobs:
                robot_id = self._pick(job)
                if robot_id is None:
                    continue
                robot = self.mc.get_ground_robot(robot_id)
                if not send_all and (
                    self._finish_time(job, robot)
                    > self._finish_time(job) - 5.0
                ):
                    continue
                self._send(investigation, job, robot_id)
                break
            else:
                return

    def _no_robot(self, investigation: Investigation, waiting: list[Job]) -> None:
        # Only worth a notice if nobody is working: otherwise the waiting
        # buildings get a robot when one is done.
        if investigation.short or investigation.robots():
            return

        investigation.short = True
        self._notify(
            f"[MissionControl] Investigation "
            f"{investigation.investigation_id}: no robot available for "
            f"{', '.join(job.building_id for job in waiting)}; waiting for "
            f"one with enough charge."
        )
