from collections import deque
import math

from dcs_world.communication.messages import (
    CivilianMessage,
    GroundRobotStateMessage,
    InvestigationFinishMessage,
    InvestigationProgressMessage,
    InvestigationResponseMessage,
    InvestigationResponseStatus,
    InvestigationTaskMessage,
)
from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry.pose import Pose
from dcs_world.geometry.position import Position
from dcs_world.geometry.twist import Twist
from dcs_world.world import Map

from .ground_robot_config import GroundRobotConfig
from .navigation.road_map import RoadMap
from .navigation.road_navigator import FrontHit, RoadNavigator
from .robot import Robot
from .utils.deployment_state import DeploymentState
from .utils.robot_status import RobotStatus
from .utils.task_status import TaskStatus


class GroundRobot(Robot):
    """A ground robot that drives to buildings and clears them.

    Unlike the drone it does not integrate its own pose: run() gets the pose
    measured in the simulation and sets `velocity` (forward speed and turn
    rate), which the simulation turns into wheel speeds.

    While clearing a building the robot is `hidden`: the simulation removes
    it from view and from the sensors. It appears again where it disappeared.
    """

    ROBOT_TYPE = "GroundRobot"

    # The robot is dropped onto the road when deployed. It has settled once
    # it has been upright and not moving vertically for this long.
    SETTLE_TIME = 0.5       # s
    SETTLE_SPEED = 0.02     # m/s
    SETTLE_TILT = 0.15      # rad

    PROGRESS_PERIOD = 0.5   # s between progress messages

    def __init__(
        self,
        id: str | None = None,
        init_pose: Pose | None = None,
        init_soc: float = 100.0,
        base_location: Pose | None = None,
        config: GroundRobotConfig | None = None,
        world_map: Map | None = None,
    ) -> None:
        """Initialize the ground robot with its initial state and configuration.

        Args:
            id (str | None, optional): Unique identifier for the robot.
                Defaults to None, which means a unique ID will be generated.
            init_pose (Pose | None, optional): Initial pose of the robot.
                Defaults to None, which means the robot will be initialized at the origin.
            init_soc (float, optional): Initial state of charge as a
                percentage between 0 and 100. Defaults to 100.0.
            base_location (Pose | None, optional): The deployment point. Only
                x and y matter: it can be above the road.
            config (GroundRobotConfig | None, optional): Robot configuration.
                Defaults to config/ground_robot_config.yaml.
            world_map (Map | None, optional): The map with the roads. Defaults
                to the one generated from config/map_config.yaml.

        Raises:
            TypeError: If a numeric parameter has an invalid type or config
                is not a RobotConfig instance.
            ValueError: If the initial battery charge is outside the range
                [0, 100] or the configuration is invalid.
        """
        if config is None:
            config = ConfigLoader.load(
                "ground_robot_config.yaml", GroundRobotConfig
            )

        super().__init__(
            id=id,
            init_pose=init_pose,
            init_soc=init_soc,
            base_location=base_location,
            config=config,
        )

        if world_map is None:
            world_map = Map()
            world_map.generate_map()

        self.navigator = RoadNavigator(self.id, RoadMap(world_map), config)

        self.return_completed: bool = False

        self._home: tuple[tuple[float, float], Position] | None = None
        self._task: InvestigationTaskMessage | None = None
        self._inside: bool = False
        self._work: float = 0.0
        self._last_completed: str | None = None

        self._settled: bool = True
        self._settle_timer: float = 0.0
        self._progress_timer: float = 0.0

        self._responses: deque[InvestigationResponseMessage] = deque()
        self._progress: deque[InvestigationProgressMessage] = deque()
        self._civilians: deque[CivilianMessage] = deque()

    # * ========================================================
    # * PROPERTIES
    # * ========================================================

    @property
    def hidden(self) -> bool:
        """In a building (or waiting to come out): not in the street."""
        return self.navigator.hidden

    @property
    def current_task_id(self) -> str | None:
        return self._task.task_id if self._task is not None else None

    @property
    def _home_node(self) -> Position:
        """The intersection at the deployment point."""

        home = (self.base_location.x, self.base_location.y)

        if self._home is None or self._home[0] != home:
            self._home = (home, self.navigator.roads.nearest_node(*home))

        return self._home[1]

    @property
    def distance_to_base(self) -> float:
        """Road distance home. The height of the base does not matter."""

        distance = self.navigator.distance_to(self._home_node, self._pose)

        if distance is not None:
            return distance

        return (
            abs(self._pose.x - self.base_location.x)
            + abs(self._pose.y - self.base_location.y)
        )

    # * ========================================================
    # * OUTGOING MESSAGES (each returned once)
    # * ========================================================

    @staticmethod
    def _pop(messages: deque):
        return messages.popleft() if messages else None

    def consume_investigation_response(
        self,
    ) -> InvestigationResponseMessage | None:
        return self._pop(self._responses)

    def consume_progress(self) -> InvestigationProgressMessage | None:
        return self._pop(self._progress)

    def consume_civilians(self) -> CivilianMessage | None:
        """The civilians found in a building, once it is cleared. The
        timestamp is set by the publisher."""
        return self._pop(self._civilians)

    def consume_discovered_obstacles(self) -> list[str]:
        """Map IDs of obstacles found with the front sensor since last time."""

        discovered = self.navigator.discovered
        self.navigator.discovered = []
        return discovered

    def traffic_state(self) -> GroundRobotStateMessage:
        navigator = self.navigator

        return GroundRobotStateMessage(
            id=self.id,
            held=sorted(navigator.traffic.held),
            want=sorted(navigator.traffic.want),
            route=navigator.route_ahead,
            site=navigator.site.id if navigator.site is not None else "",
            at_site=navigator.at_site,
            urgent=navigator.traffic.urgent,
            clearing=navigator.traffic.clearing,
            push=list(navigator.traffic.push),
        )

    # * ========================================================
    # * INCOMING MESSAGES
    # * ========================================================

    def on_peer_state(self, msg: GroundRobotStateMessage) -> None:
        self.navigator.traffic.on_peer(msg)

    def add_known_obstacles(self, obstacle_ids: list[str]) -> None:
        for obstacle_id in obstacle_ids:
            self.navigator.add_obstacle(obstacle_id)

    def _rejection_reason(self) -> str | None:
        if self.deployment_state != DeploymentState.DEPLOYED:
            return f"Robot is {self.deployment_state.name}."

        if self.status != RobotStatus.IDLE:
            return f"Robot is {self.status.name}."

        if self.should_return_to_base:
            return (
                f"Battery too low ({self.soc:.1f}%, "
                f"{self.required_return_battery:.1f}% required to return)."
            )

        return None

    def assign_investigation(
        self, request: InvestigationTaskMessage
    ) -> InvestigationResponseMessage:
        """Accept or reject a building to clear."""

        self.add_known_obstacles(request.obstacles)

        reason = self._rejection_reason()
        roads = self.navigator.roads

        if reason is None and (
            roads.map.get_building_by_id(request.building_id) is None
        ):
            reason = f"Unknown building '{request.building_id}'."

        if reason is not None:
            return InvestigationResponseMessage(
                request.task_id, self.id,
                InvestigationResponseStatus.REJECTED, reason,
            )

        self._start(request)

        return InvestigationResponseMessage(
            request.task_id, self.id, InvestigationResponseStatus.ACCEPTED
        )

    def finish_investigation(self, msg: InvestigationFinishMessage) -> None:
        """The building is cleared (or this robot is not needed): go to the
        next building, or home."""

        if self._task is None or msg.task_id != self._task.task_id:
            # Repeated because the answer got lost.
            if msg.task_id == self._last_completed:
                self._responses.append(InvestigationResponseMessage(
                    msg.task_id, self.id, InvestigationResponseStatus.COMPLETED
                ))
            return

        if msg.cleared and self._inside:
            building = self.navigator.roads.map.get_building_by_id(
                self._task.building_id
            )
            self._civilians.append(CivilianMessage(
                timestamp=0.0,
                id=self.id,
                building_position=building.position,
                n_civilians=building.poi_status.n_civ,
            ))

        self._report_work()
        self._respond(InvestigationResponseStatus.COMPLETED)
        self._last_completed = msg.task_id
        self._inside = False

        if msg.next_task is not None:
            self.add_known_obstacles(msg.next_task.obstacles)
            self._start(msg.next_task)
            self._respond(InvestigationResponseStatus.ACCEPTED)
            return

        self._task = None
        self.task_status = TaskStatus.COMPLETED
        self._go_home()

    # * ========================================================
    # * TASK STATE
    # * ========================================================

    def _start(self, task: InvestigationTaskMessage) -> None:
        self._task = task
        self._inside = False
        self._work = 0.0
        self.status = RobotStatus.EXECUTING
        self.task_status = TaskStatus.INVESTIGATING
        self.navigator.go_to_building(task.building_id)

    def _respond(
        self,
        status: InvestigationResponseStatus,
        reason: str = "",
        unreachable: bool = False,
    ) -> None:
        self._responses.append(InvestigationResponseMessage(
            self._task.task_id, self.id, status, reason, unreachable
        ))

    def _report_work(self) -> None:
        if self._work > 0.0:
            self._progress.append(InvestigationProgressMessage(
                self._task.task_id, self.id, self._work
            ))

    def _fail(self, reason: str, unreachable: bool = False) -> None:
        """Give up the task. The work done so far still counts."""

        self._report_work()
        self._respond(
            InvestigationResponseStatus.FAILED, reason, unreachable
        )
        self._task = None
        self._inside = False
        self.task_status = TaskStatus.FAILED

    def _go_home(self) -> None:
        self.status = RobotStatus.RETURNING
        self.navigator.go_to_node(self._home_node)

    # * ========================================================
    # * LIFECYCLE
    # * ========================================================

    def activate(self) -> None:
        """The base deployed the robot: it is dropped onto the road at the
        deployment point. A robot still charging stops charging."""

        self.deployment_state = DeploymentState.DEPLOYED
        self.return_completed = False
        self._settled = False
        self._settle_timer = 0.0

        if self.status == RobotStatus.CHARGING:
            self.status = RobotStatus.IDLE

        self.navigator.place(self._pose)

    def stop_for_storage(self) -> None:
        """Abort any active task because the robot is being stored."""

        if self._task is not None:
            self._fail("Task interrupted: robot was stored.")

        if self.status in (RobotStatus.EXECUTING, RobotStatus.RETURNING):
            self.status = RobotStatus.IDLE

        self.deployment_state = DeploymentState.STORED
        self.return_completed = False
        self.navigator.clear()
        self._stop()

    def run_stored(self, dt: float) -> None:
        """One cycle while stored: charge until full."""

        if self.status == RobotStatus.ERROR:
            return

        if self.soc < 100.0:
            self.status = RobotStatus.CHARGING
            self.charge_battery(dt)

        if self.soc >= 100.0:
            self.status = RobotStatus.IDLE

    def _stop(self) -> None:
        self._velocity = Twist(
            linear=(0.0, 0.0, 0.0), angular=(0.0, 0.0, 0.0)
        )

    # * ========================================================
    # * MAIN CONTROL LOOP
    # * ========================================================

    def _has_settled(self, dt: float, dz: float) -> bool:
        if self._settled:
            return True

        still = (
            abs(dz) <= self.SETTLE_SPEED * dt
            and abs(self._pose.orientation.x) <= self.SETTLE_TILT
            and abs(self._pose.orientation.y) <= self.SETTLE_TILT
        )
        self._settle_timer = self._settle_timer + dt if still else 0.0

        if self._settle_timer < self.SETTLE_TIME:
            return False

        self._settled = True
        # It may have moved a little when it landed. Keep the goal.
        goal = self.navigator.goal
        self.navigator.place(self._pose)
        if goal is not None:
            self.navigator.goal = goal
        return True

    def run(
        self,
        dt: float,
        pose: Pose,
        front: FrontHit | None = None,
    ) -> None:
        """One control cycle: take the measured pose and set the velocity."""

        last = self._pose
        self._pose = pose.copy()
        self._stop()

        if not self._has_settled(dt, pose.z - last.z):
            return

        if not self.hidden:
            self.deplete_battery(math.hypot(pose.x - last.x, pose.y - last.y))

        if self.status == RobotStatus.EXECUTING and self.should_return_to_base:
            self._fail("Task interrupted: returning to base due to low battery.")
            self._go_home()

        if self.status == RobotStatus.CHARGING:
            self.run_stored(dt)
            return

        velocity = self.navigator.step(self._pose, dt, front)

        if not self.hidden:
            self._velocity = velocity

        if self.status == RobotStatus.EXECUTING:
            self._investigate(dt)
        elif self.status == RobotStatus.RETURNING:
            self._return()

    def _investigate(self, dt: float) -> None:
        navigator = self.navigator

        if navigator.failure is not None:
            self._fail(*navigator.failure)
            self._go_home()
            return

        if not navigator.arrived:
            return

        if not self._inside:
            self._inside = True
            self._progress_timer = 0.0
            navigator.hide()
            self._stop()
            return

        self._work += dt
        self.soc = max(
            0.0,
            self.soc - self.config.charge_use_rate_per_second_idling * dt,
        )

        self._progress_timer += dt
        if self._progress_timer >= self.PROGRESS_PERIOD:
            self._progress_timer = 0.0
            self._report_work()

    def _return(self) -> None:
        # There is nowhere else to go, so keep trying.
        self.navigator.failure = None

        if self.navigator.arrived:
            self._stop()
            self.status = RobotStatus.CHARGING
            self.return_completed = True
