from collections import deque
import math

from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry.pose import Pose
from dcs_world.communication.messages import (
    ExplorationTaskMessage,
    ExplorationResponseMessage,
    ExplorationResponseStatus,
    FormationMemberState,
    FormationStateMessage,
    FormationSweepTaskMessage,
    MonitoringTaskMessage,
    MonitoringResponseMessage,
    MonitoringResponseStatus,
)
from dcs_world.geometry.twist import Twist
from dcs_world.robot.utils.robot_status import RobotStatus
from dcs_world.robot.utils.deployment_state import DeploymentState

from .robot import Robot, RobotConfig
from .utils.task_status import TaskStatus
from .navigation.navigation_controller import NavigationController
from .formation import FINISHED, HOLD, FormationSweep
from .monitoring_config import MonitoringConfig
from dcs_world.world.map import MapConfig


# * ============================================================
# * DRONE
# * ============================================================

class Drone(Robot):
    ROBOT_TYPE = "Drone"

    def __init__(
        self,
        id: str | None = None,
        init_pose: Pose | None = None,
        init_soc: float = 100.0,
        base_location: Pose | None = None,
        config: RobotConfig | None = None,
    ):
        if config is None:
            _config = ConfigLoader.load(
                "drone_config.yaml",
                RobotConfig
            )
        else:
            _config = config

        super().__init__(
            id=id,
            init_pose=init_pose,
            init_soc=init_soc,
            base_location=base_location,
            config=_config,
        )

        # Navigation
        self._targets: deque[Pose] = deque()
        self._current_target: Pose | None = None

        self.navigation_controller = NavigationController(
            max_speed=self.config.max_speed,
        )

        # Road grid, used to pick a clear intersection to hop to when stuck
        # (see _hop_intersection). Intersections are at (col, row) * spacing.
        self._map_config: MapConfig = ConfigLoader.load(
            "map_config.yaml",
            MapConfig,
        )

        # Distance to whatever is directly below the drone (a roof, a ground
        # obstacle or another drone), or None if nothing is. Set by the
        # simulation from the downward proximity sensor every detection
        # cycle. Used to avoid descending onto something after a hop.
        self.below_distance: float | None = None

        # The same for whatever is directly above the drone (prox_up). The
        # drone never climbs while something is above it.
        self.above_distance: float | None = None

        # Local-minimum escape state (see _navigate_to)
        self._reset_navigation()

        # Task management
        self._current_task_id: str | None = None
        self._pending_task_responses: deque[ExplorationResponseMessage] = deque(
        )

        # Monitoring task management
        self._monitoring_target: Pose | None = None
        self._pending_monitoring_responses: deque[MonitoringResponseMessage] = deque(
        )
        self.monitoring_config: MonitoringConfig = ConfigLoader.load(
            "monitoring_config.yaml",
            MonitoringConfig,
        )

        # Holding the station (at it, after the descent). The drone stays
        # there until Mission Control releases it or its battery runs low.
        self.on_station: bool = False

        # Holding for the monitoring task this cycle (on station, or waiting
        # above it): the drone hovers and uses charge_use_rate_per_second_idling.
        self._holding: bool = False

        # Planned route above the roofs (see _fly_over), used by monitors to
        # reach and leave their station.
        self._reset_route()

        # Formation sweep (see dcs_world.robot.formation). The clock adds up
        # the control steps and times the peers' state messages.
        self._formation: FormationSweep | None = None
        self._formation_time: float = 0.0
        self._formation_last_state: float = float("-inf")
        self._formation_outbox: deque[FormationStateMessage] = deque()

        # Flag to indicate if the drone has completed its return to base
        self.return_completed: bool = False

        self.base_location.z = self.pose.z  # Ensure the base height is set correctly

    # * ========================================================
    # * PROPERTIES
    # * ========================================================

    @property
    def distance_to_base(self) -> float:
        return (self.pose.position - self.base_location.position).magnitude

    @property
    def required_return_battery(self) -> float:
        """Estimate the battery required to return to base."""

        distance = self.distance_to_base

        return (
            distance
            * self.config.charge_use_rate_per_meter
            * self.return_safety_factor
            + self.battery_reserve
        )

    @property
    def should_return_to_base(self) -> bool:
        return self.soc <= self.required_return_battery

    @property
    def current_target(self) -> Pose | None:
        """Return a copy of the current navigation target."""
        return self._current_target.copy() if self._current_target else None

    @property
    def remaining_targets(self) -> int:
        """Number of targets remaining after the current target."""
        return len(self._targets)

    @property
    def current_task_id(self) -> str | None:
        """ID of the currently executing exploration task."""
        return self._current_task_id

    # * ========================================================
    # * TASK RESPONSE MANAGEMENT
    # * ========================================================

    def consume_exploration_response(self) -> ExplorationResponseMessage | None:
        """
        Retrieve the next pending task response.

        Responses are consumed exactly once.
        Returns None when there are no pending responses.
        """
        if not self._pending_task_responses:
            return None

        return self._pending_task_responses.popleft()

    def _queue_exploration_response(
        self,
        status: ExplorationResponseStatus,
        reason: str = "",
    ) -> None:
        """Queue an event-driven response for the current task."""

        if self._current_task_id is None:
            return

        response = ExplorationResponseMessage(
            task_id=self._current_task_id,
            id=self.id,
            status=status,
            reason=reason,
        )

        self._pending_task_responses.append(response)

    def consume_monitoring_response(self) -> MonitoringResponseMessage | None:
        """Retrieve the next pending monitoring response."""

        if not self._pending_monitoring_responses:
            return None

        return self._pending_monitoring_responses.popleft()

    def _queue_monitoring_response(
        self,
        status: MonitoringResponseStatus,
        reason: str = "",
    ) -> None:
        """Queue a response for the current monitoring task."""

        if self._current_task_id is None:
            return

        response = MonitoringResponseMessage(
            task_id=self._current_task_id,
            id=self.id,
            status=status,
            reason=reason,
        )

        self._pending_monitoring_responses.append(response)
        
    # * ========================================================
    # * EXPLORATION TASK ASSIGNMENT
    # * ========================================================

    def _task_rejection_reason(self) -> str | None:
        """Return why a new task cannot be accepted, or None if it can."""

        if self.deployment_state != DeploymentState.DEPLOYED:
            return f"Drone is {self.deployment_state.name}."

        if self.status in (
            RobotStatus.CHARGING,
            RobotStatus.RETURNING,
            RobotStatus.ERROR,
        ):
            return f"Drone is {self.status.name}."

        if self.should_return_to_base:
            return (
                f"Battery too low ({self.soc:.1f}%, "
                f"{self.required_return_battery:.1f}% required to return)."
            )

        return None

    def assign_exploration(
        self,
        request: ExplorationTaskMessage,
    ) -> ExplorationResponseMessage:
        """Validate and accept or reject an exploration task."""

        reason = self._task_rejection_reason()

        if reason is not None:
            return ExplorationResponseMessage(
                task_id=request.task_id,
                id=self.id,
                status=ExplorationResponseStatus.REJECTED,
                reason=reason,
            )

        if self.task_status not in (
            TaskStatus.IDLE,
            TaskStatus.COMPLETED,
            TaskStatus.FAILED,
        ):
            return ExplorationResponseMessage(
                task_id=request.task_id,
                id=self.id,
                status=ExplorationResponseStatus.REJECTED,
                reason=f"Drone is currently {self.task_status.name}.",
            )

        if not request.targets:
            return ExplorationResponseMessage(
                task_id=request.task_id,
                id=self.id,
                status=ExplorationResponseStatus.REJECTED,
                reason="No exploration targets provided.",
            )

        # Store the task and its targets.
        self._current_task_id = request.task_id

        self._targets = deque(
            target.copy() for target in request.targets
        )

        # Update task status.
        self.task_status = TaskStatus.ASSIGNED

        # Begin task execution.
        self.task_status = TaskStatus.EXPLORING
        self.status = RobotStatus.EXECUTING

        self._select_next_target()

        return ExplorationResponseMessage(
            task_id=request.task_id,
            id=self.id,
            status=ExplorationResponseStatus.ACCEPTED,
            reason="Exploration task accepted.",
        )

    # * ========================================================
    # * FORMATION SWEEP
    # * ========================================================

    @property
    def formation(self) -> FormationSweep | None:
        return self._formation

    def assign_formation_sweep(
        self,
        request: FormationSweepTaskMessage,
    ) -> ExplorationResponseMessage:
        """Validate and accept or reject a formation sweep.

        A sweep is an exploration task, so it is answered with an
        ExplorationResponseMessage and runs with task status EXPLORING.
        """

        def reject(reason: str) -> ExplorationResponseMessage:
            return ExplorationResponseMessage(
                task_id=request.task_id,
                id=self.id,
                status=ExplorationResponseStatus.REJECTED,
                reason=reason,
            )

        reason = self._task_rejection_reason()

        if reason is not None:
            return reject(reason)

        if self.task_status not in (
            TaskStatus.IDLE,
            TaskStatus.COMPLETED,
            TaskStatus.FAILED,
        ):
            return reject(f"Drone is currently {self.task_status.name}.")

        try:
            formation = FormationSweep(
                task_id=request.task_id,
                own_id=self.id,
                members=request.members,
                area=tuple(request.area),
                altitude=request.altitude,
                now=self._formation_time,
                map_config=self._map_config,
            )

        except ValueError as error:
            return reject(str(error))

        self._formation = formation
        self._formation_outbox.clear()
        self._formation_last_state = float("-inf")

        self._current_task_id = request.task_id
        self._targets.clear()
        self._current_target = None

        self.task_status = TaskStatus.EXPLORING
        self.status = RobotStatus.EXECUTING

        return ExplorationResponseMessage(
            task_id=request.task_id,
            id=self.id,
            status=ExplorationResponseStatus.ACCEPTED,
            reason=(
                f"Formation sweep accepted ({len(formation.members)} members, "
                f"{len(formation.rows)} rows)."
            ),
        )

    def on_formation_state(self, msg: FormationStateMessage) -> None:
        """Take in a state message published by another member."""

        if self._formation is not None:
            self._formation.on_peer_state(msg, self._formation_time)

    def consume_formation_state(self) -> FormationStateMessage | None:
        """Return the next state message to publish, or None.

        The final LEFT or DONE message comes first, once. While in a sweep the
        state is due every state_period.
        """

        if self._formation_outbox:
            return self._formation_outbox.popleft()

        if self._formation is None:
            return None

        if (
            self._formation_time - self._formation_last_state
            < self._formation.config.state_period
        ):
            return None

        self._formation_last_state = self._formation_time

        return self._formation.state_message(self.pose)

    def _end_formation(self) -> None:
        """Leave the sweep (if still active) and queue the final state."""

        if self._formation is None:
            return

        self._formation.leave()
        self._formation_outbox.append(self._formation.state_message(self.pose))
        self._formation = None

    def _execute_formation(
        self,
        dt: float,
        obstacle_poses: list[Pose] | None = None,
    ) -> None:
        """Execute one control cycle of a formation sweep."""

        formation = self._formation
        action = formation.step(self._formation_time)

        if action is FINISHED:
            left = formation.state == FormationMemberState.LEFT
            self._end_formation()

            if left:
                print(f"[Drone] {self.id} dropped from the formation.")
                self._fail_exploration_task("Dropped from the formation.")
                self.status = RobotStatus.RETURNING
            else:
                self._complete_exploration_task()

            return

        if action is HOLD:
            self._hold_altitude(formation.altitude, dt)
            return

        if self._navigate_to(
            action,
            dt,
            obstacle_poses,
            speed_scale=formation.speed_scale(self.pose),
        ):
            formation.mark_reached()

    # * ========================================================
    # * EXPLORATION TARGET MANAGEMENT
    # * ========================================================

    def _select_next_target(self) -> None:
        """Select the next target in the exploration sequence."""

        if not self._targets:
            self._current_target = None
            self._complete_exploration_task()
            return

        self._current_target = self._targets.popleft()

    def _complete_current_target(self) -> None:
        """Mark the current target as reached and select the next one."""

        if self.task_status != TaskStatus.EXPLORING:
            raise RuntimeError("Drone is not currently exploring.")

        if self._current_target is None:
            raise RuntimeError("No active exploration target.")

        self._select_next_target()

    # * ========================================================
    # * MONITORING TASK ASSIGNMENT
    # * ========================================================

    def assign_monitoring(
        self,
        request: MonitoringTaskMessage,
    ) -> MonitoringResponseMessage:
        """Validate and accept or reject a monitoring task.

        A request with the drone's current monitoring task ID moves it to a
        new station (Mission Control does this when it resizes a task): it
        leaves its station and flies to the new one above the roofs.
        """

        if (
            self.task_status == TaskStatus.MONITORING
            and request.task_id == self._current_task_id
            and request.target is not None
        ):
            return self._retarget_monitoring(request)

        reason = self._task_rejection_reason()

        if reason is not None:
            return MonitoringResponseMessage(
                task_id=request.task_id,
                id=self.id,
                status=MonitoringResponseStatus.REJECTED,
                reason=reason,
            )

        if self.task_status not in (
            TaskStatus.IDLE,
            TaskStatus.COMPLETED,
            TaskStatus.FAILED,
        ):
            return MonitoringResponseMessage(
                task_id=request.task_id,
                id=self.id,
                status=MonitoringResponseStatus.REJECTED,
                reason=f"Drone is currently {self.task_status.name}.",
            )

        if request.target is None:
            return MonitoringResponseMessage(
                task_id=request.task_id,
                id=self.id,
                status=MonitoringResponseStatus.REJECTED,
                reason="No monitoring target provided.",
            )

        # Store the task.
        self._current_task_id = request.task_id
        self._monitoring_target = request.target.copy()
        self.on_station = False
        self._reset_route()

        # Update task status.
        self.task_status = TaskStatus.MONITORING
        self.status = RobotStatus.EXECUTING

        return MonitoringResponseMessage(
            task_id=request.task_id,
            id=self.id,
            status=MonitoringResponseStatus.ACCEPTED,
            reason="Monitoring task accepted.",
        )

    def _retarget_monitoring(
        self,
        request: MonitoringTaskMessage,
    ) -> MonitoringResponseMessage:
        """Move to another station of the same monitoring task."""

        target = request.target.copy()
        current = self._monitoring_target

        same = current is not None and math.hypot(
            target.x - current.x, target.y - current.y
        ) <= self.navigation_controller.config.position_tolerance

        if not same:
            self._monitoring_target = target
            # From the station: leave it, then fly over the roofs. On the
            # way: carry on from where the drone is.
            self._start_route(target, strict_below=True)
            self.on_station = False

        return MonitoringResponseMessage(
            task_id=request.task_id,
            id=self.id,
            status=MonitoringResponseStatus.ACCEPTED,
            reason=(
                "Already at that station." if same
                else "Monitoring station changed."
            ),
        )

    def release_monitoring(self, task_id: str) -> bool:
        """Stop monitoring and fly home (Mission Control's release).

        Sends COMPLETED. The drone leaves its station by the street, climbs,
        crosses above the roofs and lands at its base, where it is stored
        like any returning drone. Returns False (and does nothing) if the
        drone is not monitoring for that task.
        """

        if (
            self.task_status != TaskStatus.MONITORING
            or self._current_task_id != task_id
        ):
            return False

        self._complete_monitoring_task("Released.")
        return True

    def _complete_monitoring_task(self, reason: str) -> None:
        """Complete the monitoring task, queue a response and fly home."""

        self._queue_monitoring_response(
            status=MonitoringResponseStatus.COMPLETED,
            reason=reason,
        )

        self._leave_station_for_base()

        self._current_task_id = None
        self.task_status = TaskStatus.COMPLETED
        self.status = RobotStatus.RETURNING

        print(f"[Drone] {self.id} monitoring released, returning to base.")

    def _leave_station_for_base(self) -> None:
        """Route home over the roofs, leaving the station first if on it."""

        self._start_route(self.base_location, strict_below=False)
        self._monitoring_target = None
        self.on_station = False
        
    # * ========================================================
    # * TASK COMPLETION AND CANCELLATION
    # * ========================================================

    def _complete_exploration_task(self) -> None:
        """Complete the current task, queue a completion response and return.

        The drone flies back to its base like after a low-battery return:
        on arrival it starts CHARGING and sets return_completed, so mission
        control stores it.
        """

        self._queue_exploration_response(
            status=ExplorationResponseStatus.COMPLETED,
            reason="All exploration targets reached.",
        )

        self._current_task_id = None
        self.task_status = TaskStatus.COMPLETED
        self.status = RobotStatus.RETURNING

        print(f"[Drone] {self.id} exploration complete, returning to base.")

    def _fail_exploration_task(self, reason: str) -> None:
        """Mark the current task as failed and queue a response."""

        self._queue_exploration_response(
            status=ExplorationResponseStatus.FAILED,
            reason=reason,
        )

        self._targets.clear()
        self._current_target = None
        self._current_task_id = None

        self.task_status = TaskStatus.FAILED

    def cancel_exploration_task(self) -> None:
        """Cancel the current task and clear all assigned targets."""

        self._targets.clear()
        self._current_target = None
        self._current_task_id = None

        self.task_status = TaskStatus.IDLE

    def _interrupt_task(self, reason: str) -> None:
        """Interrupt the current task and notify MissionControl."""

        if self.task_status == TaskStatus.MONITORING:

            self._queue_monitoring_response(
                status=MonitoringResponseStatus.FAILED,
                reason=reason,
            )

            # A monitor leaving early (low battery) goes home over the
            # roofs like a released one.
            self._leave_station_for_base()

        elif self.task_status == TaskStatus.EXPLORING:

            self._queue_exploration_response(
                status=ExplorationResponseStatus.FAILED,
                reason=reason,
            )

            self._targets.clear()
            self._current_target = None
            self._end_formation()

        self._current_task_id = None
        self.task_status = TaskStatus.IDLE
        
    # * ========================================================
    # * MAIN CONTROL LOOP
    # * ========================================================

    def run(
        self,
        dt: float,
        obstacle_poses: list[Pose] | None = None,
    ) -> None:
        """Execute one control cycle."""

        last_pose = self.pose.copy()

        self._formation_time += dt
        self._holding = False

        # Check whether the drone needs to return.
        if (
            self.status == RobotStatus.EXECUTING
            and self.should_return_to_base
        ):
            print(
                f"[Drone] {self.id} returning to base due to low battery "
                f"(SOC {self.soc:.2f}%, required "
                f"{self.required_return_battery:.2f}%)."
            )

            # Report the failure now, while the task status is still
            # EXPLORING/MONITORING. (Previously the task was set to PAUSED
            # first, so _interrupt_task matched neither branch and mission
            # control never received a FAILED response.)
            self._interrupt_task(
                "Task interrupted: returning to base due to low battery."
            )

            self.status = RobotStatus.RETURNING

        # Execute operational behavior.
        if self.status == RobotStatus.EXECUTING:
            
            if self.task_status == TaskStatus.EXPLORING:
                self._execute_exploration(dt, obstacle_poses)

            elif self.task_status == TaskStatus.MONITORING:
                self._execute_monitoring(dt, obstacle_poses)

        elif self.status == RobotStatus.RETURNING:
            self._execute_return(dt, obstacle_poses)

        elif self.status == RobotStatus.CHARGING:
            self._execute_charging(dt)

        # Update battery consumption.
        if self.status in (
            RobotStatus.EXECUTING,
            RobotStatus.RETURNING,
        ):
            delta_pose = self.pose - last_pose
            self.deplete_battery(delta_pose.position.magnitude)

        # Hovering for a monitoring task (on station, or waiting above it)
        # uses charge over time. Flying is charged by distance above.
        if self._holding:
            self.soc = max(
                0.0,
                self.soc - self.config.charge_use_rate_per_second_idling * dt,
            )

    # * ========================================================
    # * NAVIGATION WITH LOCAL-MINIMUM ESCAPE (HOP OVER)
    # * ========================================================

    # Obstacle points this far below the escape altitude are ignored while
    # crossing at the escape altitude (they belong to what is being flown over).
    ESCAPE_IGNORE_MARGIN = 0.5  # m

    # Turning at least this much counts as activity for stuck detection.
    STUCK_MIN_TURN = 0.3  # rad

    # A hop must bring the drone at least this fraction of the grid spacing
    # closer to the target, so it never hops to the corner it is stuck at.
    HOP_MIN_PROGRESS = 0.5

    # An intersection within this distance of an obstacle point seen on the
    # way to the current target is not used as a hop point.
    HOP_OBSTACLE_CLEARANCE = 0.35  # m

    def _reset_navigation(self) -> None:
        """Reset stuck detection and any escape in progress."""

        self._nav_target: Pose | None = None
        self._nav_time: float = 0.0

        # Movement check: where the drone was (and which way it faced) when
        # the current window started.
        self._anchor_xy: tuple[float, float] = (self.pose.x, self.pose.y)
        self._anchor_z: float = self.pose.z
        self._anchor_yaw: float = self.pose.yaw
        self._anchor_time: float = 0.0

        # Progress check: best distance to the target so far and when it
        # last improved.
        self._best_distance: float = float("inf")
        self._best_distance_time: float = 0.0

        # Escape state: None (normal navigation), "climb", "aside" (a blocked
        # climb moves along the street), "transit", "descend".
        self._escape_phase: str | None = None
        self._escape_xy: tuple[float, float] = (0.0, 0.0)

        # Where to descend: a road intersection between the drone and the
        # target (see _hop_intersection), or None to descend onto the target.
        self._hop_xy: tuple[float, float] | None = None

        # Obstacle points seen on the way to the current target, on a 0.1 m
        # grid. An intersection near one of them is not used as a hop point.
        self._seen_obstacles: set[tuple[float, float]] = set()

        # Hop intersections found occupied from above (something below
        # while descending) on the way to the current target.
        self._blocked_hops: set[tuple[float, float]] = set()

        # How long the hop's climb has been paused by something above, how
        # often it moved aside because of that, and for how long now.
        self._climb_wait: float = 0.0
        self._climb_asides: int = 0
        self._climb_blocked_xy: tuple[float, float] = (0.0, 0.0)
        self._aside_time: float = 0.0

        self.navigation_controller.reset()

    def activate(self) -> None:
        """Called when the base deploys the drone.

        A stored drone may still be charging. Once deployed it stops charging
        and is ready for a task: Mission Control only picks it if its charge
        is enough for the mission.
        """

        self.deployment_state = DeploymentState.DEPLOYED

        if self.status == RobotStatus.CHARGING:
            self.status = RobotStatus.IDLE

    def _stop(self) -> None:
        """Zero the commanded velocity."""

        self._velocity = Twist(
            linear=(0.0, 0.0, 0.0),
            angular=(0.0, 0.0, 0.0),
        )

    def _hold_altitude(self, altitude: float, dt: float) -> None:
        """Hold the horizontal position while settling onto an altitude.

        A waypoint counts as reached within altitude_tolerance, so a drone
        that arrives while still climbing (the one deployed last, with the
        shortest leg) would otherwise wait up to that much below the others.
        The vertical guards apply as in normal navigation.
        """

        config = self.navigation_controller.config
        vz = config.kp_position * (altitude - self.pose.z)
        vz = max(-config.max_vertical_speed, min(config.max_vertical_speed, vz))

        velocity = Twist(linear=(0.0, 0.0, vz), angular=(0.0, 0.0, 0.0))
        self._guard_vertical(velocity, altitude)
        self.move(velocity, dt)

    def _restart_stuck_detection(self) -> None:
        """Start a fresh movement/progress window from the current position."""

        self._anchor_xy = (self.pose.x, self.pose.y)
        self._anchor_z = self.pose.z
        self._anchor_yaw = self.pose.yaw
        self._anchor_time = self._nav_time
        self._best_distance = float("inf")
        self._best_distance_time = self._nav_time

    def _stuck_reason(
        self,
        target: Pose,
        include_altitude: bool = False,
    ) -> str | None:
        """Update stuck detection and return why the drone is stuck, if it is.

        The drone is stuck if either:
        - it has barely moved for `stuck_time` (trapped in a local minimum or
          oscillating in place), or
        - it has kept moving for `go_around_timeout` without getting any closer
          to the target (going around something it cannot get past).

        Going around an obstacle keeps the drone moving and eventually brings
        it closer, so it never counts as stuck. Turning in place (e.g. to face
        a new target) also counts as activity.

        With include_altitude, vertical movement and vertical distance count
        too. This is used while descending: dropping straight down is
        progress, not being stuck.
        """

        config = self.navigation_controller.config

        dz_moved = (self.pose.z - self._anchor_z) if include_altitude else 0.0
        dz_target = (target.z - self.pose.z) if include_altitude else 0.0

        # Movement check
        moved = math.sqrt(
            (self.pose.x - self._anchor_xy[0]) ** 2
            + (self.pose.y - self._anchor_xy[1]) ** 2
            + dz_moved ** 2
        )

        turned = abs(
            math.atan2(
                math.sin(self.pose.yaw - self._anchor_yaw),
                math.cos(self.pose.yaw - self._anchor_yaw),
            )
        )

        if (
            moved >= config.stuck_min_displacement
            or turned >= self.STUCK_MIN_TURN
        ):
            self._anchor_xy = (self.pose.x, self.pose.y)
            self._anchor_z = self.pose.z
            self._anchor_yaw = self.pose.yaw
            self._anchor_time = self._nav_time

        elif self._nav_time - self._anchor_time >= config.stuck_time:
            return "not moving"

        # Progress check
        distance = math.sqrt(
            (target.x - self.pose.x) ** 2
            + (target.y - self.pose.y) ** 2
            + dz_target ** 2
        )

        if distance < self._best_distance - config.stagnation_min_progress:
            self._best_distance = distance
            self._best_distance_time = self._nav_time

        elif (
            self._nav_time - self._best_distance_time
            >= config.go_around_timeout
        ):
            return "no progress going around"

        return None

    # Something below counts as reaching above the target altitude if its top
    # is more than this above it. The downward sensor sits at the bottom of
    # the drone, so the base pad under a landing drone never counts, while a
    # drone hovering at the target does.
    BELOW_TARGET_MARGIN = 0.02  # m

    def _guard_vertical(
        self,
        velocity: Twist,
        target_z: float | None = None,
    ) -> bool:
        """Apply the vertical guards to a commanded velocity, in place.

        Up guard (always): no climbing while something is above the drone
        (prox_up). Down guard (with target_z, normal navigation): no
        descending while something closer than below_clearance below the
        drone reaches above target_z. Horizontal movement is untouched, so the
        drone slides out from under or over the other one and then carries
        on. Returns True if a climb was held back.
        """

        climb_held = False

        if self.above_distance is not None and velocity.linear.z > 0.0:
            velocity.linear.z = 0.0
            climb_held = True

        if (
            target_z is not None
            and velocity.linear.z < 0.0
            and self.below_distance is not None
            and self.below_distance < min(
                self.navigation_controller.config.below_clearance,
                self.pose.z - target_z - self.BELOW_TARGET_MARGIN,
            )
        ):
            velocity.linear.z = 0.0

        return climb_held

    def _blocked_below(self, target: Pose) -> bool:
        """Whether something is below the drone while it still has to descend."""

        return (
            self.below_distance is not None
            and self.pose.z - target.z
            > self.navigation_controller.config.altitude_tolerance
        )

    def _hop_intersection(self, target: Pose) -> tuple[float, float] | None:
        """Pick the road intersection to hop to, or None to hop to the target.

        The map is a grid: intersections at (col, row) * spacing, buildings
        in the middle of the blocks and ground obstacles on the road segments
        between intersections (never on an intersection). An intersection is
        therefore always clear to descend onto, which matters because the
        drone has no downward sensor.

        Among the intersections that bring the drone at least
        HOP_MIN_PROGRESS * spacing closer to the target, the one nearest to
        the drone is chosen (ties: the one nearest to the target). This is the
        next intersection on the way, so the drone hops over the building or
        obstacle that trapped it and is back on the roads as soon as
        possible. If the target is nearer than any such intersection, the
        drone hops straight to the target.

        Intersections within HOP_OBSTACLE_CLEARANCE of an obstacle point seen
        on the way to the current target are skipped, in case something does
        stand on one (e.g. a long wall across the road).
        """

        grid = self._map_config
        spacing = grid.spacing

        x, y = self.pose.x, self.pose.y
        distance_to_target = math.hypot(target.x - x, target.y - y)
        required = distance_to_target - self.HOP_MIN_PROGRESS * spacing

        best: tuple[float, float] | None = None
        best_key: tuple[float, float] | None = None

        for row in range(grid.rows + 1):
            for col in range(grid.cols + 1):
                ix, iy = col * spacing, row * spacing

                remaining = math.hypot(target.x - ix, target.y - iy)

                if remaining > required:
                    continue

                # Found occupied when descending onto it earlier.
                if (ix, iy) in self._blocked_hops:
                    continue

                # Something was seen at this intersection: not clear.
                if any(
                    math.hypot(ox - ix, oy - iy) < self.HOP_OBSTACLE_CLEARANCE
                    for ox, oy in self._seen_obstacles
                ):
                    continue

                key = (math.hypot(ix - x, iy - y), remaining)

                if best_key is None or key < best_key:
                    best, best_key = (ix, iy), key

        if best is None:
            return None

        # The target itself (an intersection) is reached by the normal
        # descent onto the target.
        if (
            math.hypot(target.x - best[0], target.y - best[1])
            <= self.navigation_controller.config.position_tolerance
        ):
            return None

        return best

    def _climb_aside(self, target: Pose) -> tuple[float, float]:
        """Where to go when a hop's climb stays blocked from above.

        leave_offset along the street toward the target (_street_step). That
        way may be what the drone is stuck on, so the next tries go the
        opposite way and then to the sides.
        """

        x, y = self.pose.x, self.pose.y
        step_x, step_y = self._street_step(target)
        dx, dy = step_x - x, step_y - y

        ways = ((dx, dy), (-dx, -dy), (-dy, dx), (dy, -dx))
        way = ways[self._climb_asides % len(ways)]
        self._climb_asides += 1

        return (x + way[0], y + way[1])

    def _navigate_to(
        self,
        target: Pose,
        dt: float,
        obstacle_poses: list[Pose] | None = None,
        speed_scale: float = 1.0,
    ) -> bool:
        """Move one control step toward a target. Return True when reached.

        speed_scale (at most 1) slows the horizontal speed during normal
        navigation; a formation sweep uses it to keep members level. Hops are
        never slowed.

        Normally the drone follows the potential field: attraction to the
        target, repulsion from obstacles, and a sideways push that takes it
        around obstacles in its way. Only if it is really stuck (see
        _stuck_reason) does it hop over what trapped it:

        1. climb:   rise in place to `escape_altitude` (above the buildings).
                    If something stays above (a monitor on its station), the
                    drone moves leave_offset along the street and climbs
                    there
        2. transit: fly at that altitude to the next road intersection on the
                    way to the target (see _hop_intersection), or to the
                    target itself if it is nearer
        3. descend: drop straight down to the target's altitude; at an
                    intersection, then resume normal navigation, so the side
                    sensors see buildings again for the rest of the way.
                    If the downward sensor sees something below (e.g.
                    another drone), the drone does not land on it: at an
                    intersection it climbs back and hops to another one; at
                    the target it accepts the target from above.

        The drone stays at the escape altitude only for one hop, so it keeps
        exploring at the target's altitude. Intersections are always clear,
        so descending onto one is safe without a downward sensor. If
        something occupies the target itself (e.g. another drone hovering
        there), the target is accepted as reached once the drone cannot get
        closer.
        """

        config = self.navigation_controller.config

        # A new target restarts stuck detection and cancels any escape.
        if target is not self._nav_target:
            self._reset_navigation()
            self._nav_target = target
            self._restart_stuck_detection()

        self._nav_time += dt

        pose = self.pose

        if obstacle_poses and len(self._seen_obstacles) < 5000:
            for obstacle in obstacle_poses:
                self._seen_obstacles.add((
                    round(obstacle.position.x, 1),
                    round(obstacle.position.y, 1),
                ))

        # --------------------------------------------------
        # NORMAL NAVIGATION (POTENTIAL FIELD + GOING AROUND)
        # --------------------------------------------------

        if self._escape_phase is None:

            velocity = self.navigation_controller.compute_velocity(
                current_pose=pose,
                target_pose=target,
                obstacle_poses=obstacle_poses,
                dt=dt,
            )

            if speed_scale < 1.0:
                velocity.linear.x *= speed_scale
                velocity.linear.y *= speed_scale

            self._guard_vertical(velocity, target.z)
            self.move(velocity, dt)

            if self.navigation_controller.is_goal_reached(self.pose, target):
                self._reset_navigation()
                return True

            # Once within the position tolerance the drone is only settling
            # its altitude and yaw, which is not being stuck.
            distance = math.hypot(target.x - self.pose.x, target.y - self.pose.y)

            if distance <= config.position_tolerance:
                return False

            reason = self._stuck_reason(target)

            if reason is not None:
                print(
                    f"[Drone] {self.id} stuck ({reason}) {distance:.2f} m "
                    f"from target; climbing to {config.escape_altitude:.2f} m "
                    f"to hop over."
                )

                self._escape_phase = "climb"
                self._escape_xy = (self.pose.x, self.pose.y)
                self._hop_xy = self._hop_intersection(target)

                if self._hop_xy is not None:
                    print(
                        f"[Drone] {self.id} hopping to intersection "
                        f"({self._hop_xy[0]:.1f}, {self._hop_xy[1]:.1f})."
                    )

            return False

        # --------------------------------------------------
        # ESCAPE PHASE 1: CLIMB IN PLACE
        # --------------------------------------------------

        if self._escape_phase == "climb":

            climb_target = Pose.from_coordinates(
                x=self._escape_xy[0],
                y=self._escape_xy[1],
                z=config.escape_altitude,
                yaw=target.yaw,
            )

            velocity = self.navigation_controller.compute_velocity(
                current_pose=pose,
                target_pose=climb_target,
                obstacle_poses=obstacle_poses,
                dt=dt,
            )

            # Something above: pause the climb. If it does not clear (a
            # monitor holds its station for a long time), move aside along
            # the street and climb there.
            if self._guard_vertical(velocity):
                self._climb_wait += dt
            else:
                self._climb_wait = 0.0

            self.move(velocity, dt)

            if self._climb_wait >= config.climb_wait_timeout:
                print(
                    f"[Drone] {self.id} climb blocked from above for "
                    f"{self._climb_wait:.0f} s; moving aside."
                )
                self._climb_blocked_xy = (self.pose.x, self.pose.y)
                self._escape_xy = self._climb_aside(target)
                self._escape_phase = "aside"
                self._climb_wait = 0.0
                self._aside_time = 0.0
                self.navigation_controller.reset()
                return False

            if (
                abs(self.pose.z - config.escape_altitude)
                <= config.altitude_tolerance
            ):
                self._escape_phase = "transit"
                self.navigation_controller.reset()

            return False

        # --------------------------------------------------
        # ESCAPE PHASE 1B: CLIMB BLOCKED, MOVE ASIDE, THEN CLIMB THERE
        # --------------------------------------------------

        if self._escape_phase == "aside":

            self._aside_time += dt

            velocity = self.navigation_controller.compute_velocity(
                current_pose=pose,
                target_pose=Pose.from_coordinates(
                    x=self._escape_xy[0],
                    y=self._escape_xy[1],
                    z=pose.z,
                    yaw=pose.yaw,
                ),
                obstacle_poses=obstacle_poses,
                dt=dt,
            )
            self._guard_vertical(velocity)
            self.move(velocity, dt)

            arrived = math.hypot(
                self._escape_xy[0] - self.pose.x,
                self._escape_xy[1] - self.pose.y,
            ) <= config.position_tolerance

            # That way is closed (e.g. the dead end it is stuck in) and the
            # drone is still close to what blocks the climb: try another way
            # instead of climbing right past it. After all four, climb.
            if (
                not arrived
                and self._aside_time >= self.LEAVE_TIMEOUT
                and self._climb_asides % 4 != 0
                and math.hypot(
                    self._climb_blocked_xy[0] - self.pose.x,
                    self._climb_blocked_xy[1] - self.pose.y,
                ) < self.monitoring_config.leave_offset / 2
            ):
                self._escape_xy = self._climb_aside(target)
                self._aside_time = 0.0
                self.navigation_controller.reset()
                return False

            if arrived or self._aside_time >= self.LEAVE_TIMEOUT:
                self._escape_xy = (self.pose.x, self.pose.y)
                self._escape_phase = "climb"
                self.navigation_controller.reset()

            return False

        # --------------------------------------------------
        # ESCAPE PHASE 2: CROSS THE TRAP AT THE ESCAPE ALTITUDE
        # --------------------------------------------------

        if self._escape_phase == "transit":

            hop_x, hop_y = self._hop_xy or (target.x, target.y)

            transit_target = Pose.from_coordinates(
                x=hop_x,
                y=hop_y,
                z=config.escape_altitude,
                yaw=target.yaw,
            )

            velocity = self.navigation_controller.compute_velocity(
                current_pose=pose,
                target_pose=transit_target,
                obstacle_poses=obstacle_poses,
                ignore_obstacles_below=(
                    config.escape_altitude - self.ESCAPE_IGNORE_MARGIN
                ),
                dt=dt,
            )
            self._guard_vertical(velocity)
            self.move(velocity, dt)

            if (
                math.hypot(hop_x - self.pose.x, hop_y - self.pose.y)
                <= config.position_tolerance
            ):
                # Above the intersection (or the target): descend.
                self._escape_phase = "descend"
                self.navigation_controller.reset()
                self._restart_stuck_detection()

            return False

        # --------------------------------------------------
        # ESCAPE PHASE 3A: DESCEND AT THE INTERSECTION, THEN RESUME
        # --------------------------------------------------

        if self._hop_xy is not None:

            # Something below (e.g. another drone hovering at the
            # intersection): do not land on it. Climb back up in place and
            # hop to another intersection, or to the target.
            if self._blocked_below(target):
                blocked = self._hop_xy
                self._blocked_hops.add(blocked)
                self._hop_xy = self._hop_intersection(target)
                self._escape_xy = (self.pose.x, self.pose.y)
                self._escape_phase = "climb"
                self.navigation_controller.reset()

                where = (
                    f"intersection ({self._hop_xy[0]:.1f}, "
                    f"{self._hop_xy[1]:.1f})"
                    if self._hop_xy is not None else "the target"
                )
                print(
                    f"[Drone] {self.id} intersection ({blocked[0]:.1f}, "
                    f"{blocked[1]:.1f}) occupied below; hopping to {where}."
                )

                return False

            hop_target = Pose.from_coordinates(
                x=self._hop_xy[0],
                y=self._hop_xy[1],
                z=target.z,
                yaw=self.pose.yaw,
            )

            velocity = self.navigation_controller.compute_velocity(
                current_pose=pose,
                target_pose=hop_target,
                obstacle_poses=obstacle_poses,
                dt=dt,
            )
            self._guard_vertical(velocity)
            self.move(velocity, dt)

            descended = (
                abs(self.pose.z - target.z) <= config.altitude_tolerance
            )

            if (
                descended
                or self._stuck_reason(hop_target, include_altitude=True)
                is not None
            ):
                print(f"[Drone] {self.id} hop complete; resuming navigation.")

                self._escape_phase = None
                self._hop_xy = None
                self.navigation_controller.reset()
                self._restart_stuck_detection()

            return False

        # --------------------------------------------------
        # ESCAPE PHASE 3B: DESCEND ONTO THE TARGET
        # --------------------------------------------------

        # Something below the target (e.g. another drone hovering there):
        # the target is occupied, so accept it from directly above instead
        # of descending onto it.
        if self._blocked_below(target):
            print(
                f"[Drone] {self.id} target occupied below; accepted from "
                f"above at {self.pose.z:.2f} m."
            )
            self._reset_navigation()
            return True

        velocity = self.navigation_controller.compute_velocity(
            current_pose=pose,
            target_pose=target,
            obstacle_poses=obstacle_poses,
            dt=dt,
        )
        self._guard_vertical(velocity)
        self.move(velocity, dt)

        if self.navigation_controller.is_goal_reached(self.pose, target):
            print(f"[Drone] {self.id} escape complete.")
            self._reset_navigation()
            return True

        # Something occupies the target itself: the drone is as close as it
        # can get, so accept the target instead of looping. Vertical movement
        # counts as progress, so a plain descent is never mistaken for this.
        if self._stuck_reason(target, include_altitude=True) is not None:
            distance = math.hypot(target.x - self.pose.x, target.y - self.pose.y)
            print(
                f"[Drone] {self.id} target occupied; accepted at "
                f"{distance:.2f} m, {abs(target.z - self.pose.z):.2f} m "
                f"off altitude."
            )
            self._reset_navigation()
            return True

        return False

    # * ========================================================
    # * PLANNED ROUTE ABOVE THE ROOFS (MONITORING)
    # * ========================================================

    # After moving aside above the roofs (a station blocked for too long),
    # the drone waits this long before coming back.
    ASIDE_PAUSE = 3.0  # s

    # Leaving the station along the street ends after this long even if the
    # drone has not got all the way (e.g. something in the street).
    LEAVE_TIMEOUT = 20.0  # s

    # A coordinate within this of a street line (a multiple of the grid
    # spacing) is on that street.
    STREET_HALF_WIDTH = 0.25  # m

    def _reset_route(self) -> None:
        """Forget any planned route."""

        # Destination, or None when not following a route.
        self._route_dest: Pose | None = None
        # "leave", "climb", "transit", "aside" or "descend".
        self._route_phase: str | None = None
        # Where the current leave/climb/aside phase is held, in x/y.
        self._route_xy: tuple[float, float] = (0.0, 0.0)
        # Altitude of a leave phase (the drone's altitude when it started).
        self._route_z: float = 0.0
        # Strict: anything below stops the final descent (a station, where
        # nothing should be). Otherwise only something reaching above the
        # destination's altitude does (the base, see BELOW_TARGET_MARGIN).
        self._route_strict: bool = True
        # Time in the current phase, and time blocked (climb or descent).
        self._route_time: float = 0.0
        self._route_blocked: float = 0.0
        # Waiting above the destination this cycle.
        self._route_waiting: bool = False
        # The descent was blocked, and for how long it has been clear since.
        self._route_was_blocked: bool = False
        self._route_clear: float = 0.0

    def _start_route(self, dest: Pose, strict_below: bool) -> None:
        """Plan a route to dest above the roofs, from where the drone is.

        On its station the drone first leaves along the street (see
        _street_step). Below the escape altitude it climbs in place, at it
        it crosses straight away.
        """

        config = self.navigation_controller.config

        self._reset_route()
        self._reset_navigation()
        self._route_dest = dest.copy()
        self._route_strict = strict_below

        if self.on_station:
            self._set_route_phase("leave", self._street_step(dest))

        elif (
            self.pose.z
            >= config.escape_altitude - config.altitude_tolerance
        ):
            self._set_route_phase("transit")

        else:
            self._set_route_phase("climb", (self.pose.x, self.pose.y))

    def _set_route_phase(
        self,
        phase: str,
        xy: tuple[float, float] | None = None,
    ) -> None:
        self._route_phase = phase
        self._route_z = self.pose.z
        self._route_time = 0.0
        self._route_blocked = 0.0
        self._route_was_blocked = False
        self._route_clear = 0.0
        if xy is not None:
            self._route_xy = xy
        self.navigation_controller.reset()

    def _street_step(self, toward: Pose) -> tuple[float, float]:
        """A point leave_offset along the street the drone is on.

        At an intersection, the street most toward `toward` (+x if it is
        straight above). Between two intersections, along that street, in
        the direction of `toward`. Off the road grid (e.g. at the base),
        straight toward it.
        """

        step = self.monitoring_config.leave_offset
        spacing = self._map_config.spacing
        x, y = self.pose.x, self.pose.y
        dx, dy = toward.x - x, toward.y - y

        def on_line(value: float) -> bool:
            return abs(value - round(value / spacing) * spacing) <= self.STREET_HALF_WIDTH

        along_x = on_line(y)   # on a street running along x
        along_y = on_line(x)   # on a street running along y

        if along_x and along_y:
            if abs(dy) > abs(dx):
                along_x = False
            else:
                along_y = False

        if along_x:
            return (x + math.copysign(step, dx if dx else 1.0), y)

        if along_y:
            return (x, y + math.copysign(step, dy if dy else 1.0))

        distance = math.hypot(dx, dy)

        if distance < 1e-6:
            return (x + step, y)

        return (x + step * dx / distance, y + step * dy / distance)

    def _something_below(self, dest: Pose) -> bool:
        """Whether the final descent onto dest must wait (see _reset_route)."""

        config = self.navigation_controller.config

        if (
            self.below_distance is None
            or self.pose.z - dest.z <= config.altitude_tolerance
        ):
            return False

        if self._route_strict:
            return True

        return (
            self.below_distance
            < self.pose.z - dest.z - self.BELOW_TARGET_MARGIN
        )

    def _route_move(
        self,
        target: Pose,
        dt: float,
        obstacle_poses: list[Pose] | None,
        ignore_below: float | None = None,
    ) -> bool:
        """One APF step toward target with the up guard. True if held back."""

        velocity = self.navigation_controller.compute_velocity(
            current_pose=self.pose,
            target_pose=target,
            obstacle_poses=obstacle_poses,
            ignore_obstacles_below=ignore_below,
            dt=dt,
        )
        held = self._guard_vertical(velocity)
        self.move(velocity, dt)
        return held

    def _fly_over(
        self,
        dt: float,
        obstacle_poses: list[Pose] | None = None,
    ) -> bool:
        """One step of the planned route. True on arrival.

        1. leave:   (on a station) move leave_offset along the street at the
                    station altitude, out from under a replacement waiting
                    above.
        2. climb:   rise in place to escape_altitude. Paused while something
                    is above; after climb_wait_timeout the drone moves
                    another leave_offset along the street and tries again.
        3. transit: cross straight to the destination above the roofs.
        4. descend: drop vertically onto it. While something is below, it
                    waits above (route_waiting) until the space below has
                    been clear for descend_clear_time, so the drone that was
                    there is well away; after station_wait_timeout
                    it moves leave_offset aside above the roofs, pauses
                    (ASIDE_PAUSE) and comes back, so a drone below that has
                    to climb out can do so.

        This is a planned route, not an escape: there is no stuck detection.
        """

        config = self.navigation_controller.config
        dest = self._route_dest
        phase = self._route_phase
        pose = self.pose

        self._route_time += dt
        self._route_waiting = False

        def at_xy(xy: tuple[float, float]) -> bool:
            return (
                math.hypot(xy[0] - pose.x, xy[1] - pose.y)
                <= config.position_tolerance
            )

        if phase == "leave":
            self._route_move(
                Pose.from_coordinates(
                    x=self._route_xy[0], y=self._route_xy[1],
                    z=self._route_z, yaw=pose.yaw,
                ),
                dt,
                obstacle_poses,
            )

            if at_xy(self._route_xy) or self._route_time >= self.LEAVE_TIMEOUT:
                self._set_route_phase("climb", (self.pose.x, self.pose.y))

            return False

        if phase == "climb":
            held = self._route_move(
                Pose.from_coordinates(
                    x=self._route_xy[0], y=self._route_xy[1],
                    z=config.escape_altitude, yaw=dest.yaw,
                ),
                dt,
                obstacle_poses,
            )

            self._route_blocked = self._route_blocked + dt if held else 0.0

            if self._route_blocked >= config.climb_wait_timeout:
                print(
                    f"[Drone] {self.id} climb blocked from above; moving "
                    f"{self.monitoring_config.leave_offset:.1f} m aside."
                )
                self._set_route_phase("leave", self._street_step(dest))

            elif (
                abs(self.pose.z - config.escape_altitude)
                <= config.altitude_tolerance
            ):
                self._set_route_phase("transit")

            return False

        if phase in ("transit", "aside"):
            xy = (dest.x, dest.y) if phase == "transit" else self._route_xy

            if at_xy(xy):
                if phase == "transit":
                    self._set_route_phase("descend")
                    return False

                # Aside: pause, then go back.
                self._stop()

                if self._route_time >= self.ASIDE_PAUSE:
                    self._set_route_phase("transit")

                return False

            self._route_move(
                Pose.from_coordinates(
                    x=xy[0], y=xy[1], z=config.escape_altitude, yaw=dest.yaw,
                ),
                dt,
                obstacle_poses,
                ignore_below=config.escape_altitude - self.ESCAPE_IGNORE_MARGIN,
            )
            # The pause above counts from arrival.
            if phase == "aside":
                self._route_time = 0.0

            return False

        # Descend.
        if self._something_below(dest):
            self._stop()
            self._route_waiting = True
            self._route_was_blocked = True
            self._route_clear = 0.0
            self._route_blocked += dt

            if self._route_blocked >= self.monitoring_config.station_wait_timeout:
                print(
                    f"[Drone] {self.id} destination occupied below for "
                    f"{self._route_blocked:.0f} s; moving aside."
                )
                # Along the street from the station (an intersection), back
                # up to the escape altitude on the way.
                self._set_route_phase(
                    "aside",
                    (dest.x + self.monitoring_config.leave_offset, dest.y),
                )

            return False

        self._route_blocked = 0.0

        if self._route_was_blocked:
            self._route_clear += dt

            if self._route_clear < self.monitoring_config.descend_clear_time:
                self._stop()
                self._route_waiting = True
                return False

            self._route_was_blocked = False

        self._route_move(
            Pose.from_coordinates(
                x=dest.x, y=dest.y, z=dest.z, yaw=pose.yaw,
            ),
            dt,
            obstacle_poses,
        )

        if (
            at_xy((dest.x, dest.y))
            and abs(self.pose.z - dest.z) <= config.altitude_tolerance
        ):
            return True

        return False

    # * ========================================================
    # * EXPLORATION BEHAVIOR
    # * ========================================================

    def _execute_exploration(self, dt: float, obstacle_poses: list[Pose] | None = None) -> None:
        """Execute one exploration control cycle."""

        if self._formation is not None:
            self._execute_formation(dt, obstacle_poses)
            return

        if self._current_target is None:
            self._complete_exploration_task()
            return

        if self._navigate_to(self._current_target, dt, obstacle_poses):
            self._complete_current_target()

    # * ========================================================
    # * MONITORING BEHAVIOR
    # * ========================================================

    def _execute_monitoring(
        self,
        dt: float,
        obstacle_poses: list[Pose] | None = None,
    ) -> None:
        """Execute one monitoring control cycle.

        Monitoring is persistent: the drone flies to its station above the
        roofs (see _fly_over), descends onto it and holds there until Mission
        Control releases it (release_monitoring) or its battery runs low.
        While holding, and while waiting above the station for it to clear,
        it uses charge over time (see run).
        """

        if self._monitoring_target is None:
            self._stop()
            return

        if self.on_station:
            # Hold, settling onto the station altitude: the arrival is
            # accepted up to altitude_tolerance high, and a replacement
            # waits only a little above.
            self._hold_altitude(self._monitoring_target.z, dt)
            self._holding = True
            return

        if self._route_dest is None:
            self._start_route(self._monitoring_target, strict_below=True)

        if self._fly_over(dt, obstacle_poses):
            self._reset_route()
            self._stop()
            self.on_station = True
            self._holding = True
            print(f"[Drone] {self.id} on station.")
            return

        self._holding = self._route_waiting

    # * ========================================================
    # * RETURN-TO-BASE BEHAVIOR
    # * ========================================================

    def _execute_return(
        self,
        dt: float,
        obstacle_poses: list[Pose] | None = None,
    ) -> None:
        """Navigate back to the base, avoiding obstacles.

        A monitor comes home by its planned route above the roofs; any other
        drone navigates normally (hopping only if stuck).
        """

        if self._route_dest is not None:
            if self._fly_over(dt, obstacle_poses):
                self._reset_route()
                self._stop()
                self.status = RobotStatus.CHARGING
                self.return_completed = True
            return

        if self._navigate_to(self.base_location, dt, obstacle_poses):
            self._stop()
            self.status = RobotStatus.CHARGING
            self.return_completed = True

    # * ========================================================
    # * CHARGING BEHAVIOR
    # * ========================================================

    def run_stored(self, dt: float) -> None:
        """Execute one cycle while the drone is stored at the base.

        A stored drone is not flying, so it charges until full. This must be
        called while stored: run() is only called for deployed drones, so
        without it a drone stored after returning would never recharge.
        """

        if self.status == RobotStatus.ERROR:
            return

        if self.soc < 100.0:
            self.status = RobotStatus.CHARGING
            self._execute_charging(dt)

        elif self.status == RobotStatus.CHARGING:
            self.status = RobotStatus.IDLE

    def stop_for_storage(self) -> None:
        """Abort any active task because the drone is being stored."""

        if self.task_status in (TaskStatus.EXPLORING, TaskStatus.MONITORING):
            self._interrupt_task("Task interrupted: drone was stored.")

        if self.status in (RobotStatus.EXECUTING, RobotStatus.RETURNING):
            self.status = RobotStatus.IDLE

        self._reset_navigation()
        self._reset_route()
        self._monitoring_target = None
        self.on_station = False
        self._stop()

    def _execute_charging(self, dt: float) -> None:
        """Charge the drone and resume its previous task when ready."""

        self.charge_battery(dt)

        if self.soc >= 100.0:
            self.status = RobotStatus.IDLE
