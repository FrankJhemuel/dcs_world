from collections import deque
import math

from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry.pose import Pose
from dcs_world.communication.messages import (
    ExplorationTaskMessage,
    ExplorationResponseMessage,
    ExplorationResponseStatus,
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
        """Validate and accept or reject a monitoring task."""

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

        # Update task status.
        self.task_status = TaskStatus.MONITORING
        self.status = RobotStatus.EXECUTING

        return MonitoringResponseMessage(
            task_id=request.task_id,
            id=self.id,
            status=MonitoringResponseStatus.ACCEPTED,
            reason="Monitoring task accepted.",
        )
    
    def _complete_monitoring_task(self) -> None:
        """Complete the monitoring task and queue a response."""

        self._queue_monitoring_response(
            status=MonitoringResponseStatus.COMPLETED,
            reason="Monitoring waypoint reached.",
        )

        self._monitoring_target = None
        self._current_task_id = None

        self.task_status = TaskStatus.COMPLETED
        self.status = RobotStatus.IDLE
        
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

            self._monitoring_target = None

        elif self.task_status == TaskStatus.EXPLORING:

            self._queue_exploration_response(
                status=ExplorationResponseStatus.FAILED,
                reason=reason,
            )

            self._targets.clear()
            self._current_target = None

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

        # Escape state: None (normal navigation), "climb", "transit", "descend".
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

        self.navigation_controller.reset()

    def _stop(self) -> None:
        """Zero the commanded velocity."""

        self._velocity = Twist(
            linear=(0.0, 0.0, 0.0),
            angular=(0.0, 0.0, 0.0),
        )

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

    def _navigate_to(
        self,
        target: Pose,
        dt: float,
        obstacle_poses: list[Pose] | None = None,
    ) -> bool:
        """Move one control step toward a target. Return True when reached.

        Normally the drone follows the potential field: attraction to the
        target, repulsion from obstacles, and a sideways push that takes it
        around obstacles in its way. Only if it is really stuck (see
        _stuck_reason) does it hop over what trapped it:

        1. climb:   rise in place to `escape_altitude` (above the buildings)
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

        # ----------------------------------------------------
        # Normal navigation (potential field + going around)
        # ----------------------------------------------------

        if self._escape_phase is None:

            self.move(
                self.navigation_controller.compute_velocity(
                    current_pose=pose,
                    target_pose=target,
                    obstacle_poses=obstacle_poses,
                    dt=dt,
                ),
                dt,
            )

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

        # ----------------------------------------------------
        # Escape phase 1: climb in place
        # ----------------------------------------------------

        if self._escape_phase == "climb":

            climb_target = Pose.from_coordinates(
                x=self._escape_xy[0],
                y=self._escape_xy[1],
                z=config.escape_altitude,
                yaw=target.yaw,
            )

            self.move(
                self.navigation_controller.compute_velocity(
                    current_pose=pose,
                    target_pose=climb_target,
                    obstacle_poses=obstacle_poses,
                    dt=dt,
                ),
                dt,
            )

            if (
                abs(self.pose.z - config.escape_altitude)
                <= config.altitude_tolerance
            ):
                self._escape_phase = "transit"
                self.navigation_controller.reset()

            return False

        # ----------------------------------------------------
        # Escape phase 2: cross the trap at the escape altitude
        # ----------------------------------------------------

        if self._escape_phase == "transit":

            hop_x, hop_y = self._hop_xy or (target.x, target.y)

            transit_target = Pose.from_coordinates(
                x=hop_x,
                y=hop_y,
                z=config.escape_altitude,
                yaw=target.yaw,
            )

            self.move(
                self.navigation_controller.compute_velocity(
                    current_pose=pose,
                    target_pose=transit_target,
                    obstacle_poses=obstacle_poses,
                    ignore_obstacles_below=(
                        config.escape_altitude - self.ESCAPE_IGNORE_MARGIN
                    ),
                    dt=dt,
                ),
                dt,
            )

            if (
                math.hypot(hop_x - self.pose.x, hop_y - self.pose.y)
                <= config.position_tolerance
            ):
                # Above the intersection (or the target): descend.
                self._escape_phase = "descend"
                self.navigation_controller.reset()
                self._restart_stuck_detection()

            return False

        # ----------------------------------------------------
        # Escape phase 3a: descend at the intersection, then resume
        # ----------------------------------------------------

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

            self.move(
                self.navigation_controller.compute_velocity(
                    current_pose=pose,
                    target_pose=hop_target,
                    obstacle_poses=obstacle_poses,
                    dt=dt,
                ),
                dt,
            )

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

        # ----------------------------------------------------
        # Escape phase 3b: descend onto the target
        # ----------------------------------------------------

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

        self.move(
            self.navigation_controller.compute_velocity(
                current_pose=pose,
                target_pose=target,
                obstacle_poses=obstacle_poses,
                dt=dt,
            ),
            dt,
        )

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
    # * EXPLORATION BEHAVIOR
    # * ========================================================

    def _execute_exploration(self, dt: float, obstacle_poses: list[Pose] | None = None) -> None:
        """Execute one exploration control cycle."""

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
        """Execute one monitoring control cycle."""

        if self._monitoring_target is None:
            self._complete_monitoring_task()
            return

        if self._navigate_to(self._monitoring_target, dt, obstacle_poses):
            self._complete_monitoring_task()

    # * ========================================================
    # * RETURN-TO-BASE BEHAVIOR
    # * ========================================================

    def _execute_return(
        self,
        dt: float,
        obstacle_poses: list[Pose] | None = None,
    ) -> None:
        """Navigate back to the base, avoiding obstacles."""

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
        self._stop()

    def _execute_charging(self, dt: float) -> None:
        """Charge the drone and resume its previous task when ready."""

        self.charge_battery(dt)

        if self.soc >= 100.0:
            self.status = RobotStatus.IDLE
