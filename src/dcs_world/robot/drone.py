from collections import deque

from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry.pose import Pose
from dcs_world.communication.messages import (
    ExplorationTaskMessage,
    ExplorationResponseMessage,
    ExplorationResponseStatus,
)
from dcs_world.geometry.twist import Twist
from dcs_world.robot.utils.robot_status import RobotStatus

from .robot import Robot, RobotConfig
from .utils.task_status import TaskStatus
from .navigation.navigation_controller import NavigationController


# ============================================================
# DRONE
# ============================================================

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

        # Task management
        self._current_task_id: str | None = None
        self._pending_task_responses: deque[ExplorationResponseMessage] = deque(
        )

        # Flag to indicate if the drone has completed its return to base
        self.return_completed: bool = False
        
        self.base_location.z = self.pose.z  # Ensure the base height is set correctly

    # ========================================================
    # PROPERTIES
    # ========================================================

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

    # ========================================================
    # TASK RESPONSE MANAGEMENT
    # ========================================================

    def consume_task_response(self) -> ExplorationResponseMessage | None:
        """
        Retrieve the next pending task response.

        Responses are consumed exactly once.
        Returns None when there are no pending responses.
        """
        if not self._pending_task_responses:
            return None

        return self._pending_task_responses.popleft()

    def _queue_task_response(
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

    # ========================================================
    # EXPLORATION TASK ASSIGNMENT
    # ========================================================

    def assign_exploration(
        self,
        request: ExplorationTaskMessage,
    ) -> ExplorationResponseMessage:
        """Validate and accept or reject an exploration task."""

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
        self.task_status = TaskStatus.EXECUTING
        self.status = RobotStatus.EXECUTING

        self._select_next_target()

        return ExplorationResponseMessage(
            task_id=request.task_id,
            id=self.id,
            status=ExplorationResponseStatus.ACCEPTED,
            reason="Exploration task accepted.",
        )

    # ========================================================
    # EXPLORATION TARGET MANAGEMENT
    # ========================================================

    def _select_next_target(self) -> None:
        """Select the next target in the exploration sequence."""

        if not self._targets:
            self._current_target = None
            self._complete_task()
            return

        self._current_target = self._targets.popleft()

    def _complete_current_target(self) -> None:
        """Mark the current target as reached and select the next one."""

        if self.task_status != TaskStatus.EXECUTING:
            raise RuntimeError("Drone is not currently executing a task.")

        if self._current_target is None:
            raise RuntimeError("No active exploration target.")

        self._select_next_target()

    # ========================================================
    # TASK COMPLETION AND CANCELLATION
    # ========================================================

    def _complete_task(self) -> None:
        """Complete the current task and queue a completion response."""

        self._queue_task_response(
            status=ExplorationResponseStatus.COMPLETED,
            reason="All exploration targets reached.",
        )

        self._current_task_id = None
        self.task_status = TaskStatus.COMPLETED
        self.status = RobotStatus.IDLE

    def _fail_task(self, reason: str) -> None:
        """Mark the current task as failed and queue a response."""

        self._queue_task_response(
            status=ExplorationResponseStatus.FAILED,
            reason=reason,
        )

        self._targets.clear()
        self._current_target = None
        self._current_task_id = None

        self.task_status = TaskStatus.FAILED

    def cancel_task(self) -> None:
        """Cancel the current task and clear all assigned targets."""

        self._targets.clear()
        self._current_target = None
        self._current_task_id = None

        self.task_status = TaskStatus.IDLE

    # ========================================================
    # MAIN CONTROL LOOP
    # ========================================================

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
            self.status = RobotStatus.RETURNING
            self.task_status = TaskStatus.PAUSED
            
            print(f"\n[Mission Control] Drone {self.id} is returning to base due to low battery.")
            print(f"[Mission Control] Current SOC: {self.soc:.2f}%, Required for return: {self.required_return_battery:.2f}%\n")

        # Execute operational behavior.
        if self.status == RobotStatus.EXECUTING:
            self._execute_exploration(dt, obstacle_poses)

        elif self.status == RobotStatus.RETURNING:
            self._execute_return(dt)

        elif self.status == RobotStatus.CHARGING:
            self._execute_charging(dt)

        # Update battery consumption.
        if self.status in (
            RobotStatus.EXECUTING,
            RobotStatus.RETURNING,
        ):
            delta_pose = self.pose - last_pose
            self.deplete_battery(delta_pose.position.magnitude)

    # ========================================================
    # EXPLORATION BEHAVIOR
    # ========================================================

    def _execute_exploration(self, dt: float, obstacle_poses: list[Pose] | None = None) -> None:
        """Execute one exploration control cycle."""

        if self._current_target is None:
            self._complete_task()
            return

        cmd_vel = self.navigation_controller.compute_velocity(
            current_pose=self.pose,
            target_pose=self._current_target,
            obstacle_poses=obstacle_poses,
        )

        self.move(cmd_vel, dt)

        if self.navigation_controller.is_goal_reached(
            current_pose=self.pose,
            target_pose=self._current_target,
        ):
            self._complete_current_target()

    # ========================================================
    # RETURN-TO-BASE BEHAVIOR
    # ========================================================

    def _execute_return(self, dt: float) -> None:
        """Navigate back to the base."""

        if self.navigation_controller.is_goal_reached(
            current_pose=self.pose,
            target_pose=self.base_location
        ):
            self.move(Twist(linear=(0.0, 0.0, 0.0),
                      angular=(0.0, 0.0, 0.0)), dt)
            self.status = RobotStatus.CHARGING
            self.return_completed = True
            return

        cmd_vel = self.navigation_controller.compute_velocity(
            current_pose=self.pose,
            target_pose=self.base_location
        )

        self.move(cmd_vel, dt)

    # ========================================================
    # CHARGING BEHAVIOR
    # ========================================================

    def _execute_charging(self, dt: float) -> None:
        """Charge the drone and resume its previous task when ready."""

        self.charge_battery(dt)

        if self.soc >= 100.0:
            if self.task_status == TaskStatus.PAUSED:
                self.task_status = TaskStatus.EXECUTING
                self.status = RobotStatus.EXECUTING
            else:
                self.status = RobotStatus.IDLE
