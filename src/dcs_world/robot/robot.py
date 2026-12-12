from dataclasses import dataclass
import math
import numpy as np
import uuid

from dcs_world.geometry import Pose, Twist, Vector3
from dcs_world.robot.utils.task_status import TaskStatus
from .utils import RobotStatus, DeploymentState
from dcs_world.config.config_loader import ConfigLoader

@dataclass
class RobotConfig:
    """Store the configuration parameters of a robot.

    Attributes:
        id (str): Unique identifier of the robot.
        max_speed (float): Maximum allowed speed of the robot.
        max_accel (float): Maximum allowed acceleration of the robot.
    """
    
    max_speed: float = 1.0
    max_accel: float = 0.5
    charge_use_rate_per_meter: float = 0.1  # Default charge use rate per meter traveled
    
    battery_reserve: float = 15.0  # Default battery reserve percentage
    return_safety_factor: float = 1.3  # Default safety factor for return
    battery_charge_rate: float = 0.5  # Default battery charge rate per second
    charge_use_rate_per_second_idling: float = 0.05  # Default charge use rate per second when idling

class Robot():
    """Represent an abstract robot in the simulated world.

    Attributes:
        charge (float): Current battery charge as a percentage (0–100).
        status (RobotStatus): Current operational status of the robot.
        config (RobotConfig): Configuration parameters of the robot.
    """
    
    ROBOT_TYPE = "Robot"  # Default robot type; subclasses should override this

    def __init__(
        self,
        id: str | None = None,
        init_pose: Pose | None = None,
        init_soc: float = 100.0,
        base_location: Pose | None = None,
        config: RobotConfig | None = None,
    ) -> None:
        """Initialize the robot's state and configuration.

        Args:
            id (str | None, optional): Unique identifier for the robot.
                Defaults to None, which means a unique ID will be generated.
            init_pose (Pose | None, optional): Initial pose of the robot.
                Defaults to None, which means the robot will be initialized at the origin.
            init_soc (float, optional): Initial state of charge as a
                percentage between 0 and 100. Defaults to 100.0.
            config (RobotConfig | None, optional): Robot configuration.
                Must be a RobotConfig instance. Defaults to None.

        Raises:
            TypeError: If a numeric parameter is not an integer or float,
                or if a numeric parameter is a boolean.
            TypeError: If config is not a RobotConfig instance.
            ValueError: If init_charge is outside the range [0, 100].
            ValueError: If config is None.

        Notes:
            The initial position and orientation are converted to floats.
            The robot's initial status is set to RobotStatus.IDLE.
        """

        # Validate numeric inputs
        numeric_params = {
            "init_soc": init_soc,
        }

        for name, value in numeric_params.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise TypeError(f"{name} must be a numeric value.")

        # Validate finite numeric inputs
        if not all(np.isfinite(value) for value in numeric_params.values()):
            raise ValueError("Numeric parameters must be finite.")

        # Validate ranges
        if not 0.0 <= init_soc <= 100.0:
            raise ValueError(
                "Initial state of charge must be between 0 and 100.")

        # Validate configuration
        if config is None:
            raise ValueError("Robot configuration must be provided.")

        if not isinstance(config, RobotConfig):
            raise TypeError("config must be an instance of RobotConfig.")

        # Unique identifier for the robot
        self.id = str(uuid.uuid4()) if id is None else id

        # Initialize state
        if init_pose is None:
            self._pose = Pose.from_coordinates(
                x=0.0,
                y=0.0,
                z=0.0,
                yaw=0.0,
            )
        else:
            self._pose = init_pose.copy()

        self.soc = float(init_soc)
        
        self.status = RobotStatus.IDLE
        self.task_status = TaskStatus.IDLE
        
        self.deployment_state = DeploymentState.STORED

        self._velocity = Twist(
            linear=Vector3(),
            angular=Vector3()
        )  # [vx, vy, omega] in m/s and rad/s

        # Store configuration
        if config is None:
            raise ValueError("Robot configuration must be provided.")
        else:
            if not isinstance(config, RobotConfig):
                raise TypeError("config must be a RobotConfig instance.")

            self.config = config

        # Base location
        self.base_location = (
            base_location.copy()
            if base_location is not None
            else Pose.from_coordinates(x=0.0, y=0.0, z=0.0, yaw=0.0)
        )

        # Battery management
        self.battery_reserve = self.config.battery_reserve
        self.return_safety_factor = self.config.return_safety_factor
        self.max_battery_distance = 100.0 / self.use_rate

        self.observations: list[dict] = []

    def add_observation(self, observation: dict) -> None:
        """Add an observation to the robot's observations list."""
        self.observations.append(observation)

    def clear_observations(self) -> None:
        """Clear the robot's observations list."""
        self.observations.clear()

    # * ========================================================
    # * PROPERTIES
    # * ========================================================
    
    @property
    def pose(self) -> Pose:
        """Return a copy of the robot's current pose.

        Returns:
            Pose: A Pose object containing the current position and orientation of the robot.

        Notes:
            Returning a copy prevents external modifications from directly
            changing the robot's internal pose.
        """
        return self._pose.copy()

    def reset_pose(self, new_pose: Pose) -> None:
        """Reset the robot's pose to a new value.

        Args:
            new_pose (Pose): A Pose object containing the new position and orientation.

        Raises:
            TypeError: If new_pose is not a Pose object.

        Notes:
            This method updates the robot's internal pose.
        """
        if not isinstance(new_pose, Pose):
            raise TypeError("new_pose must be a Pose object.")

        self._pose = new_pose.copy()

    @property
    def velocity(self) -> Twist:
        """Return a copy of the robot's current velocity.

        Returns:
            Twist: A Twist object containing the current velocity components.

        Notes:
            Returning a copy prevents external modifications from directly
            changing the robot's internal velocity.
        """
        return self._velocity.copy()

    @velocity.setter
    def velocity(self, value: Twist) -> None:
        """Set the robot's current velocity.

        Args:
            value (Twist): A Twist object containing the new velocity components.

        Raises:
            TypeError: If value is not a Twist object.

        Notes:
            This method updates the robot's internal velocity.
        """
        if not isinstance(value, Twist):
            raise TypeError("velocity must be a Twist object.")

        self._velocity = value.copy()

    @property
    def use_rate(self) -> float:
        """Return the robot's charge use rate per meter traveled.

        Returns:
            float: The charge use rate in percentage per meter.

        Notes:
            This value is derived from the robot's configuration and
            represents how much battery charge is consumed for each
            meter the robot travels.
        """
        return self.config.charge_use_rate_per_meter

    @property
    def distance_to_base(self) -> float:
        return (
            self.pose.position - self.base_location.position
        ).magnitude


    @property
    def required_return_battery(self) -> float:
        """Estimate the battery required to return to base."""

        return min(
            100.0,
            self.distance_to_base
            * self.use_rate
            * self.return_safety_factor
            + self.battery_reserve,
        )


    @property
    def should_return_to_base(self) -> bool:
        return self.soc <= self.required_return_battery

    # * ========================================================
    # * METHODS
    # * ========================================================

    # ------------------------------------------------------
    # PHYSICS
    # ------------------------------------------------------

    def move(self, cmd_vel: Twist, dt: float) -> None:
        """Update robot pose using body-frame velocity commands."""

        # Validate inputs
        if not isinstance(cmd_vel, Twist):
            raise TypeError("cmd_vel must be a Twist object.")

        if isinstance(dt, bool) or not isinstance(dt, (int, float)):
            raise TypeError("dt must be a numeric value.")

        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be finite and positive.")

        # Current orientation (yaw)
        yaw = self._pose.orientation.z

        # Extract body-frame velocities
        vx_body = cmd_vel.linear.x
        vy_body = cmd_vel.linear.y
        vz_body = cmd_vel.linear.z

        wz = cmd_vel.angular.z

        # Transform body-frame linear velocity into world frame.
        # Plain math is used instead of numpy: this runs every simulation
        # step for every drone, and allocating numpy arrays each call is
        # needless overhead.
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        vx_world = cos_yaw * vx_body - sin_yaw * vy_body
        vy_world = sin_yaw * vx_body + cos_yaw * vy_body

        # Integrate position in world frame
        self._pose.position.x += vx_world * dt
        self._pose.position.y += vy_world * dt
        self._pose.position.z += vz_body * dt

        # Integrate orientation and keep yaw within [-pi, pi]
        new_yaw = self._pose.orientation.z + wz * dt
        self._pose.orientation.z = math.atan2(
            math.sin(new_yaw),
            math.cos(new_yaw)
        )

        # Store commanded velocity
        self._velocity = cmd_vel.copy()

    # ------------------------------------------------------
    # LIFECYCLE
    # ------------------------------------------------------

    def deploy(self):
        if self.deployment_state != DeploymentState.STORED:
            return False

        self.deployment_state = DeploymentState.DEPLOYED
        return True

    def begin_return(self):
        if self.deployment_state != DeploymentState.DEPLOYED:
            return False

        self.deployment_state = DeploymentState.RETURNING
        return True

    def store(self):
        if self.deployment_state not in (
            DeploymentState.DEPLOYED,
            DeploymentState.RETURNING
        ):
            return False

        self.deployment_state = DeploymentState.STORED
        self.status = RobotStatus.IDLE
        return True

    # ------------------------------------------------------
    # BATTERY
    # ------------------------------------------------------
    def deplete_battery(self, dist: float) -> None:
        """Deplete battery based on distance traveled."""

        consumption = dist * self.use_rate
        self.soc = max(0.0, self.soc - consumption)


    def charge_battery(self, dt: float) -> None:
        """Charge the battery over a time interval."""

        self.soc = min(
            100.0,
            self.soc + self.config.battery_charge_rate * dt,
        )