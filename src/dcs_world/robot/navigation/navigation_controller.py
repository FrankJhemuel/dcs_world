from dataclasses import dataclass
import math

from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry.pose import Pose
from dcs_world.geometry.twist import Twist


@dataclass
class NavigationControllerConfig:
    """Configuration parameters for the navigation controller."""

    max_speed: float = 1.0
    max_vertical_speed: float = 0.5
    max_yaw_rate: float = 1.0
    kp_position: float = 1.0
    kp_yaw: float = 1.0
    position_tolerance: float = 0.1
    altitude_tolerance: float = 0.1
    yaw_tolerance: float = 0.1
    influence_distance: float = 1.0
    repulsion_gain: float = 0.2


class NavigationController:
    """Position-based proportional navigation controller."""

    def __init__(
        self,
        max_speed: float | None = None,
        max_vertical_speed: float | None = None,
        max_yaw_rate: float | None = None,
        kp_position: float | None = None,
        kp_yaw: float | None = None,
        position_tolerance: float | None = None,
        altitude_tolerance: float | None = None,
        yaw_tolerance: float | None = None,
        influence_distance: float | None = None,
        repulsion_gain: float | None = None,
    ):
        config = ConfigLoader.load(
            "nav_controller_config.yaml",
            NavigationControllerConfig
        )

        self.config = NavigationControllerConfig(
            max_speed=max_speed if max_speed is not None else config.max_speed,
            max_vertical_speed=max_vertical_speed if max_vertical_speed is not None else config.max_vertical_speed,
            max_yaw_rate=max_yaw_rate if max_yaw_rate is not None else config.max_yaw_rate,
            kp_position=kp_position if kp_position is not None else config.kp_position,
            kp_yaw=kp_yaw if kp_yaw is not None else config.kp_yaw,
            position_tolerance=position_tolerance if position_tolerance is not None else config.position_tolerance,
            altitude_tolerance=altitude_tolerance if altitude_tolerance is not None else config.altitude_tolerance,
            yaw_tolerance=yaw_tolerance if yaw_tolerance is not None else config.yaw_tolerance,
            influence_distance=influence_distance if influence_distance is not None else config.influence_distance,
            repulsion_gain=repulsion_gain if repulsion_gain is not None else config.repulsion_gain,
        )

    @staticmethod
    def _clamp(value: float, minimum: float, maximum: float) -> float:
        return max(minimum, min(value, maximum))

    @staticmethod
    def _wrap_angle(angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def compute_velocity(
        self,
        current_pose: Pose,
        target_pose: Pose,
        obstacle_poses: list[Pose] | None = None
    ) -> Twist:
        """Compute a body-frame velocity command toward the target while avoiding obstacles."""

        # Position error in the world frame
        dx = target_pose.position.x - current_pose.position.x
        dy = target_pose.position.y - current_pose.position.y
        dz = target_pose.position.z - current_pose.position.z

        # Proportional position controller
        vx_world = self.config.kp_position * dx
        vy_world = self.config.kp_position * dy
        vz = self.config.kp_position * dz

        # --------------------------------------------------------
        # Obstacle avoidance (repulsive potential field)
        # --------------------------------------------------------

        if obstacle_poses:
            influence_distance = self.config.influence_distance
            repulsion_gain = self.config.repulsion_gain

            for obstacle in obstacle_poses:

                ox = -obstacle.position.x
                oy = -obstacle.position.y

                distance = math.hypot(ox, oy)

                if distance < influence_distance and distance > 1e-6:

                    strength = repulsion_gain * (
                        1.0 / distance - 1.0 / influence_distance
                    ) / (distance ** 2)

                    vx_world += strength * (ox / distance)
                    vy_world += strength * (oy / distance)

        # --------------------------------------------------------
        # Limit horizontal speed magnitude
        # --------------------------------------------------------

        speed = math.hypot(vx_world, vy_world)

        if speed > self.config.max_speed:
            scale = self.config.max_speed / speed
            vx_world *= scale
            vy_world *= scale

        # --------------------------------------------------------
        # Convert world-frame velocity into the drone's body frame
        # --------------------------------------------------------

        yaw = current_pose.yaw

        vx_body = math.cos(yaw) * vx_world + math.sin(yaw) * vy_world
        vy_body = -math.sin(yaw) * vx_world + math.cos(yaw) * vy_world

        # Limit vertical speed
        vz = self._clamp(
            vz,
            -self.config.max_vertical_speed,
            self.config.max_vertical_speed,
        )

        # Proportional yaw controller
        yaw_error = self._wrap_angle(
            target_pose.yaw - current_pose.yaw
        )

        yaw_rate = self._clamp(
            self.config.kp_yaw * yaw_error,
            -self.config.max_yaw_rate,
            self.config.max_yaw_rate,
        )

        return Twist(
            linear=(vx_body, vy_body, vz),
            angular=(0.0, 0.0, yaw_rate),
        )

    def is_goal_reached(
        self,
        current_pose: Pose,
        target_pose: Pose,
    ) -> bool:
        """Check whether the drone has reached the target pose."""

        dx = target_pose.position.x - current_pose.position.x
        dy = target_pose.position.y - current_pose.position.y
        dz = target_pose.position.z - current_pose.position.z

        horizontal_distance = math.hypot(dx, dy)
        yaw_error = abs(
            self._wrap_angle(target_pose.yaw - current_pose.yaw)
        )

        return (
            horizontal_distance <= self.config.position_tolerance
            and abs(dz) <= self.config.altitude_tolerance
            and yaw_error <= self.config.yaw_tolerance
        )
