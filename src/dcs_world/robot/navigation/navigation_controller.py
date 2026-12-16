from dataclasses import dataclass, replace
import math

from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry.pose import Pose
from dcs_world.geometry.twist import Twist
from dcs_world.geometry.vector3 import Vector3


@dataclass
class ObstaclePoint:
    """A detected obstacle point, optionally with the surface normal there.

    With a normal, the obstacle pushes the robot away from the surface
    (perpendicular to the wall). Without one, it pushes straight away from
    the point. The normal matters for walls seen at a shallow angle: the hit
    point then lies ahead of the robot along the wall, and pushing away from
    the point would push the robot backwards instead of off the wall.
    """

    position: Vector3
    normal: Vector3 | None = None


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

    # Going around obstacles: a sideways push along the obstacle's edge,
    # as a fraction of max_speed, applied when an obstacle blocks the way.
    tangential_gain: float = 1.0

    # How long the chosen side is kept after losing contact with the obstacle.
    # Bridges a sensor briefly losing it (e.g. at a corner); after that, the
    # side is chosen again for the next obstacle.
    side_hold_time: float = 1.0  # s

    # Face the target while travelling, so the front sensor looks along the
    # path. Within this distance of the target the target's own yaw is used.
    face_target_while_travelling: bool = True
    heading_align_distance: float = 0.3  # m

    # Local-minimum escape (see Drone._navigate_to). The drone escapes
    # vertically only if it is really stuck:
    escape_altitude: float = 2.5           # m, above the tallest building
    stuck_time: float = 3.0                # s barely moving -> stuck
    stuck_min_displacement: float = 0.1    # m of movement that counts as moving
    go_around_timeout: float = 40.0        # s going around without getting closer
    stagnation_min_progress: float = 0.05  # m closer to the target that counts as progress

    # Altitude layers (roofs are at 2.0 m):
    # - cruise_altitude: formation sweeps and single waypoints. Below the
    #   building tops so the side proximity sensors see the buildings (POIs).
    # - station_altitude: monitors hovering on their station, over an
    #   intersection at roof height. Sweep drones pass under them.
    # - escape_altitude: hops, and monitors travelling to and from their
    #   station. 0.5 to 1.0 m above station_altitude: clear of the monitor
    #   below, and within prox_below's reach of it.
    cruise_altitude: float = 1.3           # m
    station_altitude: float = 2.0          # m

    # Vertical guards (see Drone._navigate_to): in normal navigation the drone
    # does not descend while something is closer than this below it.
    below_clearance: float = 0.5           # m
    # A pure vertical climb paused by something above gives up after this.
    climb_wait_timeout: float = 10.0       # s


class NavigationController:
    """Position-based proportional navigation controller."""

    # Switch the side used for going around an obstacle when its direction
    # points more than ~107 degrees away from the target (cosine below this).
    SIDE_SWITCH_ALIGNMENT = -0.3

    # A surface normal is used as the push direction only while the robot is
    # within CORNER_ANGLE of it (in front of the surface). Beyond that the
    # robot is past the end of the face (at a corner): it is pushed straight
    # away from the point instead, turned at most MAX_CORNER_TURN from the
    # normal so that it is always pushed off the surface too.
    CORNER_ANGLE = math.radians(45.0)
    MAX_CORNER_TURN = math.radians(70.0)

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

        # Explicit arguments override the YAML configuration. Fields without
        # an argument (e.g. the escape parameters) keep their YAML value.
        overrides = {
            name: value
            for name, value in {
                "max_speed": max_speed,
                "max_vertical_speed": max_vertical_speed,
                "max_yaw_rate": max_yaw_rate,
                "kp_position": kp_position,
                "kp_yaw": kp_yaw,
                "position_tolerance": position_tolerance,
                "altitude_tolerance": altitude_tolerance,
                "yaw_tolerance": yaw_tolerance,
                "influence_distance": influence_distance,
                "repulsion_gain": repulsion_gain,
            }.items()
            if value is not None
        }

        self.config = replace(config, **overrides)

        # Side (+1 counter-clockwise, -1 clockwise) chosen for going around
        # the current obstacle; 0 when none is chosen. Kept while in contact
        # and for side_hold_time after, so that a sensor briefly losing the
        # obstacle at a corner does not make the drone switch sides.
        self._circulation = 0
        self._time_without_obstacle = 0.0

        # Whether the side was already switched for the current obstacle.
        # The side is switched at most once per obstacle: with several weak
        # obstacles in view (e.g. a wall and another drone) the direction of
        # the summed repulsion swings, and switching every time made the
        # robot flip back and forth in place until it counted as stuck.
        self._side_switched = False

    def reset(self) -> None:
        """Forget the side chosen for going around obstacles."""

        self._circulation = 0
        self._time_without_obstacle = 0.0
        self._side_switched = False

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
        obstacle_poses: list[Pose | ObstaclePoint] | None = None,
        ignore_obstacles_below: float | None = None,
        dt: float = 0.0,
    ) -> Twist:
        """Compute a body-frame velocity command toward the target while avoiding obstacles.

        Args:
            current_pose: Current pose of the robot.
            target_pose: Pose to move toward.
            obstacle_poses: Detected obstacle points in world coordinates,
                as Pose or ObstaclePoint (with an optional surface normal).
            ignore_obstacles_below: If given, obstacle points with a z below
                this value are ignored (e.g. walls beneath a drone flying
                over them).
            dt: Time since the previous call, used to release the chosen
                side for going around after side_hold_time without obstacles.
        """

        # Position error in the world frame
        dx = target_pose.position.x - current_pose.position.x
        dy = target_pose.position.y - current_pose.position.y
        dz = target_pose.position.z - current_pose.position.z

        # Proportional position controller
        vx_world = self.config.kp_position * dx
        vy_world = self.config.kp_position * dy
        vz = self.config.kp_position * dz

        # Saturate the attraction BEFORE adding repulsion. Otherwise a far
        # target (kp * distance, e.g. 2 * 10 m = 20 m/s) dwarfs the repulsion
        # and the obstacle only has an effect a few centimeters from it.
        attraction = math.hypot(vx_world, vy_world)

        if attraction > self.config.max_speed:
            scale = self.config.max_speed / attraction
            vx_world *= scale
            vy_world *= scale

        # --------------------------------------------------
        # OBSTACLE AVOIDANCE (REPULSIVE POTENTIAL FIELD)
        # --------------------------------------------------

        attraction_x, attraction_y = vx_world, vy_world
        repulsion_x, repulsion_y = 0.0, 0.0

        if obstacle_poses:
            influence_distance = self.config.influence_distance
            repulsion_gain = self.config.repulsion_gain

            for obstacle in obstacle_poses:

                if (
                    ignore_obstacles_below is not None
                    and obstacle.position.z < ignore_obstacles_below
                ):
                    continue

                ox = current_pose.position.x - obstacle.position.x
                oy = current_pose.position.y - obstacle.position.y

                distance = math.hypot(ox, oy)

                if distance < influence_distance and distance > 1e-6:

                    strength = repulsion_gain * (
                        1.0 / distance - 1.0 / influence_distance
                    ) / (distance ** 2)

                    # Push direction: off the surface if its normal is known,
                    # otherwise straight away from the point.
                    push_x, push_y = ox / distance, oy / distance

                    normal = getattr(obstacle, "normal", None)

                    if normal is not None:
                        normal_length = math.hypot(normal.x, normal.y)

                        # Ignore normals that are (nearly) vertical, e.g. a
                        # floor or roof: they give no horizontal direction.
                        if normal_length > 0.3:
                            nx = normal.x / normal_length
                            ny = normal.y / normal_length

                            # Make the normal point to the robot's side.
                            if nx * ox + ny * oy < 0.0:
                                nx, ny = -nx, -ny

                            # In front of the surface, push along its normal.
                            # Past the end of the face (at a corner), the
                            # normal pushes the robot straight back even
                            # though it is already beside the corner; push
                            # away from the point instead so that it rounds
                            # the corner.
                            rx, ry = ox / distance, oy / distance
                            angle = math.acos(
                                max(-1.0, min(1.0, nx * rx + ny * ry))
                            )

                            if angle <= self.CORNER_ANGLE:
                                push_x, push_y = nx, ny
                            else:
                                turn = min(angle, self.MAX_CORNER_TURN)
                                if nx * ry - ny * rx < 0.0:
                                    turn = -turn
                                c, s = math.cos(turn), math.sin(turn)
                                push_x = c * nx - s * ny
                                push_y = s * nx + c * ny

                    repulsion_x += strength * push_x
                    repulsion_y += strength * push_y

        # Cap the repulsion at max_speed too. Uncapped, a wall beside the
        # drone (e.g. in a 1 m street between buildings) pushes so hard that,
        # after the final speed limit, almost nothing of the forward motion is
        # left and the drone stalls in the street.
        repulsion = math.hypot(repulsion_x, repulsion_y)

        if repulsion > self.config.max_speed:
            scale = self.config.max_speed / repulsion
            repulsion_x *= scale
            repulsion_y *= scale

        vx_world += repulsion_x
        vy_world += repulsion_y

        # --------------------------------------------------
        # GOING AROUND (TANGENTIAL FIELD)
        # --------------------------------------------------
        # Repulsion alone only pushes straight back, so an obstacle between
        # the drone and its target cancels the attraction and the drone stalls
        # (local minimum). When the obstacle is in the way, push sideways along
        # its edge instead. The side is chosen when an obstacle is first met
        # and kept until the drone is clear of it, so the drone does not flip
        # between sides and keeps following the edge around the obstacle.

        repulsion = math.hypot(repulsion_x, repulsion_y)
        attraction = math.hypot(attraction_x, attraction_y)

        if repulsion > 1e-9:
            self._time_without_obstacle = 0.0
        else:
            self._time_without_obstacle += dt

            if self._time_without_obstacle >= self.config.side_hold_time:
                self._circulation = 0
                self._side_switched = False

        if repulsion > 1e-9 and attraction > 1e-9:
            # Unit vector along the obstacle edge (repulsion rotated 90 deg CCW).
            edge_x = -repulsion_y / repulsion
            edge_y = repulsion_x / repulsion

            # Alignment of the counter-clockwise edge direction with the
            # target direction, from -1 (opposite) to 1 (same).
            toward_target = (
                edge_x * attraction_x + edge_y * attraction_y
            ) / attraction

            if self._circulation == 0:
                # Go around on the side closest to the target direction.
                self._circulation = 1 if toward_target >= 0.0 else -1

            elif (
                not self._side_switched
                and self._circulation * toward_target
                < self.SIDE_SWITCH_ALIGNMENT
            ):
                # The chosen side now leads clearly away from the target (e.g.
                # more walls came into view at a corner): switch sides, once
                # per obstacle. Small misalignments do not switch, so the
                # drone does not flip between sides when both are about
                # equally good.
                self._circulation = -self._circulation
                self._side_switched = True

            # How much the obstacle is in the way: 1 when it is straight
            # between the drone and the target, 0 when it is beside or behind.
            blocking = max(
                0.0,
                -(attraction_x * repulsion_x + attraction_y * repulsion_y)
                / (attraction * repulsion),
            )

            # How close it is: the (capped) repulsion relative to max_speed.
            # A distant obstacle at the edge of the influence zone barely
            # deflects the drone.
            proximity = min(1.0, repulsion / self.config.max_speed)

            tangential = (
                self._circulation
                * self.config.tangential_gain
                * self.config.max_speed
                * blocking
                * proximity
            )

            vx_world += tangential * edge_x
            vy_world += tangential * edge_y

        # --------------------------------------------------
        # LIMIT HORIZONTAL SPEED MAGNITUDE
        # --------------------------------------------------

        speed = math.hypot(vx_world, vy_world)

        if speed > self.config.max_speed:
            scale = self.config.max_speed / speed
            vx_world *= scale
            vy_world *= scale

        # --------------------------------------------------
        # CONVERT WORLD-FRAME VELOCITY INTO THE DRONE'S BODY FRAME
        # --------------------------------------------------

        yaw = current_pose.yaw

        vx_body = math.cos(yaw) * vx_world + math.sin(yaw) * vy_world
        vy_body = -math.sin(yaw) * vx_world + math.cos(yaw) * vy_world

        # Limit vertical speed
        vz = self._clamp(
            vz,
            -self.config.max_vertical_speed,
            self.config.max_vertical_speed,
        )

        # Proportional yaw controller. While travelling, face the target so
        # the front sensor looks along the path; near the target, turn to the
        # target's own yaw.
        yaw_reference = target_pose.yaw

        if (
            self.config.face_target_while_travelling
            and math.hypot(dx, dy) > self.config.heading_align_distance
        ):
            yaw_reference = math.atan2(dy, dx)

        yaw_error = self._wrap_angle(
            yaw_reference - current_pose.yaw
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
