from dataclasses import dataclass

from .robot import RobotConfig


@dataclass
class GroundRobotConfig(RobotConfig):
    """Ground robots (config/ground_robot_config.yaml).

    Shared by the robot and Mission Control (charge and time estimates,
    deployment).
    """

    max_speed: float = 0.4       # m/s
    max_turn_rate: float = 1.2    # rad/s
    turn_gain: float = 2.4        # wheel speed factor for turning (slip)

    charge_use_rate_per_meter: float = 0.2
    charge_use_rate_per_second_idling: float = 0.05  # clearing a building
    battery_reserve: float = 10.0

    # Mission Control's estimates are multiplied by this.
    route_margin: float = 1.5

    # Plan around a street another robot holds after waiting this long (s).
    claim_timeout: float = 8.0

    # No movement for this long (s) while commanded to move: stuck.
    stuck_time: float = 5.0

    # Deployment waits until no robot is this close (m) to the pad.
    pad_clearance: float = 2.5
