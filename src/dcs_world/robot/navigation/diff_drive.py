"""Wheel speeds of a differential (skid-steer) drive."""

from dcs_world.geometry import Twist


def wheel_speeds(
    velocity: Twist,
    track: float,
    wheel_radius: float,
    turn_gain: float = 1.0,
) -> tuple[float, float]:
    """Left and right wheel speeds (rad/s) for a forward speed and turn rate.

    Args:
        velocity: linear.x (m/s, forward) and angular.z (rad/s, left) are used.
        track: Distance between the left and right wheels (m).
        wheel_radius: Wheel radius (m).
        turn_gain: Factor on the turning part, to make up for wheel slip.
    """
    if track <= 0 or wheel_radius <= 0:
        raise ValueError("track and wheel_radius must be positive.")

    turn = velocity.angular.z * turn_gain * track / 2

    return (
        (velocity.linear.x - turn) / wheel_radius,
        (velocity.linear.x + turn) / wheel_radius,
    )
