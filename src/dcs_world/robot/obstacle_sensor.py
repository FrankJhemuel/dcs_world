"""Measured obstacle positions, as a robot reports them. Pure.

The simulation knows exactly where an obstacle is. A robot doesn't: its
measurement is the true position plus a random error, larger for drones than
for ground robots. Mission Control combines the measurements
(dcs_world.system.obstacle_estimate).
"""

import math
import random
from dataclasses import dataclass

from dcs_world.geometry import Position


@dataclass
class ObstacleSensingConfig:
    """Obstacle measurements (config/obstacle_sensing_config.yaml)."""

    # Standard deviation of the error per axis (m).
    drone_position_std: float = 0.15
    ground_robot_position_std: float = 0.05

    # An obstacle out of view for longer than this (s) is a new sighting.
    sighting_gap: float = 3.0


class ObstacleSensor:
    """Decides when a robot reports an obstacle, and measures its position."""

    def __init__(
        self,
        std: float,
        sighting_gap: float,
        rng: random.Random | None = None,
    ):
        if not (math.isfinite(std) and std > 0):
            raise ValueError("std must be greater than 0.")

        self.std = std
        self.sighting_gap = sighting_gap
        self._rng = rng or random.Random()
        self._last_seen: dict[str, float] = {}

    def sighted(self, obstacle_id: str, now: float) -> bool:
        """Call whenever the obstacle is in view. True once per sighting.

        One measurement per sighting: many in a row from the same place would
        make the estimate look far more certain than it is.
        """

        last = self._last_seen.get(obstacle_id)
        self._last_seen[obstacle_id] = now

        return last is None or now - last > self.sighting_gap

    def measure(self, position: Position) -> tuple[Position, float]:
        """The measured position and its variance (m², per axis)."""

        return (
            Position(
                position.x + self._rng.gauss(0.0, self.std),
                position.y + self._rng.gauss(0.0, self.std),
            ),
            self.std ** 2,
        )
