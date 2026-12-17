"""Mission Control's estimate of where an obstacle is. Pure.

Every report is a measured position with its variance. They are combined by
weighting each with 1 / variance, so a ground robot's report counts more than
a drone's. This is a Kalman filter for something that doesn't move.
"""

import math
from dataclasses import dataclass, field

from dcs_world.geometry import Position


@dataclass(frozen=True)
class ObstacleEstimate:
    """Frozen: the menu reads it while the main loop replaces it."""

    position: Position
    variance: float   # m², the same in x and y
    reports: dict[str, int] = field(default_factory=dict)   # per robot ID

    @staticmethod
    def validate(position: Position, variance: float | None) -> None:
        """Raise ValueError if this can't be used as a measurement."""

        if variance is None or not (math.isfinite(variance) and variance > 0):
            raise ValueError(f"Invalid variance: {variance}.")

        if not (math.isfinite(position.x) and math.isfinite(position.y)):
            raise ValueError(f"Invalid position: {position}.")

    @classmethod
    def first(
        cls, robot_id: str, position: Position, variance: float
    ) -> "ObstacleEstimate":
        cls.validate(position, variance)
        return cls(position, variance, {robot_id: 1})

    def updated(
        self, robot_id: str, position: Position, variance: float
    ) -> "ObstacleEstimate":
        """The estimate with one more measurement."""

        self.validate(position, variance)

        gain = self.variance / (self.variance + variance)

        return ObstacleEstimate(
            position=Position(
                self.position.x + gain * (position.x - self.position.x),
                self.position.y + gain * (position.y - self.position.y),
            ),
            variance=(1.0 - gain) * self.variance,
            reports={
                **self.reports, robot_id: self.reports.get(robot_id, 0) + 1
            },
        )

    @property
    def margin(self) -> float:
        """The true x is within this (m) of the estimate with a probability
        of 95 %, and so is the true y."""

        return 1.96 * math.sqrt(self.variance)
