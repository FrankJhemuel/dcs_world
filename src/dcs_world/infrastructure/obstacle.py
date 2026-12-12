import uuid

from dcs_world.geometry.position import Position


class Obstacle:
    """A ground obstacle standing on a road segment."""

    def __init__(self, position: Position, id: str | None = None) -> None:
        """Initialize an obstacle with its position and identifier.

        Args:
            position (Position): The position of the obstacle on the road.
            id (str, optional): The unique identifier of the obstacle. It is
                also the obstacle's alias in the CoppeliaSim scene. Defaults
                to a random identifier.
        """
        if not isinstance(position, Position):
            raise TypeError("position must be a Position instance.")

        self.position: Position = position
        self.id: str = uuid.uuid4().hex if id is None else id

    def __str__(self) -> str:
        """Return a string representation of the obstacle."""
        return f"Obstacle(id={self.id}, position={self.position})"
