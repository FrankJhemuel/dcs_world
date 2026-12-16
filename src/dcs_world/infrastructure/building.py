from dataclasses import dataclass
import random
import uuid

from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry.position import Position


@dataclass
class POIStatus:
    """A class representing the point of interest (POI) status of a building."""

    is_poi: bool = False
    n_civ: int = 0
    clear_time: float = 0.0
    can_collapse: bool = False


@dataclass
class BuildingConfig:
    """Configuration parameters for building generation."""
    is_poi_probability: float = 0.5
    n_civ_range: tuple[int, int] = (0, 10)
    clear_time_range: tuple[float, float] = (20.0, 60.0)
    can_collapse_probability: float = 0.3


class Building:
    """A class representing a building in the simulated world."""

    def __init__(self,
                 position: Position,
                 poi_status: POIStatus | None = None,
                 config: BuildingConfig | None = None,
                 id: str | None = None
                 ) -> None:
        """Initialize a building with its position and default point of interest (POI) status.

        Args:
            position (Position): The position of the building in the simulated world.
            poi_status (POIStatus, optional): The point of interest (POI) status of the building. Defaults to None.
            config (BuildingConfig, optional): The configuration for the building. Defaults to None.
            id (str, optional): The unique identifier for the building. Defaults to None.
        """
        if not isinstance(position, Position):
            raise TypeError("position must be a Position instance.")

        self.position: Position = position

        if id is None:
            self.id = uuid.uuid4().hex
        else:
            self.id = id

        if config is None:
            self.config = ConfigLoader.load(
                "building_config.yaml",
                BuildingConfig
            )
        else:
            if not isinstance(config, BuildingConfig):
                raise TypeError("config must be a BuildingConfig instance.")

            self.config = config

        if poi_status is None:
            self.poi_status: POIStatus = POIStatus()
        else:
            if not isinstance(poi_status, POIStatus):
                raise TypeError("poi_status must be a POIStatus instance.")
            self.poi_status: POIStatus = poi_status

    def set_poi_status_random(self, seed: int | None = None) -> None:
        """Randomly set the point of interest (POI) status of the building.

        Args:
            seed (int, optional): Seed for the random number generator. Defaults to None.
        """
        if seed is not None:
            rng = random.Random(seed)
        else:
            rng = random.Random()

        self.poi_status.is_poi = rng.random() < self.config.is_poi_probability

        if self.poi_status.is_poi:
            self.poi_status.n_civ = rng.randint(*self.config.n_civ_range)
            self.poi_status.clear_time = rng.uniform(
                *self.config.clear_time_range)
            self.poi_status.can_collapse = rng.random() < self.config.can_collapse_probability

    @classmethod
    def with_poi_status(cls, position: Position, poi_status: POIStatus) -> "Building":
        """Create a building with a specified point of interest (POI) status.

        Args:
            position (Position): The position of the building in the simulated world.
            poi_status (POIStatus): A POIStatus instance containing the POI status of the building.

        Returns:
            Building: An instance of the Building class with the specified POI status.

        Raises:
            TypeError: If poi_status is not a POIStatus instance.

        Notes:
            You can use the static method `generate_building_poi_status` to create a valid poi_status dictionary.
        """
        building = cls(position)
        building.set_poi_status(poi_status)

        return building

    def set_poi_status(self, poi_status: POIStatus) -> None:
        """Set the point of interest (POI) status of the building.

        Args:
            poi_status (POIStatus): A POIStatus instance containing the POI status of the building.
                Expected attributes are "is_poi", "n_civ", "clear_time", and "can_collapse".

        Raises:
            TypeError: If poi_status is not a POIStatus instance.
        """
        if not isinstance(poi_status, POIStatus):
            raise TypeError("poi_status must be a POIStatus instance.")

        self.poi_status = poi_status.copy()

    def update_poi_status(self, key: str, value: int | float | bool) -> None:

        if not hasattr(self.poi_status, key):
            raise KeyError(f"Invalid key '{key}' for POI status.")

        setattr(self.poi_status, key, value)

    @staticmethod
    def generate_building_poi_status(is_poi: bool = False, n_civ: int = 0, clear_time: float = 0., can_collapse: bool = False) -> POIStatus:
        """Generate a POIStatus instance representing the POI status of a building.

        Args:
            is_poi (bool): Whether the building is a point of interest.
            n_civ (int, optional): Number of civilians in the building. Defaults to 0.
            clear_time (float, optional): Time taken to clear the building. Defaults to 0.0.
            can_collapse (bool, optional): Whether the building can collapse. Defaults to False.

        Returns:
            POIStatus: A POIStatus instance containing the POI status of the building.

        Notes:
            This method is useful for creating a valid poi_status dictionary to be used with the `set_poi_status` method or the `with_poi_status` class method.
        """
        if not isinstance(is_poi, bool) or not isinstance(can_collapse, bool) or not isinstance(n_civ, int) or not isinstance(clear_time, (int, float)):
            raise TypeError(
                "Invalid types for POI status parameters. Expected types are: is_poi (bool), n_civ (int), clear_time (float), can_collapse (bool).")

        return POIStatus(
            is_poi=is_poi,
            n_civ=n_civ,
            clear_time=clear_time,
            can_collapse=can_collapse
        )

    def __str__(self) -> str:
        """Return a string representation of the building."""
        return f"Building(position={self.position}, poi_status={self.poi_status})"
