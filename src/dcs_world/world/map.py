from dataclasses import dataclass
import random

from dcs_world.infrastructure import Building, Obstacle, RoadNetwork
from dcs_world.geometry.position import Position
from dcs_world.config.config_loader import ConfigLoader

# Where an obstacle stands along its road segment (fractions of its length).
# Keeps it clear of the intersections: with 0.5 m obstacles on 2 m segments,
# 0.45 m stays free around every intersection's centre, enough for a ground
# robot to turn there.
OBSTACLE_ROAD_RANGE = (0.35, 0.65)


@dataclass
class MapConfig:
    """Configuration parameters for procedural map generation."""

    seed: int = 42

    rows: int = 10
    cols: int = 10
    spacing: float = 2.0

    building_probability: float = 0.6
    obstacle_probability: float = 0.2

    road_width: float = 0.5
    road_height: float = 0.01

    building_min_size: float = 0.5*2
    building_max_size: float = 0.5*2
    building_height: float = 2.0

    obstacle_size: float = 0.5

    ground_height: float = 0.2

    road_clearance: float = 0.001

    building_opacity: float = 0.5


class Map:
    """Map representation for a DCS World scenario."""

    def __init__(self, config: MapConfig = None):
        self.config = config or ConfigLoader.load(
            "map_config.yaml",
            MapConfig
        )

        self.buildings: list[Building] = []
        self.road_network: RoadNetwork = RoadNetwork()
        self.obstacles: list[Obstacle] = []

    def generate_map(
        self,
        config: MapConfig | None = None,
        seed: int | None = None,
    ) -> None:
        """
        Generate a stochastic, reproducible grid map.

        Args:
            config: Optional configuration parameters for map generation.

        Notes:
            - The road network contains grid intersections and connections.
            - Buildings are placed at block centers.
            - Obstacles are placed along connections between intersections.
            - Existing map contents are replaced.
        """
        if config is not None:
            self.config = config
        if seed is not None:
            self.config.seed = seed

        config = self.config

        seed_ = config.seed
        rows = config.rows
        cols = config.cols
        spacing = config.spacing
        building_probability = config.building_probability
        obstacle_probability = config.obstacle_probability
        building_min_size = config.building_min_size
        building_max_size = config.building_max_size

        if rows < 1 or cols < 1:
            raise ValueError("rows and cols must be positive.")

        if spacing <= 0:
            raise ValueError("spacing must be positive.")

        if not 0.0 <= building_probability <= 1.0:
            raise ValueError(
                "building_probability must be between 0 and 1."
            )

        if not 0.0 <= obstacle_probability <= 1.0:
            raise ValueError(
                "obstacle_probability must be between 0 and 1."
            )

        if not (
            0 < building_min_size <= building_max_size < spacing
        ):
            raise ValueError(
                "Building dimensions must be positive, ordered, "
                "and smaller than the road spacing."
            )

        rng = random.Random(seed_)

        # Reset the map.
        self.buildings.clear()
        self.obstacles.clear()
        self.road_network = RoadNetwork()

        # Generate grid intersections.
        intersections = [
            [
                Position(col * spacing, row * spacing)
                for col in range(cols + 1)
            ]
            for row in range(rows + 1)
        ]

        # Register all intersections in the road network.
        for row in intersections:
            for intersection in row:
                self.road_network.add_intersection(intersection)

        # Connect adjacent horizontal intersections.
        for row in range(rows + 1):
            for col in range(cols):
                self.road_network.connect_intersections(
                    intersections[row][col],
                    intersections[row][col + 1],
                )

        # Connect adjacent vertical intersections.
        for row in range(rows):
            for col in range(cols + 1):
                self.road_network.connect_intersections(
                    intersections[row][col],
                    intersections[row + 1][col],
                )

        building_seed = self.config.seed
        building_index = 1
        # Generate buildings at block centers.
        for row in range(rows):
            for col in range(cols):
                if rng.random() >= building_probability:
                    continue

                center = Position(
                    (col + 0.5) * spacing,
                    (row + 0.5) * spacing,
                )

                # Adapt this constructor to your Building class.
                building = Building(
                    position=center, id=f"building_{building_index}")
                building.set_poi_status_random(seed=building_seed)

                # Increment the building index and seed for the next building.
                building_index += 1
                building_seed += 1

                self.add_building(building)

        # Obstacle IDs are also their aliases in the CoppeliaSim scene, like
        # building IDs, so detections can be matched to the map.
        obstacle_index = 1

        # Generate obstacles on horizontal road segments.
        for row in range(rows + 1):
            for col in range(cols):
                if rng.random() >= obstacle_probability:
                    continue

                start = intersections[row][col]
                end = intersections[row][col + 1]

                # Place the obstacle between the intersections.
                t = rng.uniform(*OBSTACLE_ROAD_RANGE)

                position = Position(
                    start.x + t * (end.x - start.x),
                    start.y + t * (end.y - start.y),
                )

                self.add_obstacle(
                    Obstacle(position=position, id=f"obstacle_{obstacle_index}")
                )
                obstacle_index += 1

        # Generate obstacles on vertical road segments.
        for row in range(rows):
            for col in range(cols + 1):
                if rng.random() >= obstacle_probability:
                    continue

                start = intersections[row][col]
                end = intersections[row + 1][col]

                # Place the obstacle between the intersections.
                t = rng.uniform(*OBSTACLE_ROAD_RANGE)

                position = Position(
                    start.x + t * (end.x - start.x),
                    start.y + t * (end.y - start.y),
                )

                self.add_obstacle(
                    Obstacle(position=position, id=f"obstacle_{obstacle_index}")
                )
                obstacle_index += 1

    # * ========================================================
    # * CRUD
    # * ========================================================

    # ------------------------------------------------------
    # OBSTACLES
    # ------------------------------------------------------

    def add_obstacle(self, obstacle: Obstacle) -> None:
        """Add an obstacle to the map (ignored if one is already there)."""
        if not isinstance(obstacle, Obstacle):
            raise TypeError("Expected an Obstacle instance.")
        if self.get_obstacle(obstacle.position) is None:
            self.obstacles.append(obstacle)

    def get_obstacle(self, position: Position) -> Obstacle | None:
        """Retrieve the obstacle at a specific position, or None."""
        for obstacle in self.obstacles:
            if obstacle.position == position:
                return obstacle
        return None

    def get_obstacle_by_id(self, obstacle_id: str) -> Obstacle | None:
        """Retrieve an obstacle by its unique identifier, or None."""
        for obstacle in self.obstacles:
            if obstacle.id == obstacle_id:
                return obstacle
        return None

    # ------------------------------------------------------
    # BUILDINGS
    # ------------------------------------------------------

    def add_building(self, building: Building) -> None:
        """Add a building to the map."""
        if not isinstance(building, Building):
            raise TypeError("Expected a Building instance.")

        self.buildings.append(building)

    def get_building(self, position: Position) -> Building | None:
        """Retrieve a building at a specific position.

        Args:
            position: The position to check for a building.

        Returns:
            The building at the specified position, or None if no
            building exists there.
        """
        for building in self.buildings:
            if building.position == position:
                return building
        return None
    
    def get_building_by_id(self, building_id: str) -> Building | None:
        """Retrieve a building by its unique identifier.

        Args:
            building_id: The unique identifier of the building.

        Returns:
            The building with the specified ID, or None if no
            building exists with that ID.
        """
        for building in self.buildings:
            if building.id == building_id:
                return building
        return None

    # ------------------------------------------------------
    # ROAD NETWORK
    # ------------------------------------------------------

    def add_road_intersection(self, intersection: Position) -> None:
        """Add an intersection to the road network."""
        if not isinstance(intersection, Position):
            raise TypeError("Expected a Position instance.")

        self.road_network.add_intersection(intersection)

    def load_road_network(
        self,
        roads: list[Position] | RoadNetwork,
    ) -> None:
        """Load intersections into the road network."""
        if isinstance(roads, RoadNetwork):
            self.road_network = roads
        elif isinstance(roads, list):
            self.road_network = RoadNetwork()

            for intersection in roads:
                self.add_road_intersection(intersection)
        else:
            raise TypeError(
                "Expected a list of intersections or a RoadNetwork instance."
            )
