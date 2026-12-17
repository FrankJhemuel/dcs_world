import math
import time
from dataclasses import dataclass, field

from dcs_world.geometry import Position
from dcs_world.geometry.pose import Pose
from dcs_world.config.config_loader import ConfigLoader
from dcs_world.robot.formation import FormationConfig, area_rows, required_soc
from dcs_world.robot.navigation.navigation_controller import (
    NavigationControllerConfig,
)
from dcs_world.robot.ground_robot_config import GroundRobotConfig
from dcs_world.robot.robot import RobotConfig
from dcs_world.robot.utils.deployment_state import DeploymentState
from dcs_world.robot.utils.robot_status import RobotStatus
from dcs_world.robot.utils.task_status import TaskStatus
from dcs_world.system.model.civilian_model import CivilianModel
from dcs_world.system.model.obstacle_model import ObstacleModel
from dcs_world.system.model.poi_model import POIModel
from dcs_world.world import Map
from dcs_world.system.model.robot_model import RobotModel
from dcs_world.system.obstacle_estimate import ObstacleEstimate


@dataclass
class SweepOption:
    """Drones eligible for a formation sweep with n members.

    required_soc is the charge (%) a member needs, estimated for the worst
    slot (the highest among the candidates, which differ only by where they
    start). eligible is sorted by charge, highest first. ineligible maps the
    candidates with too little charge to (their charge, the charge they need).
    """

    n: int
    # None when no candidate is left to estimate for (a monitoring task being
    # resized while every other drone is busy: only its own drones are listed).
    required_soc: float | None
    eligible: list[str] = field(default_factory=list)
    ineligible: dict[str, tuple[float, float]] = field(default_factory=dict)

    @property
    def feasible(self) -> bool:
        return len(self.eligible) >= self.n


class MissionControl:
    """Central system for managing robots, missions, and environmental information."""

    def __init__(self):
        """Initialize the mission control system and its managed entities."""

        # * ====================================================
        # * ROBOT MANAGEMENT
        # * ====================================================

        self.drones: dict[str, RobotModel] = {}
        self.ground_robots: dict[str, RobotModel] = {}

        # * ====================================================
        # * ENVIRONMENT MODEL
        # * ====================================================

        self.map = Map()
        self.map.generate_map()

        # Altitude for planned waypoints. A fixed altitude, not the drone's
        # current one: a drone still high after hopping over an obstacle
        # would otherwise get every new waypoint at that height.
        self.nav_config: NavigationControllerConfig = ConfigLoader.load(
            "nav_controller_config.yaml",
            NavigationControllerConfig,
        )
        self.cruise_altitude: float = self.nav_config.cruise_altitude

        # Monitors hover on their station at roof height, above the sweep.
        self.station_altitude: float = self.nav_config.station_altitude

        # Battery estimate for formation sweeps.
        self.drone_config: RobotConfig = ConfigLoader.load(
            "drone_config.yaml",
            RobotConfig,
        )
        self.formation_config: FormationConfig = ConfigLoader.load(
            "formation_config.yaml",
            FormationConfig,
        )
        self.ground_robot_config: GroundRobotConfig = ConfigLoader.load(
            "ground_robot_config.yaml",
            GroundRobotConfig,
        )

        # * ====================================================
        # * ENVIRONMENTAL OBSERVATIONS
        # * ====================================================

        # Civilians found, one entry per cleared building.
        self.civilians: list[CivilianModel] = []
        self.cleared: set[str] = set()   # building IDs
        # The latest detection of each obstacle, and where the obstacle is
        # according to all measurements so far.
        self.obstacles: dict[str, ObstacleModel] = {}
        self.obstacle_estimates: dict[str, ObstacleEstimate] = {}
        self.pois: dict[str, POIModel] = {}

    # * ========================================================
    # * MISSION CONTROL
    # * ========================================================

    @property
    def all_robots(self) -> dict[str, RobotModel]:
        """Return a combined dictionary containing all registered robots."""

        return {
            **self.drones,
            **self.ground_robots
        }

    @property
    def points_of_interest(self) -> dict[str, POIModel]:
        """Return all registered points of interest."""

        return self.pois

    @property
    def obstacle_positions(self) -> list[Position]:
        """Return the map positions of all registered obstacles.

        The map positions, not the estimates: an imprecise estimate must not
        open or block a street. Ready to hand to PathPlanner.add_obstacle when
        planning ground robot routes.
        """

        return [
            self.map.get_obstacle_by_id(obstacle_id).position
            for obstacle_id in self.obstacles
        ]

    # * ========================================================
    # * ROBOT MANAGEMENT - TASKS
    # * ========================================================

    def ground_candidates(self) -> dict[str, RobotModel]:
        """Ground robots that could get a task, whatever their charge: stored
        ones (idle or charging) and deployed ones without a task."""

        return {
            robot_id: robot
            for robot_id, robot in self.ground_robots.items()
            if (
                robot.deployment_state == DeploymentState.STORED
                and robot.status in (RobotStatus.IDLE, RobotStatus.CHARGING)
            ) or (
                robot.deployment_state == DeploymentState.DEPLOYED
                and robot.status == RobotStatus.IDLE
            )
        }

    def get_available_robots_for_task(
        self,
        robot_type: str | None = None
    ) -> dict[str, RobotModel]:
        """Return deployed robots that can accept a new task."""

        self._validate_robot_type(robot_type)

        available_task_states = (
            TaskStatus.IDLE,
            TaskStatus.COMPLETED,
            TaskStatus.FAILED
        )

        return {
            robot_id: robot
            for robot_id, robot in self.all_robots.items()
            if robot.deployment_state == DeploymentState.DEPLOYED
            and robot.status not in (
                RobotStatus.CHARGING,
                RobotStatus.RETURNING,
                RobotStatus.ERROR
            )
            and robot.task_status in available_task_states
            and (robot_type is None or robot.robot_type == robot_type)
        }

    # * ========================================================
    # * TASKS
    # * ========================================================

    # ------------------------------------------------------
    # EXPLORATION
    # ------------------------------------------------------

    # The drones plan a formation sweep themselves (dcs_world.robot.
    # formation). Mission Control only picks drones with enough charge.

    def sweep_candidates(self) -> dict[str, RobotModel]:
        """Drones that could join a formation sweep, whatever their charge.

        Stored drones that are idle or still charging (a deployed drone stops
        charging), and deployed drones free for a new task.
        """

        candidates = {
            drone_id: drone
            for drone_id, drone in self.drones.items()
            if drone.deployment_state == DeploymentState.STORED
            and drone.status in (RobotStatus.IDLE, RobotStatus.CHARGING)
        }

        candidates.update(self.get_available_robots_for_task("Drone"))

        return candidates

    def required_sweep_soc(
        self,
        drone: RobotModel,
        area: tuple[float, float, float, float],
        n: int,
    ) -> float:
        """Charge (%) the drone needs for a sweep of the area with n members.

        From the drone's position through the longest slot route and back to
        its base, x consumption x energy_margin + battery_reserve.
        """

        home = drone.base_location or drone.pose

        return required_soc(
            start_xy=(drone.pose.x, drone.pose.y),
            home_xy=(home.x, home.y),
            area=area,
            n=n,
            map_config=self.map.config,
            altitude=self.cruise_altitude,
            use_rate_per_meter=self.drone_config.charge_use_rate_per_meter,
            energy_margin=self.formation_config.energy_margin,
            battery_reserve=self.drone_config.battery_reserve,
        )

    def sweep_options(
        self,
        area: tuple[float, float, float, float],
    ) -> list[SweepOption]:
        """Eligible and ineligible drones for every possible formation size.

        A larger formation gives each member fewer rows, so it needs less
        charge per drone. At most one member per intersection row.
        """

        self.validate_exploration_area(area)

        candidates = self.sweep_candidates()
        max_n = min(len(candidates), len(area_rows(area, self.map.config)))

        options = []

        for n in range(1, max_n + 1):
            requirements = {
                drone_id: self.required_sweep_soc(drone, area, n)
                for drone_id, drone in candidates.items()
            }

            option = SweepOption(n=n, required_soc=max(requirements.values()))

            for drone_id, drone in sorted(
                candidates.items(), key=lambda item: -item[1].soc
            ):
                if drone.soc >= requirements[drone_id]:
                    option.eligible.append(drone_id)
                else:
                    option.ineligible[drone_id] = (
                        drone.soc,
                        requirements[drone_id],
                    )

            options.append(option)

        return options

    def select_sweep_drones(
        self,
        area: tuple[float, float, float, float],
        n: int,
    ) -> list[str]:
        """The n eligible drones with the most charge."""

        options = {option.n: option for option in self.sweep_options(area)}
        option = options.get(n)

        if option is None:
            raise ValueError(
                f"A formation of {n} is not possible "
                f"(at most {max(options, default=0)})."
            )

        if not option.feasible:
            raise ValueError(
                f"Only {len(option.eligible)} drones have enough charge for "
                f"a formation of {n} ({option.required_soc:.1f}% needed)."
            )

        return option.eligible[:n]

    def validate_exploration_area(
        self,
        exploration_area: tuple[float, float, float, float],
    ):
        x_min, x_max, y_min, y_max = exploration_area

        map_x_min, map_x_max, map_y_min, map_y_max = self.get_exploration_bounds()

        if x_min >= x_max or y_min >= y_max:
            raise ValueError("Exploration area must have positive dimensions.")

        if (
            x_min < map_x_min
            or x_max > map_x_max
            or y_min < map_y_min
            or y_max > map_y_max
        ):
            raise ValueError("Exploration area must be within map boundaries.")

    def get_exploration_bounds(self) -> tuple[float, float, float, float]:
        config = self.map.config

        x_min = 0.0
        x_max = config.cols * config.spacing

        y_min = 0.0
        y_max = config.rows * config.spacing

        return x_min, x_max, y_min, y_max

    def divide_area(
        self,
        drone_ids: list[str],
        area_of_interest: tuple[float, float, float, float],
    ) -> dict[str, tuple[float, float, float, float]]:

        if not drone_ids:
            raise ValueError("At least one drone must be specified.")

        x_min, x_max, y_min, y_max = area_of_interest

        n = len(drone_ids)

        # Find a grid configuration close to square.
        n_cols = math.ceil(math.sqrt(n))
        n_rows = math.ceil(n / n_cols)

        cell_width = (x_max - x_min) / n_cols
        cell_height = (y_max - y_min) / n_rows

        regions = {}

        for i, drone_id in enumerate(drone_ids):
            row = i // n_cols
            col = i % n_cols

            region_x_min = x_min + col * cell_width
            region_x_max = region_x_min + cell_width

            region_y_min = y_min + row * cell_height
            region_y_max = region_y_min + cell_height

            regions[drone_id] = (
                region_x_min,
                region_x_max,
                region_y_min,
                region_y_max,
            )

        return regions

    def assign_intersections_to_regions(
        self,
        regions: dict[str, tuple[float, float, float, float]],
    ) -> dict[str, list[Position]]:

        intersections = self.map.road_network.get_intersections()

        assignments = {drone_id: [] for drone_id in regions}

        for intersection in intersections:
            for drone_id, (x_min, x_max, y_min, y_max) in regions.items():

                inside_x = x_min <= intersection.x < x_max
                inside_y = y_min <= intersection.y < y_max

                # Include the outermost maximum boundaries.
                if x_max == max(r[1] for r in regions.values()):
                    inside_x = x_min <= intersection.x <= x_max

                if y_max == max(r[3] for r in regions.values()):
                    inside_y = y_min <= intersection.y <= y_max

                if inside_x and inside_y:
                    assignments[drone_id].append(intersection)
                    break

        return assignments

    # ------------------------------------------------------
    # POI HANDLING
    # ------------------------------------------------------

    def register_poi(self, poi_model: POIModel) -> None:
        """Register a building as a point of interest at the given position."""

        building = self.map.get_building_by_id(poi_model.building_id)

        if building is None:
            raise ValueError(
                f"No building found with ID '{poi_model.building_id}'.")

        if not building.poi_status.is_poi:
            # Building is not marked as a point of interest. Check is done here instead of in the drone to avoid unnecessary communication overhead.
            return

        self.pois[poi_model.building_id] = poi_model

    @property
    def open_pois(self) -> list[str]:
        """IDs of the POIs not cleared yet."""

        return [poi for poi in self.pois if poi not in self.cleared]

    def register_civilians(self, civilian_model: CivilianModel) -> None:
        """Store what was found in a building (the latest report counts)."""

        self.civilians = [
            known for known in self.civilians
            if known.building_position != civilian_model.building_position
        ]
        self.civilians.append(civilian_model)

    def civilians_in(self, building_id: str) -> int | None:
        """Civilians found in a building, or None if nothing was reported."""

        building = self.map.get_building_by_id(building_id)

        for found in self.civilians:
            if found.building_position == building.position:
                return found.n_civilians

        return None

    # ------------------------------------------------------
    # OBSTACLE HANDLING
    # ------------------------------------------------------

    def register_obstacle(self, obstacle_model: ObstacleModel) -> None:
        """Register a detected obstacle (one entry per map obstacle).

        A measured position improves the obstacle's estimate. Raises
        ValueError, and stores nothing, if the obstacle is not on the map or
        the measurement is invalid.
        """

        if self.map.get_obstacle_by_id(obstacle_model.obstacle_id) is None:
            raise ValueError(
                f"No obstacle found with ID '{obstacle_model.obstacle_id}'.")

        if obstacle_model.position is not None:
            self._update_estimate(obstacle_model)

        self.obstacles[obstacle_model.obstacle_id] = obstacle_model

    def _update_estimate(self, measured: ObstacleModel) -> None:
        estimate = self.obstacle_estimates.get(measured.obstacle_id)
        add = ObstacleEstimate.first if estimate is None else estimate.updated

        self.obstacle_estimates[measured.obstacle_id] = add(
            measured.id, measured.position, measured.variance
        )

    # ------------------------------------------------------
    # MONITORING
    # ------------------------------------------------------

    def monitoring_points(
        self,
        area_of_interest: tuple[float, float, float, float],
        n: int,
    ) -> list[Pose]:
        """The n monitoring stations of an area, at the station altitude.

        The area is split into n regions (a grid close to square), and each
        region's station is its road intersection nearest to the region's
        centre. Fewer points come back if some region has no intersection.
        """

        if n < 1:
            raise ValueError("At least one monitoring point is needed.")

        self.validate_monitoring_area(area_of_interest)

        regions = self.divide_area([str(k) for k in range(n)], area_of_interest)

        waypoints = self.generate_monitoring_waypoints(regions)

        return [waypoints[str(k)] for k in range(n) if str(k) in waypoints]

    def validate_monitoring_area(
        self,
        area_of_interest: tuple[float, float, float, float],
    ) -> None:
        """Validate the specified area of interest for monitoring."""

        x_min, x_max, y_min, y_max = area_of_interest

        map_x_min, map_x_max, map_y_min, map_y_max = self.get_exploration_bounds()

        if x_min >= x_max or y_min >= y_max:
            raise ValueError("Area of interest must have positive dimensions.")

        if (
            x_min < map_x_min
            or x_max > map_x_max
            or y_min < map_y_min
            or y_max > map_y_max
        ):
            raise ValueError("Area of interest must be within map boundaries.")

    def generate_monitoring_waypoints(
        self,
        regions: dict[str, tuple[float, float, float, float]]
    ) -> dict[str, Pose]:
        """One monitoring station per region, keyed like the regions."""

        assignments = self.assign_intersections_to_regions(regions)

        waypoints = {}

        for drone_id, intersections in assignments.items():

            if not intersections:
                continue

            x_min, x_max, y_min, y_max = regions[drone_id]

            center_x = (x_min + x_max) / 2
            center_y = (y_min + y_max) / 2

            selected = min(
                intersections,
                key=lambda p: (
                    (p.x - center_x) ** 2 +
                    (p.y - center_y) ** 2
                )
            )

            waypoints[drone_id] = Pose(
                position=(selected.x, selected.y, self.station_altitude),
                orientation=(0.0, 0.0, 0.0)
            )

        return waypoints
    
    # * ========================================================
    # * ROBOT MANAGEMENT - DEPLOYMENT
    # * ========================================================

    def get_stored_robots(
        self,
        robot_type: str | None = None
    ) -> dict[str, RobotModel]:
        """Return stored robots, optionally filtered by robot type."""

        self._validate_robot_type(robot_type)

        return {
            id: robot
            for id, robot in self.all_robots.items()
            if robot.deployment_state == DeploymentState.STORED
            and (robot_type is None or robot.robot_type == robot_type)
        }

    def get_deployed_robots(
        self,
        robot_type: str | None = None
    ) -> dict[str, RobotModel]:
        """Return deployed robots, optionally filtered by robot type."""

        self._validate_robot_type(robot_type)

        return {
            id: robot
            for id, robot in self.all_robots.items()
            if robot.deployment_state == DeploymentState.DEPLOYED
            and (robot_type is None or robot.robot_type == robot_type)
        }

    def get_available_robots(
        self,
        robot_type: str | None = None
    ) -> dict[str, RobotModel]:
        """Return stored robots that are currently available for deployment."""

        self._validate_robot_type(robot_type)

        stored_robots = self.get_stored_robots(robot_type)

        return {
            id: robot
            for id, robot in stored_robots.items()
            if robot.status not in (
                RobotStatus.CHARGING,
                RobotStatus.ERROR
            )
        }

    # * ========================================================
    # * ROBOT MANAGEMENT - REGISTRATION
    # * ========================================================

    def add_drone(self, drone: RobotModel) -> None:
        """Register a drone in the mission control system."""

        if not isinstance(drone, RobotModel) or drone.robot_type != "Drone":
            raise TypeError("Expected a Drone instance.")

        if drone.id in self.drones:
            raise ValueError(f"Drone with ID {drone.id} already exists.")

        self.drones[drone.id] = drone

    def add_ground_robot(self, ground_robot: RobotModel) -> None:
        """Register a ground robot in the mission control system."""

        if (
            not isinstance(ground_robot, RobotModel)
            or ground_robot.robot_type != "GroundRobot"
        ):
            raise TypeError("Expected a GroundRobot instance.")

        if ground_robot.id in self.ground_robots:
            raise ValueError(
                f"Ground robot with ID {ground_robot.id} already exists."
            )

        self.ground_robots[ground_robot.id] = ground_robot

    def get_drone(self, id: str) -> RobotModel | None:
        """Retrieve a registered drone by its ID."""

        return self.drones.get(id)

    def get_ground_robot(self, id: str) -> RobotModel | None:
        """Retrieve a registered ground robot by its ID."""

        return self.ground_robots.get(id)

    def update_robot(
        self,
        id: str,
        updated_robot: RobotModel
    ) -> None:
        """Update the registered model of an existing robot."""

        if not isinstance(updated_robot, RobotModel):
            raise TypeError("Expected a RobotModel instance.")

        if updated_robot.robot_type == "Drone":
            if id not in self.drones:
                raise ValueError(f"Drone with ID {id} does not exist.")

            self.drones[id] = updated_robot

        elif updated_robot.robot_type == "GroundRobot":
            if id not in self.ground_robots:
                raise ValueError(
                    f"Ground robot with ID {id} does not exist."
                )

            self.ground_robots[id] = updated_robot

        else:
            raise ValueError(
                "Invalid robot type. Must be 'Drone' or 'GroundRobot'."
            )

    # * ========================================================
    # * ENVIRONMENT MODEL - MAP GENERAT
    # * ========================================================

    def generate_map(
        self,
        seed: int | None = None,
    ) -> None:
        """Generate the environment map using the specified parameters."""

        self.map.generate_map(
            seed=seed
        )

    # * ========================================================
    # * ENVIRONMENT MODEL - POINTS OF INTEREST
    # * ========================================================

    def add_poi(self, position: Position, robot_id: str = "") -> None:
        """Register the building at the given position as a point of interest."""

        if not isinstance(position, Position):
            raise TypeError("Expected a Position instance.")

        building = self.map.get_building(position)

        if building is None:
            raise ValueError("No building found at the specified position.")

        if building.id not in self.pois:
            self.pois[building.id] = POIModel(
                timestamp=time.time(),
                id=robot_id,
                building_id=building.id,
            )

    # * ========================================================
    # * ENVIRONMENT MODEL - OBSTACLES
    # * ========================================================

    def add_obstacle(self, position: Position, robot_id: str = "") -> None:
        """Register the map obstacle at the given position."""

        if not isinstance(position, Position):
            raise TypeError("Expected a Position instance.")

        obstacle = self.map.get_obstacle(position)

        if obstacle is None:
            raise ValueError("No obstacle found at the specified position.")

        if obstacle.id not in self.obstacles:
            self.obstacles[obstacle.id] = ObstacleModel(
                timestamp=time.time(),
                id=robot_id,
                obstacle_id=obstacle.id,
            )

    # * ========================================================
    # * UTILITIES - VALIDATION
    # * ========================================================

    @staticmethod
    def _validate_robot_type(robot_type: str | None) -> None:
        """Validate an optional robot type filter."""

        if robot_type is not None and robot_type not in (
            "Drone",
            "GroundRobot"
        ):
            raise ValueError(
                "robot_type must be 'Drone', 'GroundRobot', or None."
            )
