import logging
import math
import time
import uuid
import threading
import queue

from dcs_world.mission_log import LOG_COMMAND, setup_logging
from dcs_world.system import MissionControl
from dcs_world.system.model.civilian_model import CivilianModel
from dcs_world.system.model.obstacle_model import ObstacleModel
from dcs_world.system.model.poi_model import POIModel
from dcs_world.system.model.robot_model import RobotModel
from dcs_world.system.model.robot_model import DeploymentState

from dcs_world.communication import Subscriber, Publisher

from dcs_world.communication.messages import (
    CivilianMessage,
    ClearedBuildingsMessage,
    InvestigationFinishMessage,
    InvestigationProgressMessage,
    InvestigationResponseMessage,
    InvestigationTaskMessage,
    KnownObstaclesMessage,
    MonitoringResponseMessage,
    ObstacleMessage,
    POIMessage,
    RobotManagementStatus,
    RobotStatusMessage,
    RobotDeploymentMessage,
    RobotStorageMessage,
    RobotManagementResponseMessage,
    ExplorationTaskMessage,
    ExplorationResponseMessage,
    FormationSweepTaskMessage,
    RobotReturnCompletedMessage,
    MonitoringReleaseMessage,
    MonitoringTaskMessage
)

from dcs_world.geometry import Pose
from dcs_world.robot.formation import (
    FormationConfig,
    deployment_order,
    sort_members,
)
from dcs_world.system.deployment_queue import DeploymentQueue
from dcs_world.system.investigation import InvestigationManager
from dcs_world.system.monitoring import MonitoringManager

# * ============================================================
# * CONFIGURATION
# * ============================================================

MISSION_CONTROL_FREQUENCY = 5.0  # Hz

DEPLOY_TOPIC = "base.deploy"
STORE_TOPIC = "base.store"

DEPLOY_RESPONSE_TOPIC = "base.deploy.response"
STORE_RESPONSE_TOPIC = "base.store.response"

RETURN_COMPLETED_TOPIC = "drone_*.return.completed"

ROBOT_STATUS_TOPIC = "*.status"
EXPLORATION_RESPONSE_TOPIC = "drone_*.explore.response"
MONITORING_RESPONSE_TOPIC = "drone_*.monitor.response"

POI_DETECTION_TOPIC = "drone_*.poi"
OBSTACLE_DETECTION_TOPIC = "drone_*.obstacle"

# Ground robots
GROUND_RETURN_COMPLETED_TOPIC = "ground_robot_*.return.completed"
GROUND_OBSTACLE_DETECTION_TOPIC = "ground_robot_*.obstacle"
INVESTIGATION_RESPONSE_TOPIC = "ground_robot_*.investigate.response"
INVESTIGATION_PROGRESS_TOPIC = "ground_robot_*.investigate.progress"
CIVILIANS_TOPIC = "ground_robot_*.civilians"
KNOWN_OBSTACLES_TOPIC = "ground.obstacles"

# Cleared buildings, for the map script in CoppeliaSim (it colors them).
CLEARED_BUILDINGS_TOPIC = "map.cleared"
CLEARED_PERIOD = 2.0  # s between repeats

# * ============================================================
# * GLOBAL VARIABLES
# * ============================================================

# The main loop and the callbacks use this instead of print: the terminal
# belongs to the menu. See dcs_world.mission_log.
logger = logging.getLogger("dcs_world.mission_control")

mission_control = None

# Non-blocking deployment of drones for every mission, and the persistent
# monitoring missions (see dcs_world.system).
deployments: DeploymentQueue | None = None
monitoring: MonitoringManager | None = None

# The same for ground robots: their own queue (they have their own deployment
# point) and the investigations of POIs.
ground_deployments: DeploymentQueue | None = None
investigations: InvestigationManager | None = None

subscribers = []
publishers = []

exploration_publishers = {}
monitoring_publishers = {}
release_publishers = {}
formation_publishers = {}
investigation_publishers = {}
finish_publishers = {}

command_queue = queue.Queue()

# The cleared buildings last published, and when.
cleared_sent: tuple[list[str], float] | None = None


# * ============================================================
# * CALLBACKS
# * ============================================================

def log_response(what: str, msg) -> None:
    """Log a robot's or the base's response to a request."""

    task_id = getattr(msg, "task_id", None)
    failed = msg.status.name in ("FAILED", "REJECTED")

    logger.log(
        logging.WARNING if failed else logging.INFO,
        f"[MissionControl] {what} response | "
        + (f"Task: {task_id} | " if task_id else "")
        + f"Robot: {msg.id} | Status: {msg.status.name}"
        + (f" | Reason: {msg.reason}" if msg.reason else ""),
    )

# Robot callbacks

def on_robot_status(msg: RobotStatusMessage):
    """Process incoming robot status messages."""

    robot = RobotModel.from_status_message(msg)

    existing_robot = mission_control.all_robots.get(robot.id)

    if existing_robot is None:

        if robot.robot_type == "Drone":
            mission_control.add_drone(robot)

        elif robot.robot_type == "GroundRobot":
            mission_control.add_ground_robot(robot)

        logger.info(
            f"[MissionControl] Registered robot: {robot.id}"
        )

    else:
        mission_control.update_robot(robot.id, robot)

# Deployment callbacks


def on_deployment_response(msg: RobotManagementResponseMessage):
    """Process deployment responses received from the base."""

    log_response("Deployment", msg)

# Storage callbacks


def on_storage_response(msg: RobotManagementResponseMessage):
    """Process storage responses received from the base."""

    log_response("Storage", msg)

    if msg.status == RobotManagementStatus.SUCCEEDED:

        drone = mission_control.all_robots.get(msg.id)

        # Only the deployment state is updated locally. The operational
        # status (e.g. CHARGING) is reported by the drone itself.
        if drone is not None:
            drone.deployment_state = DeploymentState.STORED

        logger.info(
            f"[MissionControl] {msg.id} is now marked as stored."
        )

# Exploration callbacks


def on_exploration_response(msg: ExplorationResponseMessage):
    """Process exploration task responses received from a drone."""

    log_response("Exploration", msg)

# Monitoring callbacks


def on_monitoring_response(msg: MonitoringResponseMessage):
    """Process monitoring task responses received from a drone."""

    log_response("Monitoring", msg)

    # A drone that rejected, failed or completed no longer holds its
    # station; the manager fills it.
    monitoring.on_response(msg)

# POI callbacks


def on_poi_message(msg: 'POIMessage'):
    """Process incoming POI messages from drones."""

    # All buildings are registered in the mission control, so we can create a POIModel from the message but instead of getting poi directly, we will get the building_id from the message and use it to register the POI in the mission control. This is a simplified approach, and in a real-world scenario, the drone would detect if the building is a POI or not, and send that information in the message. The mission control would then use that information to update the list of POIs.

    poi_model = POIModel.from_status_message(msg)

    mission_control.register_poi(poi_model)

# Obstacle callbacks


def on_obstacle_message(msg: ObstacleMessage):
    """Process incoming obstacle detections from drones and ground robots."""

    obstacle_model = ObstacleModel.from_status_message(msg)
    is_new = msg.obstacle_id not in mission_control.obstacles

    try:
        mission_control.register_obstacle(obstacle_model)

    except ValueError as error:
        logger.warning(f"[MissionControl] Ignored obstacle detection: {error}")
        return

    # Ground robots plan around it from now on.
    if is_new and len(publishers) > 2:
        publishers[2].publish(
            KnownObstaclesMessage(obstacles=sorted(mission_control.obstacles))
        )

# Investigation callbacks


def on_investigation_response(msg: InvestigationResponseMessage):
    """Process investigation responses received from a ground robot."""

    log_response("Investigation", msg)

    investigations.on_response(msg)


def on_investigation_progress(msg: InvestigationProgressMessage):
    """Process the clearing work reported by a ground robot."""

    investigations.on_progress(msg)


def on_civilians(msg: CivilianMessage):
    """Process the civilians found in a cleared building."""

    mission_control.register_civilians(CivilianModel.from_status_message(msg))

# Return completed callbacks


def on_return_completed(msg: RobotReturnCompletedMessage):
    """Process a robot's return-completed event."""

    logger.info(
        f"[MissionControl] {msg.id} has returned to base."
    )

    request_storage(msg.id)

# * ============================================================
# * COMMUNICATION
# * ============================================================

# Endpoint initialization


def initialize_handles():
    """Initialize communication endpoint collections."""

    global subscribers, publishers, cleared_sent

    subscribers = []
    publishers = []
    cleared_sent = None

    exploration_publishers.clear()
    monitoring_publishers.clear()
    release_publishers.clear()
    formation_publishers.clear()
    investigation_publishers.clear()
    finish_publishers.clear()

# Publisher and subscriber initialization


def initialize_pubsub():

    # ------------------------------------------------------
    # SUBSCRIBERS
    # ------------------------------------------------------

    robot_status_sub = Subscriber(
        topic=ROBOT_STATUS_TOPIC,
        message_type=RobotStatusMessage,
        callback=on_robot_status,
    )

    deployment_response_sub = Subscriber(
        topic=DEPLOY_RESPONSE_TOPIC,
        message_type=RobotManagementResponseMessage,
        callback=on_deployment_response,
    )

    storage_response_sub = Subscriber(
        topic=STORE_RESPONSE_TOPIC,
        message_type=RobotManagementResponseMessage,
        callback=on_storage_response,
    )

    exploration_response_sub = Subscriber(
        topic=EXPLORATION_RESPONSE_TOPIC,
        message_type=ExplorationResponseMessage,
        callback=on_exploration_response,
    )

    poi_sub = Subscriber(
        topic=POI_DETECTION_TOPIC,
        message_type=POIMessage,
        callback=on_poi_message,
    )

    obstacle_sub = Subscriber(
        topic=OBSTACLE_DETECTION_TOPIC,
        message_type=ObstacleMessage,
        callback=on_obstacle_message,
    )

    return_completed_sub = Subscriber(
        topic=RETURN_COMPLETED_TOPIC,
        message_type=RobotReturnCompletedMessage,
        callback=on_return_completed,
    )

    monitoring_response_sub = Subscriber(
        topic=MONITORING_RESPONSE_TOPIC,
        message_type=MonitoringResponseMessage,
        callback=on_monitoring_response,
    )

    # Ground robots

    ground_subs = [
        Subscriber(topic=topic, message_type=message_type, callback=callback)
        for topic, message_type, callback in (
            (GROUND_RETURN_COMPLETED_TOPIC, RobotReturnCompletedMessage,
             on_return_completed),
            (GROUND_OBSTACLE_DETECTION_TOPIC, ObstacleMessage,
             on_obstacle_message),
            (INVESTIGATION_RESPONSE_TOPIC, InvestigationResponseMessage,
             on_investigation_response),
            (INVESTIGATION_PROGRESS_TOPIC, InvestigationProgressMessage,
             on_investigation_progress),
            (CIVILIANS_TOPIC, CivilianMessage, on_civilians),
        )
    ]

    # ------------------------------------------------------
    # PUBLISHERS
    # ------------------------------------------------------

    deploy_pub = Publisher(
        topic=DEPLOY_TOPIC,
    )

    store_pub = Publisher(
        topic=STORE_TOPIC,
    )

    known_obstacles_pub = Publisher(
        topic=KNOWN_OBSTACLES_TOPIC,
    )

    cleared_pub = Publisher(
        topic=CLEARED_BUILDINGS_TOPIC,
    )

    # ------------------------------------------------------
    # REGISTER ENDPOINTS
    # ------------------------------------------------------

    subscribers.extend([
        robot_status_sub,
        deployment_response_sub,
        storage_response_sub,
        exploration_response_sub,
        poi_sub,
        obstacle_sub,
        return_completed_sub,
        monitoring_response_sub,
        *ground_subs,
    ])

    publishers.extend([
        deploy_pub,
        store_pub,
        known_obstacles_pub,
        cleared_pub,
    ])

# Exploration publisher management


def get_exploration_publisher(robot_id: str) -> Publisher:
    """Get or create an exploration publisher for a drone."""

    if robot_id not in exploration_publishers:

        exploration_publishers[robot_id] = Publisher(
            topic=f"{robot_id}.explore.request",
            handshake=True,
        )

    return exploration_publishers[robot_id]

# Monitoring publisher management


def get_monitoring_publisher(robot_id: str) -> Publisher:
    """Get or create a monitoring publisher for a drone."""

    if robot_id not in monitoring_publishers:

        monitoring_publishers[robot_id] = Publisher(
            topic=f"{robot_id}.monitor.request",
            handshake=True,
        )

    return monitoring_publishers[robot_id]

# Monitoring release publisher management


def get_release_publisher(robot_id: str) -> Publisher:
    """Get or create a monitoring release publisher for a drone."""

    if robot_id not in release_publishers:

        release_publishers[robot_id] = Publisher(
            topic=f"{robot_id}.monitor.release",
            handshake=True,
        )

    return release_publishers[robot_id]

# Formation publisher management


def get_formation_publisher(robot_id: str) -> Publisher:
    """Get or create a formation sweep publisher for a drone."""

    if robot_id not in formation_publishers:

        formation_publishers[robot_id] = Publisher(
            topic=f"{robot_id}.formation.request",
            handshake=True,
        )

    return formation_publishers[robot_id]

# Investigation publisher management


def get_investigation_publisher(robot_id: str) -> Publisher:
    """Get or create an investigation publisher for a ground robot."""

    if robot_id not in investigation_publishers:

        investigation_publishers[robot_id] = Publisher(
            topic=f"{robot_id}.investigate.request",
            handshake=True,
        )

    return investigation_publishers[robot_id]


def get_finish_publisher(robot_id: str) -> Publisher:
    """Get or create a finish publisher for a ground robot.

    No handshake: the message is repeated until the robot answers.
    """

    if robot_id not in finish_publishers:

        finish_publishers[robot_id] = Publisher(
            topic=f"{robot_id}.investigate.finish",
        )

    return finish_publishers[robot_id]

# Message reception


def receive_messages():
    """Process pending messages from all subscribers."""

    for subscriber in subscribers:
        subscriber.receive()

# Communication cleanup


def cleanup_pubsub():
    """Close all communication endpoints."""

    for endpoint in subscribers + publishers:
        endpoint.close()

    for publisher in exploration_publishers.values():
        publisher.close()

    for publisher in monitoring_publishers.values():
        publisher.close()

    for publisher in formation_publishers.values():
        publisher.close()

    for publisher in release_publishers.values():
        publisher.close()

    for publisher in investigation_publishers.values():
        publisher.close()

    for publisher in finish_publishers.values():
        publisher.close()

    subscribers.clear()
    publishers.clear()
    exploration_publishers.clear()
    monitoring_publishers.clear()
    release_publishers.clear()
    formation_publishers.clear()
    investigation_publishers.clear()
    finish_publishers.clear()

# * ============================================================
# * ROBOT MANAGEMENT
# * ============================================================

# Deployment


def request_deployment(robot_id: str):
    """Request deployment of a robot through the base."""

    message = RobotDeploymentMessage(id=robot_id)

    publishers[0].publish(message)

    logger.info(
        f"[MissionControl] Deployment requested: {robot_id}"
    )

# Deployment queue callbacks


def send_task(robot_id: str, message) -> None:
    """Send a queued robot its task once it is deployed.

    Runs in the main loop, so a drone that never answers the publisher
    handshake is reported instead of stopping Mission Control. A monitoring
    station that is not taken up is filled again by the manager.
    """

    if isinstance(message, FormationSweepTaskMessage):
        publisher, what = get_formation_publisher(robot_id), "Formation sweep"

    elif isinstance(message, MonitoringTaskMessage):
        publisher, what = get_monitoring_publisher(robot_id), "Monitoring station"

    elif isinstance(message, InvestigationTaskMessage):
        publisher = get_investigation_publisher(robot_id)
        what = f"Investigation of {message.building_id}"

    else:
        raise TypeError(f"Unknown task message: {type(message).__name__}")

    try:
        publisher.publish(message)

    except TimeoutError as error:
        logger.warning(f"[MissionControl] {what} not sent to {robot_id}: {error}")
        return

    logger.info(f"[MissionControl] {what} sent to {robot_id}.")


def release_monitor(robot_id: str, message: MonitoringReleaseMessage) -> None:
    """Release a drone from its monitoring task (it flies home)."""

    try:
        get_release_publisher(robot_id).publish(message)

    except TimeoutError as error:
        logger.warning(f"[MissionControl] Release not sent to {robot_id}: {error}")
        return

    logger.info(f"[MissionControl] {robot_id} released from monitoring.")


def finish_investigation(robot_id: str, message: InvestigationFinishMessage) -> None:
    """Tell a ground robot to leave its building (repeated until answered)."""

    get_finish_publisher(robot_id).publish(message)


def publish_cleared(now: float) -> None:
    """Publish all cleared buildings on a change and every CLEARED_PERIOD.

    The repeats cover lost messages and a simulation that is restarted.
    """

    global cleared_sent

    buildings = sorted(mission_control.cleared)

    if cleared_sent is not None:
        last, sent_at = cleared_sent

        if buildings == last and now - sent_at < CLEARED_PERIOD:
            return

    publishers[3].publish(ClearedBuildingsMessage(buildings=buildings))
    cleared_sent = (buildings, now)

# Storage


def request_storage(robot_id: str):
    """Request storage of a robot through the base."""

    message = RobotStorageMessage(id=robot_id)

    publishers[1].publish(message)

    logger.info(
        f"[MissionControl] Storage requested: {robot_id}"
    )

# * ============================================================
# * EXPLORATION MANAGEMENT
# * ============================================================

# Exploration task assignment


def assign_exploration_task(
    robot_id: str,
    targets: list[Pose],
):
    """Assign an exploration task to a drone."""

    drone = mission_control.get_drone(robot_id)

    if drone is None:
        logger.warning(
            f"[MissionControl] Drone not found: {robot_id}"
        )
        return

    task_id = uuid.uuid4().hex

    message = ExplorationTaskMessage(
        task_id=task_id,
        targets=targets,
    )

    publisher = get_exploration_publisher(robot_id)

    publisher.publish(message)

    logger.info(
        f"[MissionControl] Exploration task assigned | "
        f"Task: {task_id} | "
        f"Drone: {robot_id} | "
        f"Targets: {len(targets)}"
    )

# Formation sweep execution


def deployment_pad(drone_ids):
    """The deployment point (x, y): the home of the members, as reported."""

    for robot_id in drone_ids:
        drone = mission_control.get_drone(robot_id)

        if drone is not None and drone.base_location is not None:
            return (drone.base_location.x, drone.base_location.y)

    return None


def execute_formation_mission(drone_ids, area):
    """Queue the members for deployment, each with the formation sweep.

    Every member gets the same task: the area and the full member list. The
    drones work out their rows and keep formation themselves (see
    dcs_world.robot.formation). Rows go by rank (sorted IDs); deployment goes
    farthest start first, one at a time with the pad clear (see
    DeploymentQueue), so no drone is spawned into one waiting at its start.
    Members already deployed get the task straight away.
    """

    members = sort_members(drone_ids)
    pad = deployment_pad(members)

    if pad is not None:
        deploy_order = deployment_order(
            area, members, pad, mission_control.map.config
        )
    else:
        logger.warning(
            "[MissionControl] Deployment point unknown; "
            "deploying in rank order."
        )
        deploy_order = members

    task_id = uuid.uuid4().hex

    message = FormationSweepTaskMessage(
        task_id=task_id,
        members=members,
        area=list(area),
        altitude=mission_control.cruise_altitude,
    )

    logger.info(
        f"[MissionControl] Formation sweep {task_id} | "
        f"Members: {members} | Area: {area} | "
        f"Deployment order: {deploy_order}"
    )

    # A member that is never deployed is dropped by the others after their
    # assembly timeout.
    for robot_id in deploy_order:
        deployments.add(robot_id, message, owner=f"sweep:{task_id}")

# * ============================================================
# * MONITORING MANAGEMENT
# * ============================================================


def describe_missions():
    """Print the active monitoring tasks. False if there are none."""

    if not monitoring.missions:
        print("[MissionControl] No active monitoring tasks.")
        return False

    print("\n Task | Area                      | Drones | On station")
    print(" -----+---------------------------+--------+-----------")

    for mission in monitoring.missions.values():
        holding = sum(
            station.occupant is not None
            and monitoring.on_station(station.occupant, station)
            for station in mission.stations
        )
        area = "(" + ", ".join(f"{v:g}" for v in mission.area) + ")"

        print(
            f" {mission.mission_id:4d} | {area:25s} | "
            f"{mission.n:6d} | {holding:6d}"
        )

        for k, station in enumerate(mission.stations):
            for role, drone_id in (("", station.occupant),
                                   (" (relief)", station.incoming)):
                if drone_id is None:
                    continue
                drone = mission_control.get_drone(drone_id)
                soc = f"{drone.soc:.1f}%" if drone is not None else "?"
                print(
                    f"        point {k + 1} ({station.point.x:g}, "
                    f"{station.point.y:g}): {drone_id}{role} {soc}"
                )

            if station.occupant is None and station.incoming is None:
                print(
                    f"        point {k + 1} ({station.point.x:g}, "
                    f"{station.point.y:g}): uncovered"
                )

    return True


def prompt_number_of_drones(options, minimum=1):
    """Ask for a number of drones among the feasible options (Enter = max).

    None if the input is invalid or no option is feasible.
    """

    feasible = [option.n for option in options if option.feasible]

    if not feasible:
        print(
            "\n[MissionControl] No number of drones is possible with the "
            "current charge."
        )

        if options:
            for drone_id, (soc, needed) in options[-1].ineligible.items():
                print(f"  {drone_id}: {soc:.1f}% (needs {needed:.1f}%)")

        return None

    max_n = max(feasible)
    low = min(minimum, min(feasible))

    choice = input(
        f"\nNumber of drones [{low}-{max_n}, Enter = {max_n}]: "
    ).strip()

    try:
        n = int(choice) if choice else max_n

    except ValueError:
        print("[MissionControl] Invalid number of drones.")
        return None

    if n != 0 and n not in feasible:
        print(
            f"[MissionControl] {n} drones is not possible with the "
            f"current charge."
        )
        return None

    if n == 0 and minimum > 0:
        print("[MissionControl] Invalid number of drones.")
        return None

    return n

# * ============================================================
# * MENU INTERFACE
# * ============================================================

def submit(command, args):
    """Hand a command to the main loop, which logs the result."""

    command_queue.put((command, args))
    print("[MissionControl] Sent. The result appears in the log.")

# Robot information


def describe_task(robot_id):
    """What a robot is assigned to, for the robot list."""

    mission = monitoring.mission_of(robot_id)

    if mission is not None:
        return f" (monitoring task {mission.mission_id})"

    job = investigations.job_of_robot(robot_id)

    if job is not None:
        return f" ({job.building_id})"

    return ""


def display_robots():
    """Display all registered robots, drones first."""

    print("\n========== REGISTERED ROBOTS ==========")

    if not mission_control.all_robots:
        print("No robots registered.")
        return

    for title, robots in (
        ("DRONES", mission_control.drones),
        ("GROUND ROBOTS", mission_control.ground_robots),
    ):
        if not robots:
            continue

        print(f" {title}")

        # A copy: the main loop may register a robot meanwhile.
        for robot in list(robots.values()):
            print(
                f"  ID: {robot.id} | "
                f"Status: {robot.status.name} | "
                f"Deployment: {robot.deployment_state.name} | "
                f"Task: {robot.task_status.name}{describe_task(robot.id)} | "
                f"SoC: {robot.soc:.1f}%"
            )

    print("=======================================\n")

# POI information


def describe_poi(building_id):
    """A POI's state: open, in progress or cleared."""

    if building_id in mission_control.cleared:
        civilians = mission_control.civilians_in(building_id)
        found = "not reported" if civilians is None else civilians
        return f"CLEARED, civilians: {found}"

    progress = investigations.progress(building_id)
    job = investigations.job_of_building(building_id)

    if job is None:
        return "OPEN" + (f" ({progress:.0%} done)" if progress else "")

    robots = ", ".join(job.robots) or "waiting for a robot"
    return f"IN PROGRESS {progress:.0%} ({robots})"


def display_pois():
    """Display all registered points of interest (POIs)."""

    pois = mission_control.pois

    print("\n========== REGISTERED POIs ==========")

    if not pois:
        print("No POIs registered.")
        return

    for building_id, poi in pois.items():
        building = mission_control.map.get_building_by_id(building_id)

        print(
            f"Building ID: {building.id} | "
            f"Position: ({building.position.x:.2f}, {building.position.y:.2f}) | "
            f"{describe_poi(building_id)} | "
            f"Last detected by robot id: {poi.id}"
        )

    print(
        f"{len(mission_control.open_pois)} of {len(pois)} POIs not cleared yet."
    )
    print("=====================================\n")

# Obstacle information


def describe_estimate(obstacle_id: str) -> str:
    """Where an obstacle is according to the robots, and how sure that is."""

    estimate = mission_control.obstacle_estimates.get(obstacle_id)

    if estimate is None:
        return "no position measured yet"

    return (
        f"Estimate: ({estimate.position.x:.2f}, {estimate.position.y:.2f}) | "
        f"Variance: {estimate.variance:.4f} m² "
        f"(± {estimate.margin:.2f} m per axis, 95 %)"
    )


def describe_reports(obstacle_id: str) -> str:
    """Who measured an obstacle, and how far off the estimate is."""

    estimate = mission_control.obstacle_estimates.get(obstacle_id)

    if estimate is None:
        return "Reports: 0"

    ground = sum(
        count for robot_id, count in estimate.reports.items()
        if robot_id.startswith("ground_robot_")
    )
    total = sum(estimate.reports.values())
    true = mission_control.map.get_obstacle_by_id(obstacle_id).position
    error = math.hypot(
        estimate.position.x - true.x, estimate.position.y - true.y
    )

    return (
        f"Reports: {total} ({total - ground} drone, {ground} ground robot) | "
        f"Error to true position: {error:.2f} m"
    )


def display_obstacles():
    """Display all obstacles detected so far, where they are estimated to be."""

    obstacles = mission_control.obstacles

    print("\n========== DETECTED OBSTACLES ==========")

    if not obstacles:
        print("No obstacles detected.")
        return

    # A copy: the main loop may register an obstacle meanwhile.
    for obstacle_id, detection in list(obstacles.items()):
        print(f"Obstacle ID: {obstacle_id} | {describe_estimate(obstacle_id)}")
        print(
            f"    {describe_reports(obstacle_id)} | "
            f"Last detected by robot id: {detection.id}"
        )

    print(
        f"{len(obstacles)} of {len(mission_control.map.obstacles)} "
        f"map obstacles detected."
    )
    print("========================================\n")

# Single waypoint menu


def menu_assign_exploration():
    """Ask for a drone and one waypoint."""

    robot_id = input("Drone ID: ").strip()

    try:
        x = float(input("Target X: "))
        y = float(input("Target Y: "))
        z = float(input("Target Z: "))
        yaw = float(input("Target Yaw (rad): "))

    except ValueError:
        print("[MissionControl] Invalid target coordinates.")
        return

    submit("exploration", (robot_id, x, y, z, yaw))


# Formation sweep planning menu


def prompt_area(kind: str):
    """Ask for the entire map or a custom area. None if the input is invalid."""

    print(f"\n{kind} area:")
    print("1. Entire map")
    print("2. Custom area")

    try:
        area_choice = input("Select area: ").strip()

        if area_choice == "1":
            return mission_control.get_exploration_bounds()

        if area_choice == "2":
            x_min = float(input("Area X minimum: "))
            x_max = float(input("Area X maximum: "))
            y_min = float(input("Area Y minimum: "))
            y_max = float(input("Area Y maximum: "))

            return (x_min, x_max, y_min, y_max)

    except ValueError:
        pass

    print("[MissionControl] Invalid area selection.")
    return None


def display_sweep_options(options):
    """Show, per formation size, the charge needed and who has it."""

    print(
        "\n Drones | Charge needed | Eligible | Ineligible (charge)"
    )
    print(" -------+---------------+----------+--------------------")

    for option in options:
        marker = "" if option.feasible else "   (not enough drones)"

        # No candidate to estimate for: only the task's own drones are listed.
        needed = (
            "–" if option.required_soc is None
            else f"{option.required_soc:.1f}%"
        )

        print(
            f" {option.n:6d} | {needed:>13s} | "
            f"{len(option.eligible):8d} | {len(option.ineligible):8d}{marker}"
        )


def menu_plan_formation_sweep():
    """Collect the sweep area and the number of drones."""

    print("\n========== PLAN FORMATION SWEEP ==========")

    # AREA SELECTION (first: the charge needed depends on it)

    area = prompt_area("Sweep")

    if area is None:
        return

    try:
        options = mission_control.sweep_options(area)

    except ValueError as error:
        print(f"[MissionControl] {error}")
        return

    if not options:
        print("[MissionControl] No drones available (stored or idle).")
        return

    feasible = [option.n for option in options if option.feasible]

    display_sweep_options(options)

    if not feasible:
        print(
            "\n[MissionControl] No formation size has enough drones "
            "with enough charge."
        )

        for drone_id, (soc, needed) in options[-1].ineligible.items():
            print(f"  {drone_id}: {soc:.1f}% (needs {needed:.1f}%)")

        return

    max_n = max(feasible)

    # NUMBER OF DRONES

    choice = input(
        f"\nNumber of drones [{min(feasible)}-{max_n}, Enter = {max_n}]: "
    ).strip()

    try:
        n = int(choice) if choice else max_n

    except ValueError:
        print("[MissionControl] Invalid number of drones.")
        return

    if n not in feasible:
        print(
            f"[MissionControl] A formation of {n} is not possible "
            f"with the current charge."
        )
        return

    option = next(option for option in options if option.n == n)
    drone_ids = option.eligible[:n]

    print(
        f"\n[MissionControl] Selected drones: {drone_ids} "
        f"(each needs about {option.required_soc:.1f}%)"
    )

    if option.ineligible:
        print("[MissionControl] Not enough charge:")

        for drone_id, (soc, needed) in option.ineligible.items():
            print(f"  {drone_id}: {soc:.1f}% (needs {needed:.1f}%)")

    print(f"[MissionControl] Sweep area: {area}")

    submit(
        "plan_formation",
        (drone_ids, area),
    )

# Monitoring menus


def menu_plan_monitoring():
    """Collect the monitoring area and the number of drones."""

    print("\n========== PLAN MONITORING ==========")

    area = prompt_area("Monitoring")

    if area is None:
        return

    try:
        options = monitoring.monitoring_options(area)

    except ValueError as error:
        print(f"[MissionControl] {error}")
        return

    if not options:
        print("[MissionControl] No drones available (stored or idle).")
        return

    display_sweep_options(options)

    n = prompt_number_of_drones(options)

    if n is None:
        return

    print(
        f"\n[MissionControl] Monitoring area: {area} with {n} drones. "
        "Mission Control keeps the stations covered, relieving drones "
        "before their battery runs low."
    )

    submit("plan_monitoring", (area, n))


def prompt_mission_id():
    """List the monitoring tasks and ask for one. None if invalid."""

    if not describe_missions():
        return None

    try:
        mission_id = int(input("\nMonitoring task: ").strip())

    except ValueError:
        print("[MissionControl] Invalid task.")
        return None

    if mission_id not in monitoring.missions:
        print(f"[MissionControl] No monitoring task {mission_id}.")
        return None

    return mission_id


def menu_modify_monitoring():
    """Change the number of drones of a monitoring task (0 ends it)."""

    print("\n========== MODIFY MONITORING TASK ==========")

    mission_id = prompt_mission_id()

    if mission_id is None:
        return

    mission = monitoring.missions[mission_id]

    try:
        options = monitoring.monitoring_options(
            mission.area, keep=mission.drones()
        )

    except ValueError as error:
        print(f"[MissionControl] {error}")
        return

    print(
        f"\nMonitoring task {mission_id}: {mission.n} drones. "
        "Its own drones count as eligible."
    )
    display_sweep_options(options)

    n = prompt_number_of_drones(options, minimum=0)

    if n is None:
        return

    if n == mission.n:
        print("[MissionControl] No change.")
        return

    submit("modify_monitoring", (mission_id, n))


def menu_end_monitoring():
    """End a monitoring task: all its drones fly home."""

    print("\n========== END MONITORING TASK ==========")

    mission_id = prompt_mission_id()

    if mission_id is None:
        return

    confirm = input(
        f"End monitoring task {mission_id}? Its drones fly home [y/N]: "
    ).strip().lower()

    if confirm != "y":
        print("[MissionControl] Cancelled.")
        return

    submit("end_monitoring", mission_id)


# Investigation menus


def parse_selection(text, count):
    """Indices chosen from a list of count items ("2", "1,3,5", "all")."""

    if text.strip().lower() == "all":
        return list(range(count))

    chosen = [int(part) - 1 for part in text.replace(" ", ",").split(",") if part]

    if not chosen or not all(0 <= index < count for index in chosen):
        raise ValueError("Selection out of range.")

    return list(dict.fromkeys(chosen))


def menu_investigate():
    """Choose POIs and the total number of robots."""

    print("\n========== INVESTIGATE POIs ==========")

    pois = mission_control.open_pois

    if not pois:
        print("[MissionControl] No POIs to investigate.")
        return

    for k, building_id in enumerate(pois, start=1):
        building = mission_control.map.get_building_by_id(building_id)
        print(
            f"{k:3d}. {building_id} "
            f"({building.position.x:g}, {building.position.y:g}) | "
            f"{describe_poi(building_id)}"
        )

    try:
        chosen = [
            pois[index] for index in parse_selection(
                input("\nBuildings (e.g. 2 or 1,3,5 or all): "), len(pois)
            )
        ]

    except ValueError:
        print("[MissionControl] Invalid selection.")
        return

    active = [
        building_id for building_id in chosen
        if investigations.job_of_building(building_id) is not None
    ]

    if active and len(chosen) > 1:
        print(
            f"[MissionControl] Already being investigated, left out: "
            f"{', '.join(active)}. Choose one of them alone to add robots."
        )
        chosen = [b for b in chosen if b not in active]
        active = []

        if not chosen:
            return

    options = investigations.options(chosen)

    if options.unreachable:
        print(
            f"[MissionControl] No known route to: "
            f"{', '.join(options.unreachable)}."
        )

    if options.ineligible:
        print("[MissionControl] Not enough charge:")

        for robot_id, (soc, needed) in options.ineligible.items():
            print(f"  {robot_id}: {soc:.1f}% (needs {needed:.1f}%)")

    if options.max_robots < 1:
        print("[MissionControl] No ground robot can be sent now.")
        return

    print(f"\nAvailable robots: {', '.join(options.eligible)}")

    if active:
        print(f"{active[0]} is in progress; the robots are added to it.")

    choice = input(
        f"Number of robots in total [1-{options.max_robots}, "
        f"Enter = {options.max_robots}]: "
    ).strip()

    try:
        n = int(choice) if choice else options.max_robots

    except ValueError:
        n = 0

    if not 1 <= n <= options.max_robots:
        print("[MissionControl] Invalid number of robots.")
        return

    if active:
        submit("add_investigators", (active[0], n))
    else:
        submit("investigate", (chosen, n))


def menu_end_investigation():
    """End an investigation: its robots drive home."""

    print("\n========== END INVESTIGATION ==========")

    if not investigations.investigations:
        print("[MissionControl] No active investigations.")
        return

    for investigation in investigations.investigations.values():
        print(
            f" {investigation.investigation_id}. {investigation.n} robots, "
            f"{len(investigation.cleared)} cleared"
        )
        for building_id in investigation.jobs:
            print(f"      {building_id}: {describe_poi(building_id)}")

    try:
        investigation_id = int(input("\nInvestigation: ").strip())

    except ValueError:
        print("[MissionControl] Invalid investigation.")
        return

    if investigation_id not in investigations.investigations:
        print(f"[MissionControl] No investigation {investigation_id}.")
        return

    confirm = input(
        f"End investigation {investigation_id}? Its robots drive home [y/N]: "
    ).strip().lower()

    if confirm != "y":
        print("[MissionControl] Cancelled.")
        return

    submit("end_investigation", investigation_id)

# Manual control menus


def menu_deploy_robot():
    submit("deployment", input("Robot ID: ").strip())


def menu_store_robot():
    submit("storage", input("Robot ID: ").strip())


# Main menu

# Grouped by task. Options are numbered in this order.
MENU = (
    ("INFORMATION", (
        ("List robots", display_robots),
        ("List points of interest (POIs)", display_pois),
        ("List detected obstacles", display_obstacles),
    )),
    ("EXPLORATION (drones)", (
        ("Plan formation sweep", menu_plan_formation_sweep),
        ("Send drone to a waypoint", menu_assign_exploration),
    )),
    ("MONITORING (drones)", (
        ("Plan monitoring task", menu_plan_monitoring),
        ("Modify monitoring task", menu_modify_monitoring),
        ("End monitoring task", menu_end_monitoring),
    )),
    ("INVESTIGATION (ground robots)", (
        ("Investigate POIs", menu_investigate),
        ("End investigation", menu_end_investigation),
    )),
    ("MANUAL CONTROL (any robot)", (
        ("Deploy robot", menu_deploy_robot),
        ("Store robot", menu_store_robot),
    )),
)

MENU_ACTIONS = {
    str(number): action
    for number, action in enumerate(
        (action for _, options in MENU for _, action in options), start=1
    )
}


def display_menu():
    """Display available Mission Control commands."""

    print("\n")
    print("========================================")
    print("             MISSION CONTROL")
    print("========================================")

    number = 1

    for title, options in MENU:
        print(f" {title}")

        for label, _ in options:
            print(f"  {number:2d}. {label}")
            number += 1

    print("   0. Exit")
    print("========================================")

# Menu input


def menu_input_loop():
    """Continuously collect user commands."""

    while True:

        display_menu()

        choice = input("Select an option: ").strip()

        if choice == "0":
            command_queue.put(("exit", None))
            break

        action = MENU_ACTIONS.get(choice)

        if action is None:
            print("[MissionControl] Invalid option.")
            continue

        action()

# Command processing


def process_commands():
    """Process commands collected by the menu interface."""

    while not command_queue.empty():

        command, args = command_queue.get()

        if command == "exit":

            return False

        elif command == "exploration":

            robot_id, x, y, z, yaw = args

            target = Pose.from_coordinates(
                x=x,
                y=y,
                z=z,
                yaw=yaw,
            )

            assign_exploration_task(
                robot_id=robot_id,
                targets=[target],
            )

        elif command == "deployment":

            request_deployment(args)

        elif command == "storage":

            request_storage(args)

        elif command == "plan_formation":

            drone_ids, area = args

            execute_formation_mission(
                drone_ids=drone_ids,
                area=area,
            )

        elif command == "plan_monitoring":

            area, n = args

            try:
                mission = monitoring.create(area, n)

            except ValueError as error:
                logger.warning(f"[MissionControl] {error}")
                continue

            logger.info(
                f"[MissionControl] Monitoring task {mission.mission_id} "
                f"created: {n} stations."
            )

        elif command == "modify_monitoring":

            mission_id, n = args

            try:
                monitoring.resize(mission_id, n)

            except ValueError as error:
                logger.warning(f"[MissionControl] {error}")
                continue

            logger.info(
                f"[MissionControl] Monitoring task {mission_id} "
                + (f"now uses {n} drones." if n else "ended.")
            )

        elif command == "end_monitoring":

            try:
                monitoring.end(args)

            except ValueError as error:
                logger.warning(f"[MissionControl] {error}")
                continue

            logger.info(f"[MissionControl] Monitoring task {args} ended.")

        elif command in ("investigate", "add_investigators", "end_investigation"):

            try:
                if command == "investigate":
                    building_ids, n = args
                    investigation = investigations.create(building_ids, n)
                    done = (
                        f"{investigation.investigation_id} started: "
                        f"{len(building_ids)} buildings, {n} robots."
                    )
                elif command == "add_investigators":
                    building_id, n = args
                    investigation = investigations.add_robots(building_id, n)
                    done = (
                        f"{investigation.investigation_id} now uses "
                        f"{investigation.n} robots."
                    )
                else:
                    investigations.end(args)
                    done = f"{args} ended."

            except ValueError as error:
                logger.warning(f"[MissionControl] {error}")
                continue

            logger.info(f"[MissionControl] Investigation {done}")

    return True


# * ============================================================
# * INITIALIZATION
# * ============================================================

def initialization():
    """Initialize Mission Control and communication."""

    global mission_control, deployments, monitoring
    global ground_deployments, investigations

    # ------------------------------------------------------
    # MISSION CONTROL INITIALIZATION
    # ------------------------------------------------------

    # MissionControl generates its map from config/map_config.yaml, the same
    # file the CoppeliaSim map script uses, so building IDs match on both
    # sides. Do not override the seed here.
    mission_control = MissionControl()

    deployments = DeploymentQueue(
        mission_control,
        mission_control.formation_config,
        deploy=request_deployment,
        send=send_task,
        store=request_storage,
        notify=logger.info,
    )

    monitoring = MonitoringManager(
        mission_control,
        deployments,
        release=release_monitor,
        notify=logger.info,
    )

    ground_deployments = DeploymentQueue(
        mission_control,
        FormationConfig(
            pad_clearance=mission_control.ground_robot_config.pad_clearance,
            pad_clear_timeout=mission_control.formation_config.pad_clear_timeout,
        ),
        deploy=request_deployment,
        send=send_task,
        store=request_storage,
        fleet=lambda: mission_control.ground_robots,
        in_the_way=lambda robot: investigations.blocks_pad(robot),
        wait_for_pad=True,
        notify=logger.info,
    )

    investigations = InvestigationManager(
        mission_control,
        ground_deployments,
        finish=finish_investigation,
        store=request_storage,
        notify=logger.info,
    )

    # ------------------------------------------------------
    # COMMUNICATION INITIALIZATION
    # ------------------------------------------------------

    initialize_handles()
    initialize_pubsub()

    print(
        "[MissionControl] Communication initialized."
    )

# * ============================================================
# * EXECUTION
# * ============================================================


def main():

    log_file = setup_logging()

    try:

        # --------------------------------------------------
        # INITIALIZATION
        # --------------------------------------------------

        initialization()

        period = 1.0 / MISSION_CONTROL_FREQUENCY

        # --------------------------------------------------
        # START MENU INPUT THREAD
        # --------------------------------------------------

        menu_thread = threading.Thread(
            target=menu_input_loop,
            daemon=True,
        )

        print(
            f"[MissionControl] Connected and initialized.\n"
            f"[MissionControl] Messages go to {log_file}\n"
            f"[MissionControl] Follow them in another terminal: {LOG_COMMAND}"
        )

        menu_thread.start()

        # --------------------------------------------------
        # MAIN EXECUTION LOOP
        # --------------------------------------------------

        running = True

        while running:

            loop_start = time.perf_counter()

            # Receive incoming messages.
            receive_messages()

            # Process user commands.
            running = process_commands()

            # Deploy queued robots, keep the monitoring stations covered and
            # the investigations going.
            now = time.perf_counter()
            deployments.tick(now)
            monitoring.tick(now)
            ground_deployments.tick(now)
            investigations.tick(now)
            publish_cleared(now)

            # Maintain execution frequency.
            elapsed = time.perf_counter() - loop_start
            remaining = period - elapsed

            if remaining > 0:
                time.sleep(remaining)

            else:
                logger.warning(
                    f"[MissionControl] "
                    f"Execution time exceeded period by "
                    f"{-remaining:.4f} seconds."
                )

    except KeyboardInterrupt:

        print(
            "\n[MissionControl] Stopping..."
        )

    finally:

        # --------------------------------------------------
        # CLEANUP
        # --------------------------------------------------

        cleanup_pubsub()

        print(
            "[MissionControl] Shutdown complete."
        )

# * ============================================================
# * ENTRY POINT
# * ============================================================


if __name__ == "__main__":
    main()
