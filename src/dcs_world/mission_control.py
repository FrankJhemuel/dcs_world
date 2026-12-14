import time
import uuid
import threading
import queue

from dcs_world.system import MissionControl
from dcs_world.system.model.obstacle_model import ObstacleModel
from dcs_world.system.model.poi_model import POIModel
from dcs_world.system.model.robot_model import RobotModel
from dcs_world.system.model.robot_model import DeploymentState

from dcs_world.communication import Subscriber, Publisher

from dcs_world.communication.messages import (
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
from dcs_world.robot.formation import deployment_order, sort_members
from dcs_world.system.deployment_queue import DeploymentQueue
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

# * ============================================================
# * GLOBAL VARIABLES
# * ============================================================

mission_control = None

# Non-blocking deployment of drones for every mission, and the persistent
# monitoring missions (see dcs_world.system).
deployments: DeploymentQueue | None = None
monitoring: MonitoringManager | None = None

subscribers = []
publishers = []

exploration_publishers = {}
monitoring_publishers = {}
release_publishers = {}
formation_publishers = {}

command_queue = queue.Queue()


# * ============================================================
# * CALLBACKS
# * ============================================================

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

        print(
            f"[MissionControl] Registered robot: {robot.id}"
        )

    else:
        mission_control.update_robot(robot.id, robot)

# Deployment callbacks


def on_deployment_response(msg: RobotManagementResponseMessage):
    """Process deployment responses received from the base."""

    print(
        f"\n[MissionControl] Deployment response | "
        f"Robot: {msg.id} | "
        f"Status: {msg.status.name}"
    )

    if msg.reason:
        print(f"[MissionControl] Reason: {msg.reason}")

# Storage callbacks


def on_storage_response(msg: RobotManagementResponseMessage):
    """Process storage responses received from the base."""

    print(
        f"\n[MissionControl] Storage response | "
        f"Robot: {msg.id} | "
        f"Status: {msg.status.name}"
    )

    if msg.reason:
        print(f"[MissionControl] Reason: {msg.reason}")

    if msg.status == RobotManagementStatus.SUCCEEDED:

        drone = mission_control.get_drone(msg.id)

        # Only the deployment state is updated locally. The operational
        # status (e.g. CHARGING) is reported by the drone itself.
        if drone is not None:
            drone.deployment_state = DeploymentState.STORED

        print(
            f"[MissionControl] {msg.id} is now marked as stored."
        )

# Exploration callbacks


def on_exploration_response(msg: ExplorationResponseMessage):
    """Process exploration task responses received from a drone."""

    print(
        f"\n[MissionControl] Exploration response | "
        f"Task: {msg.task_id} | "
        f"Drone: {msg.id} | "
        f"Status: {msg.status.name}"
    )

    if msg.reason:
        print(f"[MissionControl] Reason: {msg.reason}")

# Monitoring callbacks


def on_monitoring_response(msg: MonitoringResponseMessage):
    """Process monitoring task responses received from a drone."""

    print(
        f"\n[MissionControl] Monitoring response | "
        f"Task: {msg.task_id} | "
        f"Drone: {msg.id} | "
        f"Status: {msg.status.name}"
    )

    if msg.reason:
        print(f"[MissionControl] Reason: {msg.reason}")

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
    """Process incoming obstacle detections from drones."""

    obstacle_model = ObstacleModel.from_status_message(msg)

    try:
        mission_control.register_obstacle(obstacle_model)

    except ValueError as error:
        print(f"[MissionControl] Ignored obstacle detection: {error}")

# Return completed callbacks


def on_return_completed(msg: RobotReturnCompletedMessage):
    """Process a drone return-completed event."""

    print(
        f"\n[MissionControl] {msg.id} has returned to base."
    )

    request_storage(msg.id)

# * ============================================================
# * COMMUNICATION
# * ============================================================

# Endpoint initialization


def initialize_handles():
    """Initialize communication endpoint collections."""

    global subscribers, publishers

    subscribers = []
    publishers = []

    exploration_publishers.clear()
    monitoring_publishers.clear()
    release_publishers.clear()
    formation_publishers.clear()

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

    # ------------------------------------------------------
    # PUBLISHERS
    # ------------------------------------------------------

    deploy_pub = Publisher(
        topic=DEPLOY_TOPIC,
    )

    store_pub = Publisher(
        topic=STORE_TOPIC,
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
    ])

    publishers.extend([
        deploy_pub,
        store_pub,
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

    subscribers.clear()
    publishers.clear()
    exploration_publishers.clear()
    monitoring_publishers.clear()
    release_publishers.clear()
    formation_publishers.clear()

# * ============================================================
# * ROBOT MANAGEMENT
# * ============================================================

# Deployment


def request_deployment(robot_id: str):
    """Request deployment of a robot through the base."""

    message = RobotDeploymentMessage(id=robot_id)

    publishers[0].publish(message)

    print(
        f"[MissionControl] Deployment requested: {robot_id}"
    )

# Deployment queue callbacks


def send_task(robot_id: str, message) -> None:
    """Send a queued drone its task once it is deployed.

    Runs in the main loop, so a drone that never answers the publisher
    handshake is reported instead of stopping Mission Control. A monitoring
    station that is not taken up is filled again by the manager.
    """

    if isinstance(message, FormationSweepTaskMessage):
        publisher, what = get_formation_publisher(robot_id), "Formation sweep"

    elif isinstance(message, MonitoringTaskMessage):
        publisher, what = get_monitoring_publisher(robot_id), "Monitoring station"

    else:
        raise TypeError(f"Unknown task message: {type(message).__name__}")

    try:
        publisher.publish(message)

    except TimeoutError as error:
        print(f"[MissionControl] {what} not sent to {robot_id}: {error}")
        return

    print(f"[MissionControl] {what} sent to {robot_id}.")


def release_monitor(robot_id: str, message: MonitoringReleaseMessage) -> None:
    """Release a drone from its monitoring task (it flies home)."""

    try:
        get_release_publisher(robot_id).publish(message)

    except TimeoutError as error:
        print(f"[MissionControl] Release not sent to {robot_id}: {error}")
        return

    print(f"[MissionControl] {robot_id} released from monitoring.")

# Storage


def request_storage(robot_id: str):
    """Request storage of a robot through the base."""

    message = RobotStorageMessage(id=robot_id)

    publishers[1].publish(message)

    print(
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
        print(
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

    print(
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
        print(
            "[MissionControl] Warning: deployment point unknown; "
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

    print(
        f"\n[MissionControl] Formation sweep {task_id} | "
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

# Robot information


def display_robots():
    """Display all registered robots."""

    robots = mission_control.all_robots

    print("\n========== REGISTERED ROBOTS ==========")

    if not robots:
        print("No robots registered.")
        return

    for robot in robots.values():

        mission = monitoring.mission_of(robot.id)
        serving = (
            f" (monitoring task {mission.mission_id})" if mission else ""
        )

        print(
            f"ID: {robot.id} | "
            f"Type: {robot.robot_type} | "
            f"Status: {robot.status.name} | "
            f"Deployment: {robot.deployment_state.name} | "
            f"Task: {robot.task_status.name}{serving} | "
            f"SoC: {robot.soc:.1f}%"
        )

    print("=======================================\n")

# POI information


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
            f"Last detected by robot id: {poi.id}"
        )

    print("=====================================\n")

# Obstacle information


def display_obstacles():
    """Display all obstacles detected so far."""

    obstacles = mission_control.obstacles

    print("\n========== DETECTED OBSTACLES ==========")

    if not obstacles:
        print("No obstacles detected.")
        return

    for obstacle_id, detection in obstacles.items():
        obstacle = mission_control.map.get_obstacle_by_id(obstacle_id)

        print(
            f"Obstacle ID: {obstacle.id} | "
            f"Position: ({obstacle.position.x:.2f}, {obstacle.position.y:.2f}) | "
            f"Last detected by robot id: {detection.id}"
        )

    print(
        f"{len(obstacles)} of {len(mission_control.map.obstacles)} "
        f"map obstacles detected."
    )
    print("========================================\n")

# Manual exploration menu


def menu_assign_exploration():
    """Collect exploration task information from the user."""

    print("\n========== ASSIGN EXPLORATION ==========")

    robot_id = input("Drone ID: ").strip()

    drone = mission_control.get_drone(robot_id)

    if drone is None:
        print(
            f"[MissionControl] Drone not found: {robot_id}"
        )
        return

    try:
        x = float(input("Target X: "))
        y = float(input("Target Y: "))
        z = float(input("Target Z: "))
        yaw = float(input("Target Yaw (rad): "))

    except ValueError:
        print("[MissionControl] Invalid target coordinates.")
        return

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

    command_queue.put((
        "plan_formation",
        (drone_ids, area),
    ))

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

    command_queue.put(("plan_monitoring", (area, n)))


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

    command_queue.put(("modify_monitoring", (mission_id, n)))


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

    command_queue.put(("end_monitoring", mission_id))


# Main menu


def display_menu():
    """Display available Mission Control commands."""

    print("\n")
    print("========================================")
    print("             MISSION CONTROL")
    print("========================================")
    print("1. List registered robots")
    print("2. Assign exploration task")
    print("3. Request drone deployment")
    print("4. Request drone storage")
    print("5. Plan formation sweep (exploration)")
    print("6. List registered points of interest (POIs)")
    print("7. Plan monitoring mission")
    print("8. List detected obstacles")
    print("9. Modify monitoring task")
    print("10. End monitoring task")
    print("0. Exit")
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

        elif choice == "1":

            command_queue.put(("list_robots", None))

        elif choice == "2":

            robot_id = input("Drone ID: ").strip()

            try:
                x = float(input("Target X: "))
                y = float(input("Target Y: "))
                z = float(input("Target Z: "))
                yaw = float(input("Target Yaw (rad): "))

                command_queue.put((
                    "exploration",
                    (robot_id, x, y, z, yaw),
                ))

            except ValueError:
                print("[MissionControl] Invalid target coordinates.")

        elif choice == "3":

            robot_id = input("Drone ID: ").strip()

            command_queue.put((
                "deployment",
                robot_id,
            ))

        elif choice == "4":

            robot_id = input("Drone ID: ").strip()

            command_queue.put((
                "storage",
                robot_id,
            ))

        elif choice == "5":

            menu_plan_formation_sweep()

        elif choice == "6":

            display_pois()

        elif choice == "7":

            menu_plan_monitoring()

        elif choice == "8":

            display_obstacles()

        elif choice == "9":

            menu_modify_monitoring()

        elif choice == "10":

            menu_end_monitoring()

        else:
            print("[MissionControl] Invalid option.")

# Command processing


def process_commands():
    """Process commands collected by the menu interface."""

    while not command_queue.empty():

        command, args = command_queue.get()

        if command == "exit":

            return False

        elif command == "list_robots":

            display_robots()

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
                print(f"[MissionControl] {error}")
                continue

            print(
                f"[MissionControl] Monitoring task {mission.mission_id} "
                f"created: {n} stations."
            )

        elif command == "modify_monitoring":

            mission_id, n = args

            try:
                monitoring.resize(mission_id, n)

            except ValueError as error:
                print(f"[MissionControl] {error}")
                continue

            print(
                f"[MissionControl] Monitoring task {mission_id} "
                + (f"now uses {n} drones." if n else "ended.")
            )

        elif command == "end_monitoring":

            try:
                monitoring.end(args)

            except ValueError as error:
                print(f"[MissionControl] {error}")
                continue

            print(f"[MissionControl] Monitoring task {args} ended.")

    return True


# * ============================================================
# * INITIALIZATION
# * ============================================================

def initialization():
    """Initialize Mission Control and communication."""

    global mission_control, deployments, monitoring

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
    )

    monitoring = MonitoringManager(
        mission_control,
        deployments,
        release=release_monitor,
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

        menu_thread.start()

        print(
            "[MissionControl] Connected and initialized."
        )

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

            # Deploy queued drones and keep the monitoring stations covered.
            now = time.perf_counter()
            deployments.tick(now)
            monitoring.tick(now)

            # Maintain execution frequency.
            elapsed = time.perf_counter() - loop_start
            remaining = period - elapsed

            if remaining > 0:
                time.sleep(remaining)

            else:
                print(
                    f"[MissionControl] Warning: "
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
