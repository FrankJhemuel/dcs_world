from dcs_world.robot.drone import Drone
from dcs_world.communication import Subscriber, Publisher
from dcs_world.config.config_loader import ConfigLoader
from dcs_world.geometry import Pose, Position, Vector3
from dcs_world.robot.navigation.navigation_controller import ObstaclePoint
from dcs_world.robot.obstacle_sensor import ObstacleSensingConfig, ObstacleSensor
from dcs_world.robot.utils.deployment_state import DeploymentState
from dcs_world.communication.messages import (
    ObstacleMessage,
    POIMessage,
    RobotReturnCompletedMessage,
    RobotStatusMessage,
    RobotActivationMessage,
    RobotDeactivationMessage,
    ExplorationTaskMessage,
    FormationStateMessage,
    FormationSweepTaskMessage,
    MonitoringReleaseMessage,
    MonitoringTaskMessage
)
import re

from dcs_world.coppelia.utils import get_next_drone_id

# * ============================================================
# * CONFIGURATION
# * ============================================================

# Proximity detection
DETECTION_PERIOD = 0.1  # seconds (10 Hz)
DETECTION_RANGE = 0.5    # meters: max distance at which a building counts as a POI detection

# How long a detected obstacle point is remembered. Sensor hits at the edge
# of a cone flicker in and out; remembering points briefly keeps the
# repulsive force from jittering.
OBSTACLE_MEMORY = 0.5    # seconds

# Remembered points closer than this to a new detection are replaced by it.
OBSTACLE_MERGE_DISTANCE = 0.1  # meters

# Ground obstacles carry their map ID as alias (obstacle_<n>, see
# coppelia/generate_map.py), like buildings (building_<n>).
OBSTACLE_PREFIX = "obstacle_"

# Scene objects that are never obstacles (flat surfaces below the drone).
IGNORED_OBJECT_PREFIXES = (
    "GeneratedMap_Ground",
    "GeneratedMap_Road",
)

# Status publication rate.
# Mission control only polls at 5 Hz, so publishing every simulation step
# just floods the broker. Stored drones still publish slowly so that a
# mission control started later can discover them (replaces the handshake).
STATUS_PERIOD_ACTIVE = 0.2   # seconds (5 Hz)
STATUS_PERIOD_STORED = 1.0   # seconds (1 Hz)

# Topics

# Subscribers
RESET_POSE_TOPIC_EXT = "reset_pose"
ACTIVATE_TOPIC_EXT = "activate"
DEACTIVATE_TOPIC_EXT = "deactivate"
EXPLORATION_REQUEST_TOPIC_EXT = "explore.request"

# Publishers

EXPLORATION_RESPONSE_TOPIC_EXT = "explore.response"
STATUS_TOPIC_EXT = "status"
POI_DETECTION_TOPIC_EXT = "poi"
OBSTACLE_DETECTION_TOPIC_EXT = "obstacle"
RETURN_COMPLETED_TOPIC_EXT = "return.completed"

# Monitoring
MONITORING_REQUEST_TOPIC_EXT = "monitor.request"
MONITORING_RESPONSE_TOPIC_EXT = "monitor.response"
MONITORING_RELEASE_TOPIC_EXT = "monitor.release"

# Formation sweep. Requests come from mission control; state messages are
# exchanged between the members directly. The state topics start with
# "formation." so drones don't receive each other's drone_* traffic.
FORMATION_REQUEST_TOPIC_EXT = "formation.request"
FORMATION_STATE_TOPIC_PREFIX = "formation.state."

# * ============================================================
# * CALLBACKS
# * ============================================================


def set_target_pose(pose, target_handle):
    """Update the target visualization in CoppeliaSim."""

    sim.setObjectPosition(
        target_handle,
        -1,
        [pose.x, pose.y, pose.z],
    )

    sim.setObjectOrientation(
        target_handle,
        -1,
        [0.0, 0.0, pose.yaw],
    )


# ----------------------------------------------------------
# ROBOT CALLBACKS
# ----------------------------------------------------------

def on_reset_pose(msg: Pose):
    """Reset the drone pose."""

    self.drone.reset_pose(msg)

    # The base resets the pose to its deployment point when deploying, so
    # that is where the drone must return to.
    self.drone.base_location = msg.copy()

    set_target_pose(
        self.drone.pose,
        self.target_handle,
    )


def on_activate(msg: RobotActivationMessage):
    """Activate the drone."""

    self.active = True

    # Deployed; a drone still charging stops charging and is ready for tasks.
    self.drone.activate()

    print(f"[Drone] {self.drone.id} activated.")

    publish_status()


def on_deactivate(msg: RobotDeactivationMessage):
    """Deactivate the drone."""

    self.active = False
    self.drone.deployment_state = DeploymentState.STORED

    # Abort any task in progress and report it to mission control.
    self.drone.stop_for_storage()
    publish_pending_exploration_response()
    publish_pending_monitoring_response()
    publish_formation_state()

    # The base puts the stored model back at the deployment point (the
    # drone's home); match it here. A return that was about to be reported
    # is dropped: mission control is already storing the drone.
    self.drone.reset_pose(self.drone.base_location)
    self.drone.return_completed = False

    # Otherwise it would count as seen again on the next flight.
    self.detected_obstacles = set()

    set_target_pose(
        self.drone.pose,
        self.target_handle,
    )

    print(f"[Drone] {self.drone.id} deactivated.")

    publish_status()

# ----------------------------------------------------------
# EXPLORATION CALLBACKS
# ----------------------------------------------------------


def on_exploration_request(msg: ExplorationTaskMessage):
    """Process an exploration task request."""

    response = self.drone.assign_exploration(msg)

    self.exploration_response_pub.publish(response)

    print(
        f"[Drone] Exploration task {msg.task_id}: "
        f"{response.status.name}"
    )

# ----------------------------------------------------------
# FORMATION SWEEP CALLBACKS
# ----------------------------------------------------------


def on_formation_request(msg: FormationSweepTaskMessage):
    """Process a formation sweep request."""

    response = self.drone.assign_formation_sweep(msg)

    self.exploration_response_pub.publish(response)

    print(
        f"[Drone] Formation sweep {msg.task_id}: "
        f"{response.status.name}"
    )


def on_formation_state(msg: FormationStateMessage):
    """Pass a peer's formation state to the drone (own messages ignored)."""

    if msg.id != self.drone.id:
        self.drone.on_formation_state(msg)

# ----------------------------------------------------------
# MONITORING CALLBACKS
# ----------------------------------------------------------


def on_monitoring_request(msg: MonitoringTaskMessage):
    """Process a monitoring task request."""

    response = self.drone.assign_monitoring(msg)

    self.monitoring_response_pub.publish(response)

    print(
        f"[Drone] Monitoring task {msg.task_id}: "
        f"{response.status.name}"
    )


def on_monitoring_release(msg: MonitoringReleaseMessage):
    """Leave the station and fly home; the COMPLETED response goes out now."""

    if self.drone.release_monitoring(msg.task_id):
        publish_pending_monitoring_response()

# * ============================================================
# * COMMUNICATION
# * ============================================================


def initialize_handles():
    """Initialize communication endpoint collections."""

    self.subscribers = []
    self.publishers = []


def initialize_pubsub():

    # ------------------------------------------------------
    # SUBSCRIBERS
    # ------------------------------------------------------

    # Reset pose
    self.reset_pose_sub = Subscriber(
        topic=f"{self.drone.id}.{RESET_POSE_TOPIC_EXT}",
        message_type=Pose,
        callback=on_reset_pose,
    )

    # Activation commands
    self.activate_sub = Subscriber(
        topic=f"{self.drone.id}.{ACTIVATE_TOPIC_EXT}",
        message_type=RobotActivationMessage,
        callback=on_activate,
    )

    # Deactivation commands
    self.deactivate_sub = Subscriber(
        topic=f"{self.drone.id}.{DEACTIVATE_TOPIC_EXT}",
        message_type=RobotDeactivationMessage,
        callback=on_deactivate,
    )

    # Exploration task requests
    self.exploration_request_sub = Subscriber(
        topic=f"{self.drone.id}.{EXPLORATION_REQUEST_TOPIC_EXT}",
        message_type=ExplorationTaskMessage,
        callback=on_exploration_request,
    )

    # Monitoring task requests
    self.monitoring_request_sub = Subscriber(
        topic=f"{self.drone.id}.{MONITORING_REQUEST_TOPIC_EXT}",
        message_type=MonitoringTaskMessage,
        callback=on_monitoring_request,
    )

    # Monitoring releases
    self.monitoring_release_sub = Subscriber(
        topic=f"{self.drone.id}.{MONITORING_RELEASE_TOPIC_EXT}",
        message_type=MonitoringReleaseMessage,
        callback=on_monitoring_release,
    )

    # Formation sweep requests
    self.formation_request_sub = Subscriber(
        topic=f"{self.drone.id}.{FORMATION_REQUEST_TOPIC_EXT}",
        message_type=FormationSweepTaskMessage,
        callback=on_formation_request,
    )

    # Formation state of the other members
    self.formation_state_sub = Subscriber(
        topic=f"{FORMATION_STATE_TOPIC_PREFIX}*",
        message_type=FormationStateMessage,
        callback=on_formation_state,
    )

    # ------------------------------------------------------
    # PUBLISHERS
    # ------------------------------------------------------

    # NOTE: No handshake on drone publishers. A handshake blocks the
    # simulation thread (up to 10 s per publisher) and raises if mission
    # control is not running.

    # Robot status
    self.status_pub = Publisher(
        topic=f"{self.drone.id}.{STATUS_TOPIC_EXT}",
    )

    # Exploration task responses
    self.exploration_response_pub = Publisher(
        topic=f"{self.drone.id}.{EXPLORATION_RESPONSE_TOPIC_EXT}",
    )

    # Point of interest detections
    self.poi_detection_pub = Publisher(
        topic=f"{self.drone.id}.{POI_DETECTION_TOPIC_EXT}"
    )

    # Ground obstacle detections (seen with the downward sensor)
    self.obstacle_detection_pub = Publisher(
        topic=f"{self.drone.id}.{OBSTACLE_DETECTION_TOPIC_EXT}"
    )

    self.return_pub = Publisher(
        topic=f"{self.drone.id}.{RETURN_COMPLETED_TOPIC_EXT}"
    )

    # Monitoring task responses
    self.monitoring_response_pub = Publisher(
        topic=f"{self.drone.id}.{MONITORING_RESPONSE_TOPIC_EXT}",
    )

    # Formation state, for the other members
    self.formation_state_pub = Publisher(
        topic=f"{FORMATION_STATE_TOPIC_PREFIX}{self.drone.id}",
    )

    # ------------------------------------------------------
    # REGISTER ENDPOINTS
    # ------------------------------------------------------

    self.subscribers = [
        self.reset_pose_sub,
        self.activate_sub,
        self.deactivate_sub,
        self.exploration_request_sub,
        self.monitoring_request_sub,
        self.monitoring_release_sub,
        self.formation_request_sub,
        self.formation_state_sub,
    ]

    self.publishers = [
        self.status_pub,
        self.exploration_response_pub,
        self.poi_detection_pub,
        self.obstacle_detection_pub,
        self.return_pub,
        self.monitoring_response_pub,
        self.formation_state_pub,
    ]


def receive_messages():
    """Process pending messages from all subscribers."""

    for subscriber in self.subscribers:
        subscriber.receive()


def publish_pending_exploration_response():
    """Publish a pending exploration lifecycle response."""

    response = self.drone.consume_exploration_response()

    if response is not None:
        self.exploration_response_pub.publish(response)

        print(
            f"[Drone] Exploration task {response.task_id}: "
            f"{response.status.name}"
        )


def publish_pending_monitoring_response():
    """Publish a pending monitoring lifecycle response."""

    response = self.drone.consume_monitoring_response()

    if response is not None:
        self.monitoring_response_pub.publish(response)

        print(
            f"[Drone] Monitoring task {response.task_id}: "
            f"{response.status.name}"
        )


def publish_formation_state():
    """Publish the formation state when due (rate set by the drone)."""

    while (message := self.drone.consume_formation_state()) is not None:
        self.formation_state_pub.publish(message)


def publish_status():
    """Publish the current robot status."""

    self.status_pub.publish(
        RobotStatusMessage.from_robot(self.drone)
    )

    self.last_status_time = sim.getSimulationTime()


def publish_status_throttled(period: float):
    """Publish the robot status at most once per period."""

    if sim.getSimulationTime() - self.last_status_time >= period:
        publish_status()


def publish_poi_detection():
    """Publish newly detected points of interest (once per building)."""

    new_buildings = self.detected_buildings - self.reported_buildings

    if not new_buildings:
        return

    timestamp = sim.getSimulationTime()

    for building_id in new_buildings:
        poi_message = POIMessage(
            timestamp=timestamp,
            id=self.drone.id,
            building_id=building_id,
        )
        self.poi_detection_pub.publish(poi_message)

    self.reported_buildings |= new_buildings
        # print(
        #     f"[Drone] Detected POI: {building_id} at time {poi_message.timestamp}")


def publish_obstacle_detection():
    """Publish the ground obstacles seen, once per sighting, with their
    measured position."""

    if not self.detected_obstacles:
        return

    timestamp = sim.getSimulationTime()

    for obstacle_id in self.detected_obstacles:
        if not self.obstacle_sensor.sighted(obstacle_id, timestamp):
            continue

        x, y, _ = sim.getObjectPosition(self.obstacle_handles[obstacle_id], -1)
        position, variance = self.obstacle_sensor.measure(Position(x, y))

        self.obstacle_detection_pub.publish(
            ObstacleMessage(
                timestamp=timestamp,
                id=self.drone.id,
                obstacle_id=obstacle_id,
                position=position,
                variance=variance,
            )
        )


def cleanup_pubsub():
    """Close all communication endpoints."""

    for endpoint in self.subscribers + self.publishers:
        try:
            endpoint.close()
        except Exception as error:
            print(f"[Drone] Failed to close endpoint: {error}")

    self.subscribers.clear()
    self.publishers.clear()

# * ============================================================
# * SENSOR
# * ============================================================


def read_sensor(sensor_handle):
    """Read a proximity sensor without computing it twice.

    Sensors handled automatically by CoppeliaSim are already computed in the
    sensing phase, so their last result is just read. Only sensors flagged
    for explicit handling are computed here.
    """

    if sensor_handle in self.explicit_sensors:
        return sim.handleProximitySensor(sensor_handle)

    return sim.readProximitySensor(sensor_handle)


def detect_objects():
    """Detect obstacles and buildings with the directional proximity sensors.

    - Hits on the drone itself, the ground and roads are ignored.
    - Obstacle points are remembered for OBSTACLE_MEMORY seconds.
    - Buildings within DETECTION_RANGE are recorded as POI detections.
    - The downward sensor records ground obstacles as obstacle detections
      and buildings (roofs) as POI detections.
    """

    now = sim.getSimulationTime()

    self.detected_buildings = set()
    self.detected_obstacles = set()

    # Forget obstacle points older than OBSTACLE_MEMORY.
    self.obstacle_memory = [
        (timestamp, pose)
        for timestamp, pose in self.obstacle_memory
        if now - timestamp <= OBSTACLE_MEMORY
    ]

    for direction, sensor_handle in self.proximity_sensors.items():

        result, distance, point, object_handle, normal = read_sensor(
            sensor_handle
        )

        if result <= 0:
            continue

        # Never treat the drone's own body as an obstacle.
        if object_handle in self.own_handles:
            continue

        object_name = sim.getObjectAlias(object_handle)

        if object_name.startswith(IGNORED_OBJECT_PREFIXES):
            continue

        # Transform detection point directly into world coordinates.
        sensor_matrix = sim.getObjectMatrix(sensor_handle, -1)

        world_point = sim.multiplyVector(
            sensor_matrix,
            point
        )

        # The surface normal is a direction: rotate it only (no translation).
        rotation = list(sensor_matrix)
        rotation[3] = rotation[7] = rotation[11] = 0.0

        world_normal = sim.multiplyVector(rotation, normal)

        obstacle = ObstaclePoint(
            position=Vector3(*world_point[:3]),
            normal=Vector3(*world_normal[:3]),
        )

        # Replace remembered points at (nearly) the same spot, so a wall seen
        # repeatedly is not counted several times (which would multiply its
        # repulsive force).
        self.obstacle_memory = [
            (timestamp, remembered)
            for timestamp, remembered in self.obstacle_memory
            if (remembered.position - obstacle.position).magnitude
            > OBSTACLE_MERGE_DISTANCE
        ]

        self.obstacle_memory.append((now, obstacle))

        if (
            object_name.startswith("building_")
            and distance <= DETECTION_RANGE
        ):
            self.detected_buildings.add(object_name)

    self.obstacles = [pose for _, pose in self.obstacle_memory]

    # Whatever is directly below (used when descending after a hop).
    self.drone.below_distance = read_below()

    # Whatever is directly above (the drone never climbs into it).
    self.drone.above_distance = read_above()


def read_below():
    """Distance to whatever is directly below the drone, or None.

    Hits on the drone itself, the ground and roads are ignored, so a hit is
    a roof, a ground obstacle or another drone: something the drone must not
    descend onto. Ground obstacles are also recorded in detected_obstacles,
    and buildings in detected_buildings (POIs), without DETECTION_RANGE: the
    sensor's own reach is the limit. A roof is only below the drone at the
    escape altitude, about 0.5 m down.
    """

    result, distance, _, object_handle, _ = read_sensor(self.prox_below)

    if result <= 0 or object_handle in self.own_handles:
        return None

    object_name = sim.getObjectAlias(object_handle)

    if object_name.startswith(IGNORED_OBJECT_PREFIXES):
        return None

    if object_name.startswith(OBSTACLE_PREFIX):
        self.detected_obstacles.add(object_name)
        self.obstacle_handles[object_name] = object_handle

    elif object_name.startswith("building_"):
        self.detected_buildings.add(object_name)

    return distance


def read_above():
    """Distance to whatever is directly above the drone, or None.

    Same filtering as read_below. Nothing is recorded: above the drone there
    is only another drone (or, under a roof edge, a building). None while the
    model has no prox_up sensor.
    """

    if self.prox_up == -1:
        return None

    result, distance, _, object_handle, _ = read_sensor(self.prox_up)

    if result <= 0 or object_handle in self.own_handles:
        return None

    if sim.getObjectAlias(object_handle).startswith(IGNORED_OBJECT_PREFIXES):
        return None

    return distance

# * ============================================================
# * INITIALIZATION
# * ============================================================


def sysCall_init():

    global sim
    sim = require("sim")

    # ------------------------------------------------------
    # GLOBAL VARIABLES
    # ------------------------------------------------------
    self.obstacles = []
    self.obstacle_memory = []  # list of (sim time, ObstaclePoint)
    self.detected_buildings = set()
    self.reported_buildings = set()
    self.detected_obstacles = set()
    self.obstacle_handles = {}  # obstacle ID -> handle

    sensing = ConfigLoader.load(
        "obstacle_sensing_config.yaml", ObstacleSensingConfig
    )
    self.obstacle_sensor = ObstacleSensor(
        sensing.drone_position_std, sensing.sighting_gap
    )

    self.detection_timer = 0.0
    self.last_status_time = float("-inf")

    # ------------------------------------------------------
    # INITIALIZE HANDLES
    # ------------------------------------------------------

    initialize_handles()

    # ------------------------------------------------------
    # OBJECT REFERENCES
    # ------------------------------------------------------

    self.drone_handle = sim.getObject("..")
    self.target_handle = sim.getObject("../target")
    self.base_handle = sim.getObject("../base")
    self.prox_front = sim.getObject("../prox_front")
    self.prox_back = sim.getObject("../prox_back")
    self.prox_left = sim.getObject("../prox_left")
    self.prox_right = sim.getObject("../prox_right")
    self.prox_below = sim.getObject("../prox_below")
    # Upward sensor; -1 while the model does not have it yet.
    self.prox_up = sim.getObject("../prox_up", {"noError": True})

    self.proximity_sensors = {
        "front": self.prox_front,
        "back": self.prox_back,
        "left": self.prox_left,
        "right": self.prox_right,
    }

    # Objects belonging to this drone, which its own sensors must ignore.
    # Collected before the target is detached below.
    self.own_handles = set(
        sim.getObjectsInTree(self.drone_handle, sim.handle_all, 0)
    )
    self.own_handles.add(self.target_handle)

    # Sensors flagged for explicit handling must be computed by this script;
    # all others are computed automatically and only need to be read.
    self.explicit_sensors = {
        handle
        for handle in (*self.proximity_sensors.values(), self.prox_below,
                       self.prox_up)
        if handle != -1 and sim.getExplicitHandling(handle) & 1
    }

    # Detach target while preserving world pose
    sim.setObjectParent(
        self.target_handle,
        -1,
        True,
    )

    # ------------------------------------------------------
    # ROBOT IDENTIFICATION
    # ------------------------------------------------------

    # Use the alias assigned by the base (e.g. "drone_3") so the drone's
    # topics always match the names the base uses. Fall back to the shared
    # counter only if the alias has not been set.
    alias = sim.getObjectAlias(self.drone_handle)

    if re.fullmatch(r"drone_\d+", alias):
        robot_id = alias
    else:
        robot_id = get_next_drone_id(sim)

    print(f"[Drone ID] {robot_id}")

    # ------------------------------------------------------
    # INITIAL POSE
    # ------------------------------------------------------

    position = sim.getObjectPosition(
        self.drone_handle,
        -1,
    )

    orientation = sim.getObjectOrientation(
        self.drone_handle,
        -1,
    )

    init_pose = Pose.from_coordinates(
        x=position[0],
        y=position[1],
        z=position[2],
        yaw=orientation[2],
    )

    # ------------------------------------------------------
    # DRONE INITIALIZATION
    # ------------------------------------------------------

    # The drone starts at the base's deployment point, so that is its base.
    self.drone = Drone(
        id=str(robot_id),
        init_pose=init_pose,
        init_soc=100.0,
        base_location=init_pose,
    )

    self.dt = sim.getSimulationTimeStep()

    # Initial state: stored
    self.active = False

    # ------------------------------------------------------
    # COMMUNICATION INITIALIZATION
    # ------------------------------------------------------

    initialize_pubsub()

    # Initial status publication
    publish_status()

    print(
        f"Publishing initial status for drone {self.drone.id} "
        f"in topic '{self.status_pub.topic}'."
    )


# * ============================================================
# * ACTUATION
# * ============================================================

def sysCall_actuation():

    # Receive pending messages
    receive_messages()

    # While stored the drone does not fly, but it charges and keeps
    # announcing its status slowly.
    if not self.active:
        self.drone.run_stored(self.dt)
        publish_status_throttled(STATUS_PERIOD_STORED)
        return

    # Execute autonomous behavior
    self.drone.run(self.dt,
                   obstacle_poses=self.obstacles)

    # if self.drone.id == "drone_2":
    #     print(
    #         f"[{self.drone.id}] "
    #         f"Position: {self.drone.pose} | "
    #         f"Target: {self.drone._monitoring_target}"
    #     )

    if self.drone.return_completed:
        self.return_pub.publish(
            RobotReturnCompletedMessage(id=self.drone.id)
        )
        self.drone.return_completed = False

    # Publish task lifecycle events
    publish_pending_exploration_response()
    publish_pending_monitoring_response()

    # Share the formation state with the other members
    publish_formation_state()

    # ------------------------------------------------------
    # UPDATE TARGET VISUALIZATION
    # ------------------------------------------------------

    set_target_pose(
        self.drone.pose,
        self.target_handle,
    )

    # Publish robot telemetry (rate-limited)
    publish_status_throttled(STATUS_PERIOD_ACTIVE)

    # Publish detected POIs and ground obstacles
    publish_poi_detection()
    publish_obstacle_detection()

# * ============================================================
# * SENSING
# * ============================================================


def sysCall_sensing():

    if not self.active:
        return

    self.detection_timer += self.dt

    if self.detection_timer >= DETECTION_PERIOD:
        self.detection_timer = 0.0
        detect_objects()

        # if self.drone.id == "drone_2":
        #     print(
        #         f"[{self.drone.id}] "
        #         f"Obstacles: {len(self.obstacles)} | "
        #         f"{self.obstacles}"
        #     )


# * ============================================================
# * CLEANUP
# * ============================================================

def sysCall_cleanup():

    cleanup_pubsub()

    # The target was detached from the drone model in sysCall_init, so
    # removing the drone model would not remove it (one orphaned target
    # leaked per drone per run). Re-attach it to the drone so it is removed
    # together with the model (and the hierarchy is restored when the drone
    # is a static part of the scene). If the drone is already gone, remove
    # the target directly.
    try:
        if not sim.isHandle(self.target_handle):
            return

        if sim.isHandle(self.drone_handle):
            sim.setObjectParent(self.target_handle, self.drone_handle, True)
        else:
            sim.removeObject(self.target_handle)

    except Exception as error:
        print(f"[Drone] Failed to clean up target: {error}")