from dcs_world.robot.drone import Drone
from dcs_world.communication import Subscriber, Publisher
from dcs_world.geometry import Pose
from dcs_world.robot.utils.deployment_state import DeploymentState
from dcs_world.communication.messages import (
    POIMessage,
    RobotReturnCompletedMessage,
    RobotStatusMessage,
    RobotActivationMessage,
    RobotDeactivationMessage,
    ExplorationTaskMessage,
)
from dcs_world.coppelia.utils import get_next_drone_id
from dcs_world.system.model.poi_model import POIModel

# ============================================================
# CONFIGURATION
# ============================================================

# Proximity detection
DETECTION_PERIOD = 0.1  # seconds (10 Hz)
DETECTION_RANGE = 0.5    # meters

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
RETURN_COMPLETED_TOPIC_EXT = "return.completed"

# ============================================================
# CALLBACKS
# ============================================================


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


# ------------------------------------------------------------
# Robot callbacks
# ------------------------------------------------------------

def on_reset_pose(msg: Pose):
    """Reset the drone pose."""

    self.drone.reset_pose(msg)

    set_target_pose(
        self.drone.pose,
        self.target_handle,
    )


def on_activate(msg: RobotActivationMessage):
    """Activate the drone."""

    self.active = True
    self.drone.deployment_state = DeploymentState.DEPLOYED

    print(f"[Drone] {self.drone.id} activated.")

    # self.publish_status()


def on_deactivate(msg: RobotDeactivationMessage):
    """Deactivate the drone."""

    self.active = False
    self.drone.deployment_state = DeploymentState.STORED

    print(f"[Drone] {self.drone.id} deactivated.")

    # self.publish_status()

# ------------------------------------------------------------
# Exploration callbacks
# ------------------------------------------------------------


def on_exploration_request(msg: ExplorationTaskMessage):
    """Process an exploration task request."""

    response = self.drone.assign_exploration(msg)

    self.exploration_response_pub.publish(response)

    print(
        f"[Drone] Exploration task {msg.task_id}: "
        f"{response.status.name}"
    )


# ============================================================
# COMMUNICATION
# ============================================================

def initialize_handles():
    """Initialize communication endpoint collections."""

    self.subscribers = []
    self.publishers = []


def initialize_pubsub():

    # --------------------------------------------------------
    # Subscribers
    # --------------------------------------------------------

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

    # --------------------------------------------------------
    # Publishers
    # --------------------------------------------------------

    # Robot status
    self.status_pub = Publisher(
        topic=f"{self.drone.id}.{STATUS_TOPIC_EXT}",
        handshake=True,
    )

    # Exploration task responses
    self.exploration_response_pub = Publisher(
        topic=f"{self.drone.id}.{EXPLORATION_RESPONSE_TOPIC_EXT}",
        handshake=True,
    )

    # Point of interest detections
    self.poi_detection_pub = Publisher(
        topic=f"{self.drone.id}.{POI_DETECTION_TOPIC_EXT}"
    )

    self.return_pub = Publisher(
        topic=f"{self.drone.id}.{RETURN_COMPLETED_TOPIC_EXT}"
    )

    # --------------------------------------------------------
    # Register endpoints
    # --------------------------------------------------------

    self.subscribers = [
        self.reset_pose_sub,
        self.activate_sub,
        self.deactivate_sub,
        self.exploration_request_sub,
    ]

    self.publishers = [
        self.status_pub,
        self.exploration_response_pub,
        self.poi_detection_pub,
        self.return_pub,
    ]


def receive_messages():
    """Process pending messages from all subscribers."""

    for subscriber in self.subscribers:
        subscriber.receive()


def publish_pending_task_response():
    """Publish a pending exploration lifecycle response."""

    response = self.drone.consume_task_response()

    if response is not None:
        self.exploration_response_pub.publish(response)

        print(
            f"[Drone] Exploration task {response.task_id}: "
            f"{response.status.name}"
        )


def publish_status():
    """Publish the current robot status."""

    self.status_pub.publish(
        RobotStatusMessage.from_robot(self.drone)
    )


def publish_poi_detection():
    """Publish a detected point of interest."""

    for building_id in self.detected_buildings:
        poi_message = POIMessage(
            timestamp=sim.getSimulationTime(),
            id=self.drone.id,
            building_id=building_id,
        )
        self.poi_detection_pub.publish(poi_message)
        # print(
        #     f"[Drone] Detected POI: {building_id} at time {poi_message.timestamp}")


def cleanup_pubsub():
    """Close all communication endpoints."""

    for endpoint in self.subscribers + self.publishers:
        endpoint.close()

    self.subscribers.clear()
    self.publishers.clear()

# ============================================================
# SENSOR
# ============================================================


def detect_objects():
    """Detect the closest object from each directional proximity sensor."""

    self.obstacles = []
    self.detected_buildings = set()

    for direction, sensor_handle in self.proximity_sensors.items():

        result, distance, point, object_handle, normal = (
            sim.handleProximitySensor(sensor_handle)
        )

        if result <= 0:
            continue

        object_name = sim.getObjectAlias(object_handle)

        # Detection point is expressed in the sensor's reference frame.
        # Transform it into the drone's reference frame.
        sensor_matrix = sim.getObjectMatrix(sensor_handle, -1)
        world_point = sim.multiplyVector(sensor_matrix, point)

        drone_matrix = sim.getObjectMatrix(self.drone_handle, -1)
        inverse_drone_matrix = sim.getMatrixInverse(drone_matrix)

        relative_point = sim.multiplyVector(
            inverse_drone_matrix,
            world_point
        )

        obstacle_pose = Pose.from_coordinates(
            x=relative_point[0],
            y=relative_point[1],
            z=relative_point[2],
            yaw=0.0  # Orientation is not relevant for obstacles
        )

        self.obstacles.append(obstacle_pose)

        if object_name.startswith("building_"):
            self.detected_buildings.add(object_name)

# ============================================================
# INITIALIZATION
# ============================================================


def sysCall_init():

    global sim
    sim = require("sim")

    # --------------------------------------------------------
    # Global Variables
    # --------------------------------------------------------
    self.obstacles = []
    self.detected_buildings = set()

    self.detection_timer = 0.0

    # --------------------------------------------------------
    # Initialize handles
    # --------------------------------------------------------

    initialize_handles()

    # --------------------------------------------------------
    # Object references
    # --------------------------------------------------------

    self.drone_handle = sim.getObject("..")
    self.target_handle = sim.getObject("../target")
    self.base_handle = sim.getObject("../base")
    self.prox_front = sim.getObject("../prox_front")
    self.prox_back = sim.getObject("../prox_back")
    self.prox_left = sim.getObject("../prox_left")
    self.prox_right = sim.getObject("../prox_right")

    self.proximity_sensors = {
        "front": self.prox_front,
        "back": self.prox_back,
        "left": self.prox_left,
        "right": self.prox_right,
    }

    # Detach target while preserving world pose
    sim.setObjectParent(
        self.target_handle,
        -1,
        True,
    )

    # --------------------------------------------------------
    # Robot identification
    # --------------------------------------------------------

    robot_id = get_next_drone_id(sim)

    print(f"[Drone ID] Generated: {robot_id}")

    # --------------------------------------------------------
    # Initial pose
    # --------------------------------------------------------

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

    # --------------------------------------------------------
    # Drone initialization
    # --------------------------------------------------------

    self.drone = Drone(
        id=str(robot_id),
        init_pose=init_pose,
        init_soc=100.0,
    )

    self.dt = sim.getSimulationTimeStep()

    # Initial state: stored
    self.active = False

    # --------------------------------------------------------
    # Communication initialization
    # --------------------------------------------------------

    initialize_pubsub()

    # Initial status publication
    publish_status()

    print(
        f"Publishing initial status for drone {self.drone.id} "
        f"in topic '{self.status_pub.topic}'."
    )


# ============================================================
# ACTUATION
# ============================================================

def sysCall_actuation():

    # Receive pending messages
    receive_messages()

    # Do not update drone while stored
    if not self.active:
        return

    # Execute autonomous behavior
    self.drone.run(self.dt,
                   obstacle_poses=self.obstacles)

    if self.drone.return_completed:
        self.return_pub.publish(
            RobotReturnCompletedMessage(id=self.drone.id)
        )
        self.drone.return_completed = False

    # Publish task lifecycle events
    publish_pending_task_response()

    # --------------------------------------------------------
    # Update target visualization
    # --------------------------------------------------------

    set_target_pose(
        self.drone.pose,
        self.target_handle,
    )

    # Publish robot telemetry
    publish_status()

    # Publish detected POIs
    publish_poi_detection()

# ============================================================
# SENSING
# ============================================================


def sysCall_sensing():

    if not self.active:
        return

    self.detection_timer += self.dt

    if self.detection_timer >= DETECTION_PERIOD:
        self.detection_timer = 0.0
        detect_objects()


# ============================================================
# CLEANUP
# ============================================================

def sysCall_cleanup():
    cleanup_pubsub()
