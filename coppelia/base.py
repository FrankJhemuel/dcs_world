import os

from dcs_world.communication import Publisher, Subscriber
from dcs_world.communication.messages import (
    RobotDeploymentMessage,
    RobotStorageMessage,
    RobotActivationMessage,
    RobotDeactivationMessage,
    RobotManagementStatus,
    RobotManagementResponseMessage
)
from dcs_world.geometry import Pose

from dcs_world.coppelia.utils import DRONE_ID_SIGNAL


# * ============================================================
# * CONFIGURATION
# * ============================================================

NUM_DRONES = 5
DRONE_NAME_PREFIX = "drone"

DRONE_MODEL_FILENAME = "drone.ttm"

DEPLOY_TOPIC = "base.deploy"
STORE_TOPIC = "base.store"

DEPLOY_RESPONSE_TOPIC = "base.deploy.response"
STORE_RESPONSE_TOPIC = "base.store.response"

# * ============================================================
# * INITIALIZATION
# * ============================================================

def sysCall_init():

    global sim
    sim = require("sim")

    # ------------------------------------------------------
    # MODEL PROPERTIES
    # ------------------------------------------------------

    global INACTIVE_PROPERTIES

    INACTIVE_PROPERTIES = (
        sim.modelproperty_not_visible
        | sim.modelproperty_not_dynamic
        | sim.modelproperty_not_respondable
    )

    # ------------------------------------------------------
    # SIMULATION OBJECTS
    # ------------------------------------------------------

    self.base_handle = sim.getObject("..")

    self.deployment_point = sim.getObject(
        "../DeploymentPoint"
    )

    # ------------------------------------------------------
    # ROBOT REGISTRY
    # ------------------------------------------------------

    self.drones = {}
    self.model_properties = {}

    # ------------------------------------------------------
    # COMMUNICATION REGISTRY
    # ------------------------------------------------------

    self.pose_publishers = {}
    self.activation_publishers = {}
    self.deactivation_publishers = {}

    # ------------------------------------------------------
    # COMMUNICATION - BASE
    # ------------------------------------------------------

    self.deploy_subscriber = Subscriber(
        topic=DEPLOY_TOPIC,
        message_type=RobotDeploymentMessage,
        callback=on_deploy
    )

    self.store_subscriber = Subscriber(
        topic=STORE_TOPIC,
        message_type=RobotStorageMessage,
        callback=on_store
    )

    self.deploy_response_publisher = Publisher(
        topic=DEPLOY_RESPONSE_TOPIC
    )

    self.store_response_publisher = Publisher(
        topic=STORE_RESPONSE_TOPIC
    )

    # ------------------------------------------------------
    # INITIALIZE DRONE INVENTORY
    # ------------------------------------------------------

    initialize_drone_inventory()

    print(
        f"[Base] Initialized with {len(self.drones)} drones."
    )


# * ============================================================
# * SIMULATION CALLBACKS
# * ============================================================

def sysCall_actuation():

    self.deploy_subscriber.receive()
    self.store_subscriber.receive()


def sysCall_cleanup():

    # ------------------------------------------------------
    # SUBSCRIBERS
    # ------------------------------------------------------

    self.deploy_subscriber.close()
    self.store_subscriber.close()

    # ------------------------------------------------------
    # BASE PUBLISHERS
    # ------------------------------------------------------

    self.deploy_response_publisher.close()
    self.store_response_publisher.close()

    # ------------------------------------------------------
    # PER-DRONE PUBLISHERS
    # ------------------------------------------------------

    for publisher in self.pose_publishers.values():
        publisher.close()

    for publisher in self.activation_publishers.values():
        publisher.close()

    for publisher in self.deactivation_publishers.values():
        publisher.close()

    # ------------------------------------------------------
    # REMOVE LOADED DRONE MODELS
    # ------------------------------------------------------
    # Models loaded with sim.loadModel during simulation are NOT removed
    # automatically when the simulation stops. Without this, every
    # start/stop cycle adds NUM_DRONES more drones (each with its own
    # Python script process), which eventually exhausts memory.

    remove_drone_models()

    print("[Base] Stopped.")


def remove_drone_models():
    """Remove all drone models loaded by this script."""

    for id, drone_handle in self.drones.items():
        try:
            if sim.isHandle(drone_handle):
                # Delayed: removing it right away destroys the drone's script
                # interpreter while the scripts are being cleaned up, which
                # crashed CoppeliaSim on stop (free(): invalid pointer).
                sim.removeModel(drone_handle, True)
        except Exception as error:
            print(f"[Base] Failed to remove {id}: {error}")

    self.drones.clear()
    self.model_properties.clear()


# * ============================================================
# * DRONE INVENTORY
# * ============================================================

def initialize_drone_inventory():

    # ------------------------------------------------------
    # RESOLVE MODEL PATH
    # ------------------------------------------------------

    scene_path = sim.getStringParam(
        sim.stringparam_scene_path
    )

    scene_dir = os.path.dirname(scene_path)

    model_dir = os.path.join(
        scene_dir,
        "model"
    )

    drone_model_path = os.path.join(
        model_dir,
        DRONE_MODEL_FILENAME
    )

    if not os.path.isfile(drone_model_path):
        raise FileNotFoundError(
            f"Drone model not found: {drone_model_path}"
        )

    # ------------------------------------------------------
    # DETERMINE INITIAL ID COUNTER
    # ------------------------------------------------------

    counter = sim.getInt32Signal(DRONE_ID_SIGNAL)

    if counter is None:
        counter = 0

    # ------------------------------------------------------
    # DEPLOYMENT POSITION
    # ------------------------------------------------------

    position = sim.getObjectPosition(
        self.deployment_point,
        -1
    )

    orientation = sim.getObjectOrientation(
        self.deployment_point,
        -1
    )

    # ------------------------------------------------------
    # LOAD DRONE MODELS
    # ------------------------------------------------------

    for i in range(NUM_DRONES):

        id = f"{DRONE_NAME_PREFIX}_{counter + i + 1}"

        print(f"[Base] Loading {id}...")

        # Load model
        drone_handle = sim.loadModel(
            drone_model_path
        )

        # Assign model alias
        sim.setObjectAlias(
            drone_handle,
            id
        )

        # --------------------------------------------------
        # INITIAL POSITION
        # --------------------------------------------------

        sim.setObjectPosition(
            drone_handle,
            -1,
            position
        )

        sim.setObjectOrientation(
            drone_handle,
            -1,
            orientation
        )

        # --------------------------------------------------
        # SAVE ORIGINAL MODEL PROPERTIES
        # --------------------------------------------------

        self.model_properties[id] = (
            sim.getModelProperty(drone_handle)
        )

        # --------------------------------------------------
        # DEACTIVATE DRONE
        # --------------------------------------------------

        deactivate_drone(drone_handle)

        # --------------------------------------------------
        # REGISTER MODEL HANDLE
        # --------------------------------------------------

        self.drones[id] = drone_handle

        # --------------------------------------------------
        # COMMUNICATION PUBLISHERS
        # --------------------------------------------------

        self.pose_publishers[id] = Publisher(
            topic=f"{id}.reset_pose"
        )

        self.activation_publishers[id] = Publisher(
            topic=f"{id}.activate"
        )

        self.deactivation_publishers[id] = Publisher(
            topic=f"{id}.deactivate"
        )

        print(f"[Base] Loaded {id}.")

    # Reserve the IDs used above so any other ID allocation
    # (see dcs_world.coppelia.utils) does not collide with them.
    sim.setInt32Signal(DRONE_ID_SIGNAL, counter + NUM_DRONES)

    print(
        f"[Base] Successfully loaded {NUM_DRONES} drones."
    )


# * ============================================================
# * DRONE DEPLOYMENT
# * ============================================================

def on_deploy(message: RobotDeploymentMessage):

    id = message.id

    try:

        # --------------------------------------------------
        # VALIDATION
        # --------------------------------------------------

        drone_handle = self.drones.get(id)

        if drone_handle is None:
            raise ValueError(
                f"Unknown drone: {id}"
            )

        current_properties = sim.getModelProperty(
            drone_handle
        )

        if not (
            current_properties
            & sim.modelproperty_not_visible
        ):
            raise ValueError(
                f"{id} is already deployed."
            )

        # --------------------------------------------------
        # MOVE TO THE DEPLOYMENT POINT
        # --------------------------------------------------

        pose = move_to_deployment_point(drone_handle)

        # --------------------------------------------------
        # SYNCHRONIZE INTERNAL DRONE POSE
        # --------------------------------------------------

        # Also makes the deployment point the drone's home.
        self.pose_publishers[id].publish(pose)

        # --------------------------------------------------
        # ACTIVATE DRONE
        # --------------------------------------------------

        activate_drone(
            drone_handle,
            id
        )

        self.activation_publishers[id].publish(
            RobotActivationMessage(id=id)
        )

        print(f"[Base] Deployed {id}.")

        response = RobotManagementResponseMessage(
            id=id,
            status=RobotManagementStatus.SUCCEEDED
        )

    except Exception as error:

        print(
            f"[Base] Deployment failed for {id}: {error}"
        )

        response = RobotManagementResponseMessage(
            id=id,
            status=RobotManagementStatus.FAILED,
            reason=str(error)
        )

    # ------------------------------------------------------
    # PUBLISH DEPLOYMENT RESULT
    # ------------------------------------------------------

    publish_management_response(
        self.deploy_response_publisher,
        response
    )


# * ============================================================
# * DRONE STORAGE
# * ============================================================

def on_store(message: RobotStorageMessage):

    id = message.id

    try:

        # --------------------------------------------------
        # VALIDATION
        # --------------------------------------------------

        drone_handle = self.drones.get(id)

        if drone_handle is None:
            raise ValueError(
                f"Unknown drone: {id}"
            )

        current_properties = sim.getModelProperty(
            drone_handle
        )

        if current_properties & sim.modelproperty_not_visible:
            raise ValueError(
                f"{id} is already stored."
            )

        # --------------------------------------------------
        # DEACTIVATE DRONE
        # --------------------------------------------------

        self.deactivation_publishers[id].publish(
            RobotDeactivationMessage(id=id)
        )

        deactivate_drone(drone_handle)

        # --------------------------------------------------
        # BACK TO THE DEPLOYMENT POINT
        # --------------------------------------------------

        # A stored drone is always at home, even if it was stored in the
        # middle of a flight. Only the model is moved here: the drone resets
        # its own pose to its home when it is deactivated, so no second
        # message can reach it while it is still flying.
        move_to_deployment_point(drone_handle)

        print(f"[Base] Stored {id}.")

        response = RobotManagementResponseMessage(
            id=id,
            status=RobotManagementStatus.SUCCEEDED
        )

    except Exception as error:

        print(
            f"[Base] Storage failed for {id}: {error}"
        )

        response = RobotManagementResponseMessage(
            id=id,
            status=RobotManagementStatus.FAILED,
            reason=str(error)
        )

    # ------------------------------------------------------
    # PUBLISH STORAGE RESULT
    # ------------------------------------------------------

    publish_management_response(
        self.store_response_publisher,
        response
    )


# * ============================================================
# * MANAGEMENT RESPONSE
# * ============================================================

def publish_management_response(
    publisher: Publisher,
    response: RobotManagementResponseMessage
):

    try:
        publisher.publish(response)

    except Exception as error:

        print(
            f"[Base] Failed to publish management response "
            f"for {response.id}: {error}"
        )


# * ============================================================
# * MODEL ACTIVATION
# * ============================================================

def activate_drone(
    drone_handle: int,
    id: str
):

    original_properties = self.model_properties[id]

    sim.setModelProperty(
        drone_handle,
        original_properties
    )

    set_drone_detectable(drone_handle, True)


def deactivate_drone(drone_handle: int):

    properties = sim.getModelProperty(
        drone_handle
    )

    sim.setModelProperty(
        drone_handle,
        properties | INACTIVE_PROPERTIES
    )

    set_drone_detectable(drone_handle, False)

# * ============================================================
# * HELPER FUNCTIONS
# * ============================================================


def move_to_deployment_point(drone_handle: int) -> Pose:
    """Put the drone model at the deployment point and return that pose."""

    position = sim.getObjectPosition(
        self.deployment_point,
        -1
    )

    orientation = sim.getObjectOrientation(
        self.deployment_point,
        -1
    )

    sim.setObjectPosition(
        drone_handle,
        -1,
        position
    )

    sim.setObjectOrientation(
        drone_handle,
        -1,
        orientation
    )

    return Pose.from_coordinates(
        x=position[0],
        y=position[1],
        z=position[2],
        yaw=orientation[2]
    )


def set_drone_detectable(drone_handle: int, enabled: bool):
    """Enable or disable proximity sensor detectability."""

    shapes = sim.getObjectsInTree(
        drone_handle,
        sim.object_shape_type,
        0
    )

    for shape in shapes:

        properties = sim.getObjectSpecialProperty(shape)

        if enabled:
            properties |= sim.objectspecialproperty_detectable
        else:
            properties &= ~sim.objectspecialproperty_detectable

        sim.setObjectSpecialProperty(shape, properties)
