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

from dcs_world.coppelia.utils import (
    DRONE_ID_SIGNAL,
    GROUND_ROBOT_ID_SIGNAL,
    set_detectable,
    set_model_present,
)


# * ============================================================
# * CONFIGURATION
# * ============================================================

NUM_DRONES = 8
NUM_GROUND_ROBOTS = 5

# The ground robots are scaled by this when loaded, so they can turn in the
# streets. Scales everything, also the range of prox_front. 1.0 = as saved.
GROUND_ROBOT_SCALE = 0.75

# The robots to load: ID prefix, number, model file, deployment point (a dummy
# under the base), the signal that keeps their IDs unique, and the scale.
# Robots whose model or deployment point is missing are skipped with a warning.
FLEETS = (
    ("drone", NUM_DRONES, "drone.ttm",
     "../DeploymentPoint", DRONE_ID_SIGNAL, 1.0),
    ("ground_robot", NUM_GROUND_ROBOTS, "ground_robot.ttm",
     "../GroundDeploymentPoint", GROUND_ROBOT_ID_SIGNAL, GROUND_ROBOT_SCALE),
)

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
    # ROBOT REGISTRY
    # ------------------------------------------------------

    self.robots = {}             # ID -> model handle
    self.deployment_points = {}  # ID -> dummy handle
    self.model_properties = {}

    # Robots that are out. Not the same as visible: a ground robot hides
    # itself while it is inside a building.
    self.deployed = set()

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
    # LOAD THE ROBOTS
    # ------------------------------------------------------

    for fleet in FLEETS:
        load_fleet(*fleet)

    print(
        f"[Base] Initialized with {len(self.robots)} robots."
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
    # PER-ROBOT PUBLISHERS
    # ------------------------------------------------------

    for publisher in self.pose_publishers.values():
        publisher.close()

    for publisher in self.activation_publishers.values():
        publisher.close()

    for publisher in self.deactivation_publishers.values():
        publisher.close()

    # ------------------------------------------------------
    # REMOVE LOADED MODELS
    # ------------------------------------------------------
    # Models loaded with sim.loadModel during simulation are NOT removed
    # automatically when the simulation stops. Without this, every
    # start/stop cycle adds another set of robots (each with its own
    # Python script process), which eventually exhausts memory.

    remove_models()

    print("[Base] Stopped.")


def remove_models():
    """Remove all robot models loaded by this script."""

    for id, robot_handle in self.robots.items():
        try:
            if sim.isHandle(robot_handle):
                # Delayed: removing it right away destroys the robot's script
                # interpreter while the scripts are being cleaned up, which
                # crashed CoppeliaSim on stop (free(): invalid pointer).
                sim.removeModel(robot_handle, True)
        except Exception as error:
            print(f"[Base] Failed to remove {id}: {error}")

    self.robots.clear()
    self.model_properties.clear()


# * ============================================================
# * ROBOT INVENTORY
# * ============================================================

def load_fleet(prefix, count, model_filename, point_path, id_signal, scale):
    """Load `count` robots of one kind, stored at their deployment point."""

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

    model_path = os.path.join(
        model_dir,
        model_filename
    )

    deployment_point = sim.getObject(point_path, {"noError": True})

    if not os.path.isfile(model_path):
        print(f"[Base] WARNING: no {prefix} loaded, model not found: {model_path}")
        return

    if deployment_point == -1:
        print(
            f"[Base] WARNING: no {prefix} loaded, the base has no "
            f"{point_path.removeprefix('../')} dummy."
        )
        return

    # ------------------------------------------------------
    # DETERMINE INITIAL ID COUNTER
    # ------------------------------------------------------

    counter = sim.getInt32Signal(id_signal)

    if counter is None:
        counter = 0

    # ------------------------------------------------------
    # LOAD MODELS
    # ------------------------------------------------------

    for i in range(count):

        id = f"{prefix}_{counter + i + 1}"

        print(f"[Base] Loading {id}...")

        # Load model
        robot_handle = sim.loadModel(
            model_path
        )

        # Before the robot's script starts, which measures the model.
        if scale != 1.0:
            sim.scaleObjects([robot_handle], scale, False)

        # Assign model alias
        sim.setObjectAlias(
            robot_handle,
            id
        )

        self.deployment_points[id] = deployment_point
        move_to_deployment_point(robot_handle, id)

        # --------------------------------------------------
        # SAVE ORIGINAL MODEL PROPERTIES
        # --------------------------------------------------

        self.model_properties[id] = (
            sim.getModelProperty(robot_handle)
        )

        # --------------------------------------------------
        # DEACTIVATE
        # --------------------------------------------------

        deactivate_robot(robot_handle)

        # --------------------------------------------------
        # REGISTER MODEL HANDLE
        # --------------------------------------------------

        self.robots[id] = robot_handle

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
    sim.setInt32Signal(id_signal, counter + count)

    print(
        f"[Base] Successfully loaded {count} {prefix}s."
    )


# * ============================================================
# * DEPLOYMENT
# * ============================================================

def on_deploy(message: RobotDeploymentMessage):

    id = message.id

    try:

        # --------------------------------------------------
        # VALIDATION
        # --------------------------------------------------

        robot_handle = self.robots.get(id)

        if robot_handle is None:
            raise ValueError(
                f"Unknown robot: {id}"
            )

        if id in self.deployed:
            raise ValueError(
                f"{id} is already deployed."
            )

        # --------------------------------------------------
        # MOVE TO THE DEPLOYMENT POINT
        # --------------------------------------------------

        pose = move_to_deployment_point(robot_handle, id)

        # --------------------------------------------------
        # SYNCHRONIZE INTERNAL POSE
        # --------------------------------------------------

        # Also makes the deployment point the robot's home.
        self.pose_publishers[id].publish(pose)

        # --------------------------------------------------
        # ACTIVATE
        # --------------------------------------------------

        activate_robot(
            robot_handle,
            id
        )
        self.deployed.add(id)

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
# * STORAGE
# * ============================================================

def on_store(message: RobotStorageMessage):

    id = message.id

    try:

        # --------------------------------------------------
        # VALIDATION
        # --------------------------------------------------

        robot_handle = self.robots.get(id)

        if robot_handle is None:
            raise ValueError(
                f"Unknown robot: {id}"
            )

        if id not in self.deployed:
            raise ValueError(
                f"{id} is already stored."
            )

        # --------------------------------------------------
        # DEACTIVATE
        # --------------------------------------------------

        self.deactivation_publishers[id].publish(
            RobotDeactivationMessage(id=id)
        )

        deactivate_robot(robot_handle)
        self.deployed.discard(id)

        # --------------------------------------------------
        # BACK TO THE DEPLOYMENT POINT
        # --------------------------------------------------

        # A stored robot is always at home, even if it was stored in the
        # middle of a task. Only the model is moved here: the robot resets
        # its own pose to its home when it is deactivated, so no second
        # message can reach it while it is still moving.
        move_to_deployment_point(robot_handle, id)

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

def activate_robot(
    robot_handle: int,
    id: str
):

    sim.setModelProperty(
        robot_handle,
        self.model_properties[id]
    )

    set_detectable(sim, robot_handle, True)


def deactivate_robot(robot_handle: int):

    set_model_present(sim, robot_handle, False)

# * ============================================================
# * HELPER FUNCTIONS
# * ============================================================


def move_to_deployment_point(robot_handle: int, id: str) -> Pose:
    """Put a robot model at its deployment point and return that pose."""

    deployment_point = self.deployment_points[id]

    position = sim.getObjectPosition(
        deployment_point,
        -1
    )

    orientation = sim.getObjectOrientation(
        deployment_point,
        -1
    )

    sim.setObjectPosition(
        robot_handle,
        -1,
        position
    )

    sim.setObjectOrientation(
        robot_handle,
        -1,
        orientation
    )

    return Pose.from_coordinates(
        x=position[0],
        y=position[1],
        z=position[2],
        yaw=orientation[2]
    )
