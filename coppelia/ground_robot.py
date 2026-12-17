"""Script of the ground robot model (coppelia/model/ground_robot.ttm).

Attach it with a stub (#python / include ../ground_robot.py), at a place where
../front_left_wheel finds the wheel joint. All logic is in
dcs_world.robot.ground_robot; this script reads the pose and the front sensor,
turns the robot's velocity into wheel speeds, and takes the model out of the
world while the robot is inside a building.

The model needs: the four wheel joints front_left_wheel, front_right_wheel,
back_right_wheel and back_left_wheel (velocity mode, pointing either way along
the axle), and a proximity sensor prox_front looking ahead. It must stand upright.
"""

import math
import re

from dcs_world.communication import Subscriber, Publisher
from dcs_world.communication.messages import (
    GroundRobotStateMessage,
    InvestigationFinishMessage,
    InvestigationTaskMessage,
    KnownObstaclesMessage,
    ObstacleMessage,
    RobotActivationMessage,
    RobotDeactivationMessage,
    RobotReturnCompletedMessage,
    RobotStatusMessage,
)
from dcs_world.config.config_loader import ConfigLoader
from dcs_world.coppelia.utils import get_next_ground_robot_id, set_model_present
from dcs_world.geometry import Pose, Position, Vector3
from dcs_world.robot.ground_robot import GroundRobot
from dcs_world.robot.navigation.diff_drive import wheel_speeds
from dcs_world.robot.navigation.road_navigator import FrontHit
from dcs_world.robot.obstacle_sensor import ObstacleSensingConfig, ObstacleSensor

# * ============================================================
# * CONFIGURATION
# * ============================================================

DETECTION_PERIOD = 0.1       # s (10 Hz)
STATUS_PERIOD_ACTIVE = 0.2   # s (5 Hz)
STATUS_PERIOD_STORED = 1.0   # s (1 Hz)

# Claims and route, for the other ground robots. Must be well below
# RoadTraffic.SETTLE.
STATE_PERIOD_ACTIVE = 0.2
STATE_PERIOD_STORED = 1.0

# Free space around an intersection's centre (m). A robot that reaches
# further than this from its turning centre hits obstacles.
MAX_TURN_RADIUS = 0.45

# Wheel speed changes below this (rad/s) are not sent to CoppeliaSim.
WHEEL_SPEED_STEP = 0.01

# In the order left, left, right, right.
WHEELS = (
    "front_left_wheel", "back_left_wheel",
    "front_right_wheel", "back_right_wheel",
)

STATE_TOPIC_PREFIX = "ground.state."
KNOWN_OBSTACLES_TOPIC = "ground.obstacles"

# What the front sensor can hit, by the alias of the object or of one of its
# parents (a robot's shapes are children of its model).
HIT_KINDS = (
    ("obstacle_", "obstacle"),
    ("building_", "building"),
    ("ground_robot_", "robot"),
    ("GeneratedMap_Ground", None),
    ("GeneratedMap_Road", None),
)

# * ============================================================
# * CALLBACKS
# * ============================================================


def on_reset_pose(msg: Pose):
    """The base put the robot at the deployment point: its home."""

    self.robot.reset_pose(msg)
    self.robot.base_location = msg.copy()


def on_activate(msg: RobotActivationMessage):
    self.active = True
    self.model_hidden = False
    self.front = None
    self.robot.activate()

    print(f"[GroundRobot] {self.robot.id} activated.")

    publish_status()
    publish_state()


def on_deactivate(msg: RobotDeactivationMessage):
    self.active = False

    set_wheels(0.0, 0.0)

    # Aborts and reports any task.
    self.robot.stop_for_storage()
    publish_events()
    self.robot.reset_pose(self.robot.base_location)

    # The base has already stored the model. Done again in case the robot was
    # just coming out of a building.
    set_model_present(sim, self.robot_handle, False)
    self.model_hidden = False

    print(f"[GroundRobot] {self.robot.id} deactivated.")

    publish_status()
    publish_state()


def on_investigation_request(msg: InvestigationTaskMessage):
    response = self.robot.assign_investigation(msg)
    self.response_pub.publish(response)

    print(
        f"[GroundRobot] {self.robot.id}: {msg.building_id} "
        f"{response.status.name} {response.reason}"
    )


def on_investigation_finish(msg: InvestigationFinishMessage):
    self.robot.finish_investigation(msg)


def on_known_obstacles(msg: KnownObstaclesMessage):
    self.robot.add_known_obstacles(msg.obstacles)


def on_peer_state(msg: GroundRobotStateMessage):
    self.robot.on_peer_state(msg)


# * ============================================================
# * COMMUNICATION
# * ============================================================


def initialize_pubsub():
    id = self.robot.id

    self.subscribers = [
        Subscriber(topic=topic, message_type=message_type, callback=callback)
        for topic, message_type, callback in (
            (f"{id}.reset_pose", Pose, on_reset_pose),
            (f"{id}.activate", RobotActivationMessage, on_activate),
            (f"{id}.deactivate", RobotDeactivationMessage, on_deactivate),
            (f"{id}.investigate.request", InvestigationTaskMessage,
             on_investigation_request),
            (f"{id}.investigate.finish", InvestigationFinishMessage,
             on_investigation_finish),
            (KNOWN_OBSTACLES_TOPIC, KnownObstaclesMessage, on_known_obstacles),
            (f"{STATE_TOPIC_PREFIX}*", GroundRobotStateMessage, on_peer_state),
        )
    ]

    # No handshakes: they would block the simulation.
    self.status_pub = Publisher(topic=f"{id}.status")
    self.response_pub = Publisher(topic=f"{id}.investigate.response")
    self.progress_pub = Publisher(topic=f"{id}.investigate.progress")
    self.civilians_pub = Publisher(topic=f"{id}.civilians")
    self.obstacle_pub = Publisher(topic=f"{id}.obstacle")
    self.return_pub = Publisher(topic=f"{id}.return.completed")
    self.state_pub = Publisher(topic=f"{STATE_TOPIC_PREFIX}{id}")

    self.publishers = [
        self.status_pub, self.response_pub, self.progress_pub,
        self.civilians_pub, self.obstacle_pub, self.return_pub,
        self.state_pub,
    ]


def publish_status():
    self.status_pub.publish(RobotStatusMessage.from_robot(self.robot))
    self.last_status_time = sim.getSimulationTime()


def publish_state():
    """Tell the other robots which roads this one holds and needs."""

    self.last_state = self.robot.traffic_state()
    self.state_pub.publish(self.last_state)
    self.last_state_time = sim.getSimulationTime()


def publish_periodic(status_period, state_period):
    now = sim.getSimulationTime()

    if now - self.last_status_time >= status_period:
        publish_status()

    if (
        now - self.last_state_time >= state_period
        or self.robot.traffic_state() != self.last_state
    ):
        publish_state()


def publish_events():
    """Publish everything the robot has to report."""

    robot = self.robot

    while (progress := robot.consume_progress()) is not None:
        self.progress_pub.publish(progress)

    while (civilians := robot.consume_civilians()) is not None:
        civilians.timestamp = sim.getSimulationTime()
        self.civilians_pub.publish(civilians)

    while (response := robot.consume_investigation_response()) is not None:
        self.response_pub.publish(response)
        print(
            f"[GroundRobot] {robot.id}: {response.status.name} {response.reason}"
        )

    if robot.return_completed:
        self.return_pub.publish(RobotReturnCompletedMessage(id=robot.id))
        robot.return_completed = False


def publish_obstacle(front):
    """Report the obstacle ahead, once per sighting, with its measured
    position. Known ones too: every report improves Mission Control's
    estimate."""

    if front is None or front.kind != "obstacle":
        return

    obstacle = self.robot.navigator.roads.map.get_obstacle_by_id(front.name)
    now = sim.getSimulationTime()

    if obstacle is None or not self.obstacle_sensor.sighted(obstacle.id, now):
        return

    position, variance = self.obstacle_sensor.measure(obstacle.position)

    self.obstacle_pub.publish(ObstacleMessage(
        timestamp=now,
        id=self.robot.id,
        obstacle_id=obstacle.id,
        position=position,
        variance=variance,
    ))


# * ============================================================
# * MODEL
# * ============================================================


def measure_model():
    """Work out how the robot drives from its wheels.

    Everything is relative to the model's frame, so it does not matter where
    the model's origin is or which of its horizontal axes points forward.
    """

    positions = [
        sim.getObjectPosition(wheel, self.robot_handle) for wheel in self.wheels
    ]
    front_left, back_left, front_right, back_right = positions

    def middle(*points):
        return [sum(values) / len(points) for values in zip(*points)]

    def difference(a, b):
        return [x - y for x, y in zip(a, b)]

    forward = difference(
        middle(front_left, front_right), middle(back_left, back_right)
    )
    left = difference(
        middle(front_left, back_left), middle(front_right, back_right)
    )

    self.centre = middle(*positions)   # it turns around this point
    self.forward = [value / math.hypot(*forward) for value in forward]
    self.track = math.hypot(*left)

    if self.track < 1e-3:
        raise ValueError("The left and right wheels are at the same place.")

    # Upright is when the plane of the wheels is level.
    (a, b, c), (d, e, f) = self.forward, [value / self.track for value in left]
    self.up = [b * f - c * e, c * d - a * f, a * e - b * d]

    measure_wheel_signs()

    # The wheel's shape under the joint: its largest side is the diameter.
    diameter = max(
        (
            max(sim.getShapeBB(shape)[0])
            for wheel in self.wheels
            for shape in sim.getObjectsInTree(wheel, sim.object_shape_type, 0)
        ),
        default=0.0,
    )

    if diameter <= 0.0:
        raise ValueError("No wheel shape found under the wheel joints.")

    self.wheel_radius = diameter / 2

    measure_size()


def measure_wheel_signs():
    """Find which way each wheel joint turns to drive forward.

    A joint turns around its z axis. Wheels on opposite sides are often
    mirrored, so the same speed would turn them in opposite directions.
    """

    f, u = self.forward, self.up
    left = [
        u[1] * f[2] - u[2] * f[1],
        u[2] * f[0] - u[0] * f[2],
        u[0] * f[1] - u[1] * f[0],
    ]
    signs = []

    for name, wheel in zip(WHEELS, self.wheels):
        m = sim.getObjectMatrix(wheel, self.robot_handle)

        # Turning around an axis that points left rolls the wheel forward.
        along = m[2] * left[0] + m[6] * left[1] + m[10] * left[2]

        if abs(along) < 0.5:
            raise ValueError(f"The joint {name} does not point sideways.")

        signs.append(1.0 if along > 0 else -1.0)

    self.wheel_signs = signs


def measure_size():
    """Print the size of the body and warn if it can't turn in a street.

    Only shapes count. CoppeliaSim's model bounding box is not used: it can
    include more than the body, such as sensors and dummies.
    """

    c, f = self.centre, self.forward
    lengths, widths = [], []
    radius, farthest = 0.0, ""

    for shape in sim.getObjectsInTree(
        self.robot_handle, sim.object_shape_type, 0
    ):
        size, pose = sim.getShapeBB(shape)
        to_shape = sim.poseToMatrix(pose)
        to_model = sim.getObjectMatrix(shape, self.robot_handle)

        for k in range(8):
            corner = [
                size[axis] / 2 * (1 if k >> axis & 1 else -1)
                for axis in range(3)
            ]
            point = sim.multiplyVector(
                to_model, sim.multiplyVector(to_shape, corner)
            )
            offset = [point[axis] - c[axis] for axis in range(3)]
            along = sum(offset[axis] * f[axis] for axis in range(3))
            height = sum(offset[axis] * self.up[axis] for axis in range(3))
            side = math.sqrt(max(
                0.0, sum(v * v for v in offset) - along ** 2 - height ** 2
            ))

            lengths.append(along)
            widths.append(side)

            if math.hypot(along, side) > radius:
                radius = math.hypot(along, side)
                farthest = sim.getObjectAlias(shape)

    print(
        f"[GroundRobot] track {self.track:.3f} m, wheel radius "
        f"{self.wheel_radius:.3f} m, body {max(lengths) - min(lengths):.3f} x "
        f"{2 * max(widths):.3f} m ({max(lengths):.3f} m ahead and "
        f"{-min(lengths):.3f} m behind the wheels' centre), turning radius "
        f"{radius:.2f} m (farthest part: {farthest})"
    )

    if radius > MAX_TURN_RADIUS:
        print(
            f"[GroundRobot] WARNING: the robot needs {radius:.2f} m to turn, "
            f"but only {MAX_TURN_RADIUS} m is free at intersections. Scale "
            f"it down to {0.4 / radius:.0%} or less."
        )


def read_pose() -> Pose:
    """Pose of the robot's turning centre. orientation.x is its tilt."""

    m = sim.getObjectMatrix(self.robot_handle, -1)

    position = [
        sum(m[4 * row + k] * self.centre[k] for k in range(3)) + m[4 * row + 3]
        for row in range(3)
    ]
    ahead = [
        sum(m[4 * row + k] * self.forward[k] for k in range(3))
        for row in range(3)
    ]

    upright = sum(m[8 + k] * self.up[k] for k in range(3))

    return Pose(
        position=Vector3(*position),
        orientation=Vector3(
            math.acos(max(-1.0, min(1.0, upright))),
            0.0,
            math.atan2(ahead[1], ahead[0]),
        ),
    )


def set_wheels(left, right):
    """Set the wheel speeds (rad/s, positive = forward), only when they change."""

    if (
        (left, right) != (0.0, 0.0)
        and abs(left - self.wheel_command[0]) < WHEEL_SPEED_STEP
        and abs(right - self.wheel_command[1]) < WHEEL_SPEED_STEP
    ) or (left, right) == self.wheel_command:
        return

    self.wheel_command = (left, right)

    for wheel, sign, speed in zip(
        self.wheels, self.wheel_signs, (left, left, right, right)
    ):
        sim.setJointTargetVelocity(wheel, sign * speed)


# * ============================================================
# * SENSOR
# * ============================================================


def identify(handle):
    """Kind and map ID of what was hit: (None, "") if it is to be ignored."""

    while handle != -1:
        alias = sim.getObjectAlias(handle)

        for prefix, kind in HIT_KINDS:
            if alias.startswith(prefix):
                return kind, alias

        handle = sim.getObjectParent(handle)

    return "other", ""


def read_front():
    """What the front sensor sees, as a FrontHit or None."""

    if self.prox_front == -1:
        return None

    if self.prox_explicit:
        reading = sim.handleProximitySensor(self.prox_front)
    else:
        reading = sim.readProximitySensor(self.prox_front)

    result, distance, point, handle, _ = reading

    if result <= 0 or handle in self.own_handles:
        return None

    kind, name = identify(handle)

    if kind is None:
        return None

    world = sim.multiplyVector(
        sim.getObjectMatrix(self.prox_front, -1), point
    )

    return FrontHit(kind, distance, name, Position(world[0], world[1]))


# * ============================================================
# * SIMULATION CALLBACKS
# * ============================================================


def sysCall_init():

    global sim
    sim = require("sim")

    self.subscribers = []
    self.publishers = []

    self.robot_handle = sim.getObject("..")
    self.wheels = [sim.getObject(f"../{name}") for name in WHEELS]
    self.prox_front = sim.getObject("../prox_front", {"noError": True})

    if self.prox_front == -1:
        print(
            "[GroundRobot] WARNING: the model has no prox_front sensor. The "
            "robot only avoids obstacles that are already known."
        )

    self.prox_explicit = (
        self.prox_front != -1
        and bool(sim.getExplicitHandling(self.prox_front) & 1)
    )
    self.own_handles = set(
        sim.getObjectsInTree(self.robot_handle, sim.handle_all, 0)
    )

    # Wheels may still turn from the settings saved in the model.
    self.wheel_command = (None, None)
    self.wheel_signs = [1.0] * len(WHEELS)   # measured below
    set_wheels(0.0, 0.0)

    measure_model()

    # The alias is set by the base (ground_robot_<n>).
    alias = sim.getObjectAlias(self.robot_handle)

    if not re.fullmatch(r"ground_robot_\d+", alias):
        alias = get_next_ground_robot_id(sim)

    pose = read_pose()
    self.robot = GroundRobot(id=alias, init_pose=pose, base_location=pose)

    self.dt = sim.getSimulationTimeStep()
    self.active = False         # stored until the base deploys it
    self.model_hidden = False   # hidden by this script (inside a building)
    self.front = None
    self.detection_timer = 0.0

    sensing = ConfigLoader.load(
        "obstacle_sensing_config.yaml", ObstacleSensingConfig
    )
    self.obstacle_sensor = ObstacleSensor(
        sensing.ground_robot_position_std, sensing.sighting_gap
    )

    initialize_pubsub()
    publish_status()
    publish_state()


def sysCall_actuation():

    for subscriber in self.subscribers:
        subscriber.receive()

    if not self.active:
        self.robot.run_stored(self.dt)
        publish_periodic(STATUS_PERIOD_STORED, STATE_PERIOD_STORED)
        return

    self.robot.run(self.dt, read_pose(), self.front)

    # Into a building, or out of it at the same place.
    if self.robot.hidden != self.model_hidden:
        self.model_hidden = self.robot.hidden
        self.front = None
        set_wheels(0.0, 0.0)
        set_model_present(sim, self.robot_handle, not self.model_hidden)

    set_wheels(*wheel_speeds(
        self.robot.velocity, self.track, self.wheel_radius,
        self.robot.config.turn_gain,
    ))

    publish_events()
    publish_periodic(STATUS_PERIOD_ACTIVE, STATE_PERIOD_ACTIVE)


def sysCall_sensing():

    if not self.active or self.model_hidden:
        return

    self.detection_timer += self.dt

    if self.detection_timer >= DETECTION_PERIOD:
        self.detection_timer = 0.0
        self.front = read_front()
        publish_obstacle(self.front)


def sysCall_cleanup():

    for endpoint in self.subscribers + self.publishers:
        try:
            endpoint.close()
        except Exception as error:
            print(f"[GroundRobot] Failed to close endpoint: {error}")

    self.subscribers.clear()
    self.publishers.clear()
