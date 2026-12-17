from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Literal
import time

from dcs_world.geometry.pose import Pose
from dcs_world.geometry.position import Position
from dcs_world.geometry.twist import Twist
from dcs_world.robot.utils.deployment_state import DeploymentState
from dcs_world.robot.utils.robot_status import RobotStatus
from dcs_world.robot.utils.task_status import TaskStatus


# * ============================================================
# * BASIC MESSAGES
# * ============================================================

@dataclass
class TwistStamped:
    """Represent a velocity command with a timestamp."""

    timestamp: float
    twist: Twist

# * ============================================================
# * TASK MESSAGES
# * ============================================================


@dataclass
class ExplorationTaskMessage:
    task_id: str
    targets: list[Pose]


class ExplorationResponseStatus(Enum):
    ACCEPTED = auto()
    REJECTED = auto()
    COMPLETED = auto()
    FAILED = auto()


@dataclass
class ExplorationResponseMessage:
    task_id: str
    id: str
    status: ExplorationResponseStatus
    reason: str = ""


@dataclass
class MonitoringTaskMessage:
    task_id: str
    target: Pose

class MonitoringResponseStatus(Enum):
    ACCEPTED = auto()
    REJECTED = auto()
    COMPLETED = auto()
    FAILED = auto()
    
@dataclass
class MonitoringResponseMessage:
    task_id: str
    id: str
    status: MonitoringResponseStatus
    reason: str = ""


@dataclass
class MonitoringReleaseMessage:
    """Release a drone from its monitoring task (on <drone>.monitor.release).

    The drone answers COMPLETED on <drone>.monitor.response, leaves its
    station and flies home, where Mission Control stores it. Ignored unless
    the drone is monitoring for task_id.
    """

    task_id: str
    id: str


# * ============================================================
# * FORMATION SWEEP MESSAGES
# * ============================================================

@dataclass
class FormationSweepTaskMessage:
    """Ask a drone to sweep an area in formation with the other members.

    Mission Control sends the same message (same task_id and members) to
    every member. Each drone works out its own rows from the area and its
    rank among the members (see dcs_world.robot.formation). Answered with an
    ExplorationResponseMessage on <drone>.explore.response.
    """

    task_id: str
    members: list[str]
    area: list[float]   # x_min, x_max, y_min, y_max
    altitude: float


class FormationMemberState(Enum):
    ACTIVE = auto()
    DONE = auto()    # no rows left for this member, flying home
    LEFT = auto()    # dropped out (low battery, stored, excluded)


@dataclass
class FormationStateMessage:
    """State a formation member shares with its peers (formation.state.<id>).

    waypoint is the index of the last waypoint reached in the current row
    (-1 before the first). progress is the distance along the row in metres.
    active lists the members the sender still counts as active, so a member
    dropped by one drone is dropped by all.
    """

    task_id: str
    id: str
    strip: int
    waypoint: int
    progress: float
    state: FormationMemberState
    active: list[str]

# * ============================================================
# * INVESTIGATION MESSAGES (GROUND ROBOTS)
# * ============================================================

@dataclass
class InvestigationTaskMessage:
    """Ask a ground robot to clear a building (<robot>.investigate.request).

    obstacles lists the map IDs of all obstacles known to Mission Control.
    """

    task_id: str
    building_id: str
    obstacles: list[str]


class InvestigationResponseStatus(Enum):
    ACCEPTED = auto()
    REJECTED = auto()
    COMPLETED = auto()
    FAILED = auto()


@dataclass
class InvestigationResponseMessage:
    """Answer to an investigation task (<robot>.investigate.response).

    unreachable is set when the robot found no free side of the building it
    can drive to, so sending another robot now would not help.
    """

    task_id: str
    id: str
    status: InvestigationResponseStatus
    reason: str = ""
    unreachable: bool = False


@dataclass
class InvestigationProgressMessage:
    """Clearing work a robot has done (<robot>.investigate.progress).

    work is the total time (s, simulation time) spent inside for this task,
    so a lost message is made up for by the next one.
    """

    task_id: str
    id: str
    work: float


@dataclass
class InvestigationFinishMessage:
    """The building is cleared or the robot is no longer needed there.

    Sent on <robot>.investigate.finish, and repeated until the robot answers
    COMPLETED. With next_task the robot drives straight to that building,
    otherwise it drives home. cleared is False when the investigation was
    ended early.
    """

    task_id: str
    id: str
    cleared: bool = True
    next_task: InvestigationTaskMessage | None = None


@dataclass
class KnownObstaclesMessage:
    """All obstacle IDs known to Mission Control (ground.obstacles)."""

    obstacles: list[str]


@dataclass
class ClearedBuildingsMessage:
    """All buildings cleared so far, for the map script (map.cleared)."""

    buildings: list[str]


@dataclass
class GroundRobotStateMessage:
    """What a ground robot shares with the others (ground.state.<robot>).

    Streets and intersections fit one robot. held lists the ones it
    occupies, want the ones it is asking for (see RoadNavigator), route the
    ones it still has to pass. site is the side of a building it is heading
    for or at, "" if none.

    In a jam one robot goes first (see RoadTraffic): urgent is above 0 for a
    robot that claims this, and the highest counts. clearing is set while a
    robot makes room for it. push is the way, from its own intersection to a
    free one, that a robot needs to make room; robots on it move up.
    """

    id: str
    held: list[str]
    want: list[str]
    route: list[str]
    site: str = ""
    at_site: bool = False
    urgent: int = 0
    clearing: bool = False
    push: list[str] = field(default_factory=list)

# * ============================================================
# * ROBOT MANAGEMENT MESSAGES
# * ============================================================


@dataclass
class RobotActivationMessage:
    id: str


@dataclass
class RobotDeactivationMessage:
    id: str


@dataclass
class RobotDeploymentMessage:
    id: str


@dataclass
class RobotStorageMessage:
    id: str


class RobotManagementStatus(Enum):
    SUCCEEDED = auto()
    FAILED = auto()


@dataclass
class RobotManagementResponseMessage:
    id: str
    status: RobotManagementStatus
    reason: str = ""


@dataclass
class RobotReturnCompletedMessage:
    id: str


@dataclass
class RobotStatusMessage:
    """Represent the status of a robot."""

    timestamp: float
    id: str
    robot_type: Literal["Drone", "GroundRobot"]
    pose: Pose
    velocity: Twist
    soc: float
    status: RobotStatus
    deployment_state: DeploymentState
    task_status: TaskStatus
    # Where the drone returns to. Mission Control uses it to estimate the
    # battery a mission needs. Optional so older messages still deserialize.
    base_location: Pose | None = None

    @staticmethod
    def from_robot(robot: "Robot") -> "RobotStatusMessage":  # type: ignore
        """Create a RobotStatusMessage from a robot instance."""

        return RobotStatusMessage(
            timestamp=time.time(),
            id=robot.id,
            robot_type=robot.ROBOT_TYPE,
            pose=robot.pose,
            velocity=robot.velocity,
            soc=robot.soc,
            status=robot.status,
            deployment_state=robot.deployment_state,
            task_status=robot.task_status,
            base_location=robot.base_location,
        )


# * ============================================================
# * OBSERVATION MESSAGES
# * ============================================================

@dataclass
class CivilianMessage:
    """Represent observations collected by a robot regarding civilians."""

    timestamp: float
    id: str
    building_position: Position
    n_civilians: int


@dataclass
class ObstacleMessage:
    """An obstacle seen by a robot, with its measured position.

    variance (m², per axis) says how precise the measurement is.
    """

    timestamp: float
    id: str
    obstacle_id: str
    position: Position | None = None
    variance: float | None = None


@dataclass
class POIMessage:
    """Represent observations collected by a drone regarding points of interest."""

    timestamp: float
    id: str
    building_id: str
