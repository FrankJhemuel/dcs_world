from enum import Enum, auto

class TaskStatus(Enum):
    IDLE = auto()
    ASSIGNED = auto()
    EXPLORING = auto()
    MONITORING = auto()
    INVESTIGATING = auto()
    PAUSED = auto()
    COMPLETED = auto()
    FAILED = auto()