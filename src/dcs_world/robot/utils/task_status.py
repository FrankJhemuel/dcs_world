from enum import Enum, auto

class TaskStatus(Enum):
    IDLE = auto()
    ASSIGNED = auto()
    EXECUTING = auto()
    PAUSED = auto()
    COMPLETED = auto()
    FAILED = auto()