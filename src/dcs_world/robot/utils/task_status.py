from enum import Enum, auto

class TaskStatus(Enum):
    IDLE = auto()
    ASSIGNED = auto()
    EXPLORING = auto()
    COMPLETED = auto()
    FAILED = auto()