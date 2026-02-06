# conflict_resolution_in_warehouse_robotics/utils/types.py
from enum import IntEnum
from dataclasses import dataclass, field
from typing import List, Optional

class STATE(IntEnum):
    IDLE = 0
    MOVE = 1
    CONFLICT = 2
    STOP = 3
    WAIT = 4
    ERROR = 5

class SimObject:
    def __init__(self, model, node):
        self.model = model
        self.node = node

@dataclass
class NeighborState:
    name: str
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    stamp_sec: float



@dataclass
class ConflictEpisode:
    start_sec: float
    end_sec: Optional[float] = None

    def duration_sec(self) -> Optional[float]:
        if self.end_sec is None:
            return None
        return max(0.0, self.end_sec - self.start_sec)


@dataclass
class RobotRunStats:
    robot_id: int
    namespace: str

    # Absolute times (internal)
    run_start_sec: Optional[float] = None
    goal_time_sec: Optional[float] = None
    success: Optional[bool] = None

    # Conflict timing
    conflict_active: bool = False
    conflict_episodes: List[ConflictEpisode] = field(default_factory=list)

    # Computed metrics (durations)
    time_to_goal_sec: Optional[float] = None
    total_conflict_time_sec: float = 0.0
    time_to_goal_after_first_conflict_global_sec: Optional[float] = None

