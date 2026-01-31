# conflict_resolution_in_warehouse_robotics/utils/types.py
from enum import IntEnum
from dataclasses import dataclass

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
