# conflict_resolution_in_warehouse_robotics/utils/types.py
from enum import IntEnum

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
