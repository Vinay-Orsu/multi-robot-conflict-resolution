from abc import ABC, abstractmethod
from controller import Supervisor

class Environment(ABC):
    """
    Abstract base class for environments.
    All environments should inherit from this class and implement the required methods.
    """
    def __init__(self):
        pass

    def initialize(self, supervisor: Supervisor) -> None:
        """
        Initialize the environment. Spawns the environment in the simulation.

        Args:
            supervisor: The supervisor node to add the environment to.
        """
        environment_string = self.get_environment_string()
        supervisor.children_field.importMFNodeFromString(-1, environment_string)

    @abstractmethod
    def get_environment_string(self) -> str:
        """
        Get the object string representation for the environment.

        Returns:
            str: A string representation of the environment for the simulation.
        """
        raise NotImplementedError("Subclasses should implement this method.")
    
class Corridor(Environment):
    """
    Environment for one-way corridor.
    This environment is designed to simulate one-way corridor scenarios with multiple robots.

    Attributes:
        lane_width (float): Width of each lane in the corridor.
        lane_count (int): Number of lanes in the corridor.
        road_length (float): Length of the corridor.
    """

    def __init__(self, lane_width: float, lane_count: int, road_length: float):
        super().__init__()
        self.lane_width = lane_width
        self.lane_count = lane_count
        self.road_length = road_length

    def get_environment_string(self) -> str:
        corridor_string = (
            'DEF env Corridor { '
            'name "Corridor" '
            'translation 0 0 0 '
            'rotation 0 0 1 0 '
            'laneWidth ' + str(self.lane_width) + ' '
            'laneCount ' + str(self.lane_count) + ' '
            'roadLength ' + str(self.road_length) + ' '
            '}'
        )
        return corridor_string


class TJunction(Environment):
    """
    Environment for T-junction scenarios.
    This environment is designed to simulate T-junction scenarios with multiple robots.
    
    Attributes:
        lane_width (float): Width of each lane in the T-junction.
        lane_count (int): Number of lanes in the T-junction.
        branch_length (float): Length of each branch in the T-junction.
    """
    def __init__(self, lane_width: float, lane_count: float, branch_length: float):
        self.lane_width = lane_width
        self.lane_count = lane_count
        self.branch_length = branch_length

    def get_environment_string(self) -> str:
        t_junction_string = (
            'DEF env TJunction { '
            'name "TJunction" '
            'translation 0 0 0 '
            'rotation 0 0 1 0 '
            'laneWidth ' + str(self.lane_width) + ' '
            'laneCount ' + str(self.lane_count) + ' '
            'branchLength ' + str(self.branch_length) + ' '
            '}'
        )
        return t_junction_string

class Crossing(Environment):
    """
    Environment for crossing scenarios.
    This environment is designed to simulate crossing scenarios with multiple robots.
    
    Attributes:
        road_width (float): Width of the roads in the crossing.
        road_length (float): Length of the roads in the crossing.
    """
    def __init__(self, road_width: float, road_length: float):
        super().__init__()
        self.road_width = road_width
        self.road_length = road_length

    def get_environment_string(self) -> str:
        crossroad_string = 'DEF env Crossing { ' + \
                                'name "Crossing" ' + \
                                'translation 0 0 0 ' + \
                                'rotation 0 0 1 0 ' + \
                                'roadWidth ' + str(self.road_width) + ' ' + \
                                'roadLength ' + str(self.road_length) + ' ' + \
                                'centerSize ' + str(self.road_width) + ' ' + \
                                'wallHeight 0.5 ' + \
                                'wallThickness 0.05 ' + \
                                'wallEnabled TRUE ' + \
                            '}'
        return crossroad_string
    
class Warehouse(Environment):
    """
    Environment for warehouse scenarios.
    This environment is designed to simulate warehouse scenarios with multiple robots.
    """
    def __init__(self, supervisor):
        super().__init__(supervisor)

    def get_environment_string(self) -> str:
        warehouse_string = (
            'DEF env Warehouse { '
            'translation 0 0 0 '
            'rotation 0 0 1 0 '
            '}'
        )
        return warehouse_string