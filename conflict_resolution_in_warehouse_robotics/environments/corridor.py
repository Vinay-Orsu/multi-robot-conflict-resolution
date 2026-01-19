from shapely.geometry import Polygon
import numpy as np

# Local imports
from conflict_resolution_in_warehouse_robotics.environments.env import Environment

class Corridor(Environment):
    """
    Environment for one-way corridor segments (no intersections).
    Spawns a Corridor PROTO with configurable lane width, lane count, and road length.
    """

    def __init__(self, supervisor, lane_width: float, lane_count: int, road_length: float):
        super().__init__(supervisor)
        self.lane_width = lane_width
        self.lane_count = lane_count
        self.road_length = road_length

    def initialize(self) -> None:
        """
        Initialize the one-way corridor environment.
        This method inserts the Corridor PROTO into the Webots world.
        """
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
        self.supervisor.children_field.importMFNodeFromString(-1, corridor_string)

    def get_spawn_area(self) -> Polygon:
        """
        Get available spawn area for robots in the corridor environment.

        Returns:
            Polygon: A polygon representing the available spawn area.
        """
        half_width = (self.lane_width * self.lane_count) / 2
        spawn_area = Polygon([
            (-self.road_length / 2, -half_width),
            (-self.road_length / 2, half_width),
            (self.road_length / 2, half_width),
            (self.road_length / 2, -half_width)
        ])
        return spawn_area


    def get_goal_points(self, shift) -> list:
        pass

    def get_grid(self, resolution=0.1) -> np.ndarray:
        pass
