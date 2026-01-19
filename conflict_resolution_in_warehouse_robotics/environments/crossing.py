import numpy as np
from shapely.geometry import Polygon

# Local imports
from conflict_resolution_in_warehouse_robotics.environments.env import Environment


class Crossing(Environment):
    """
    Environment for crossing scenarios.
    This environment is designed to simulate crossing scenarios with multiple robots.
    """

    def __init__(self, supervisor, road_width: float, road_length: float):
        super().__init__(supervisor)
        self.road_width = road_width
        self.road_length = road_length

    def initialize(self) -> None:
        """
        Initialize the crossing environment.
        This method sets up the environment for crossing scenarios.
        """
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
        self.supervisor.children_field.importMFNodeFromString(-1, crossroad_string)
    
    def get_spawn_area(self) -> Polygon:
        """
        Get available spawn area for robots in the crossing environment.

        Returns:
            Polygon: A polygon representing the available spawn area.
        """
        half_width = self.road_width / 2
        total_extent = 2 * self.road_length + self.road_width
        spawn_area = Polygon([
            (-total_extent / 2, -half_width),
            (-half_width, -half_width),
            (-half_width, -total_extent / 2),
            (half_width, -total_extent / 2),
            (half_width, -half_width),
            (total_extent / 2, -half_width),
            (total_extent / 2, half_width),
            (half_width, half_width),
            (half_width, total_extent / 2),
            (-half_width, total_extent / 2),
            (-half_width, half_width),
            (-total_extent / 2, half_width)
        ])
        return spawn_area
    
    def get_goal_points(self, shift) -> list:
        """
        Get goal points for the crossing environment.
        
        Args:
            shift (int): The number of points to shift the spawn points.
            
        Returns:
            list: A list of goal points after shifting.
        """
        goal_points = self.spawn_points.copy()
        goal_points = goal_points[shift:] + goal_points[:shift]
        return goal_points
    
    def get_grid(self, resolution=0.1) -> np.ndarray:
        """
        Get the grid representation of the crossing environment.

        Args:
            resolution (float): The resolution of the grid cells.
        
        Returns:
            np.ndarray: A 2D numpy array representing the grid.
        """
        total_extent = 2 * self.road_length + self.road_width
        grid_size = int(total_extent / resolution)

        grid = np.zeros((grid_size, grid_size), dtype=int)  # default to obstacle

        center = grid_size // 2
        half_road = int(self.road_width / (2 * resolution))
        half_length = int(self.road_length / resolution)

        # Draw vertical road
        grid[center - half_length:center + half_length,
            center - half_road:center + half_road] = 1

        # Draw horizontal road
        grid[center - half_road:center + half_road,
            center - half_length:center + half_length] = 1

        return grid
