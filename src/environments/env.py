from abc import ABC, abstractmethod
import numpy as np

class Environment(ABC):
    """
    Abstract base class for environments.
    All environments should inherit from this class and implement the required methods.
    """
    def __init__(self, supervisor):
        self.supervisor = supervisor

    @abstractmethod
    def initialize(self) -> None:
        """
        Initialize the environment.
        This method should be implemented by subclasses to set up the environment.
        """
        raise NotImplementedError("Subclasses must implement this method.")

    @abstractmethod
    def get_spawn_points(self, robot_list) -> list:
        """
        Get available spawn points for robots in the environment.

        Args:
            robot_list (list): List of robots to check for spawn points.
        
        Returns:
            list: A list of available spawn points.
        """
        raise NotImplementedError("Subclasses must implement this method.")
    
    @abstractmethod
    def get_goal_points(self, shift) -> list:
        """
        Get goal points for the environment.

        Args:
            shift (int): The number of points to shift the spawn points.
        
        Returns:
            list: A list of goal points after shifting.
        """
        raise NotImplementedError("Subclasses must implement this method.")

    @abstractmethod
    def get_grid(self, resolution=0.1) -> np.ndarray:
        """
        Get the grid representation of the environment.

        Args:
            resolution (float): The resolution of the grid cells.
        
        Returns:
            np.ndarray: A 2D list representing the grid.
        """
        raise NotImplementedError("Subclasses must implement this method.")