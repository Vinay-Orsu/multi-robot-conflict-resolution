from abc import ABC, abstractmethod

class Environment(ABC):
    """
    Abstract base class for environments.
    All environments should inherit from this class and implement the required methods.
    """
    def __init__(self, supervisor):
        self.supervisor = supervisor
        self.available_spawn_points = self.get_spawn_points()
        

    @abstractmethod
    def initialize(self) -> None:
        """
        Initialize the environment.
        This method should be implemented by subclasses to set up the environment.
        """
        pass

    @abstractmethod
    def get_spawn_points(self) -> list:
        """
        Get available spawn points for robots in the environment.
        
        Returns:
            list: A list of available spawn points.
        """
        pass