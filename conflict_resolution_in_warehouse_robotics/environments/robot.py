import numpy as np
from shapely.geometry import Polygon

# Local import
from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config

# Global config
CONFIG = get_params_config()

class TurtlebotWebots:
    """
    Representation of a Turtlebot in Webots simulation.
    
    Attributes:
        id (int): Unique identifier for the robot.
        namespace (str): ROS namespace for the robot.
        initial_pose (tuple): Initial position and orientation (x, y, z, angle).
        controller (str): Controller name for the robot.
    """
    def __init__(self, id: int, initial_pose: tuple, controller: str = "<extern>"):
        self.id = id
        self.namespace = 'turtle' + str(id)
        self.initial_pose = initial_pose
        self.controller = controller

    def generate_robot_string(self) -> str:
        x, y, z, angle = self.initial_pose
    
        
        object_string = 'DEF ' + self.namespace + ' Turtlebot4 {' + \
                        ' translation ' + str(x) + ' ' + str(y) + ' ' + str(z) + \
                        ' rotation 0 0 1 ' + str(angle) + \
                        ' name "' + self.namespace + '"' + \
                        ' controller "' + self.controller + '"' + \
                        ' controllerArgs [ ]' + \
                        ' customData ""' + \
                        ' supervisor TRUE' + \
                        ' synchronization TRUE' + \
                        ' selfCollision FALSE' + \
                        ' enableCamera FALSE' + \
                        ' }'
        
        return object_string
    
    def get_polygon(self) -> Polygon:
        x, y, _, _ = self.initial_pose
        radius = CONFIG['robot_radius']
        circle = Polygon([(x + radius * np.cos(theta), y + radius * np.sin(theta)) for theta in np.linspace(0, 2 * np.pi, 100)])
        return circle
    
    def spawn(self, supervisor) -> None:        
        """
        Spawn the turtlebot in the simulation environment.
        
        Args:
            supervisor: The supervisor node to add the turtlebot to.
        """
        object_string = self.generate_robot_string()
        supervisor.children_field.importMFNodeFromString(-1, object_string)
