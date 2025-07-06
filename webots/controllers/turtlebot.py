import params
import numpy as np

from shapely.geometry import Polygon

class Turtlebot:
    def __init__(self, id: int, initial_pose: tuple, controller_name: str):
        self.id = id
        self.name = 'turtle' + str(id)
        self.initial_pose = initial_pose
        self.controller_name = controller_name

    def generate_robot_string(self) -> str:
        x, y, z, angle = self.initial_pose
        object_string = 'DEF ' + self.name + ' Turtlebot4 {' + \
                        ' translation ' + str(x) + ' ' + str(y) + ' ' + str(z) + \
                        ' rotation 0 0 1 ' + str(angle) + \
                        ' name "' + self.name + '"' + \
                        ' controller "' + self.controller_name + '"' + \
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
        radius = params.robot_width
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

