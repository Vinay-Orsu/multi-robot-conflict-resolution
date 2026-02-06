from abc import ABC, abstractmethod
from controller import Supervisor

class Obstacle(ABC):
    """
    Abstract base class for obstacles in the simulation environment.
    All obstacles should inherit from this class and implement the required methods.
    """
    def __init__(self, name: str, pose: list, dimensions: list, dynamic: bool = False) -> None:
        self.name = name
        self.initial_pose = pose  # [x, y, yaw]
        self.dimensions = dimensions
        self.dynamic = dynamic
        self.density = 100  # kg/m^3

    def get_name(self) -> str:
        """
        Get the name of the obstacle.

        Returns:
            str: The name of the obstacle.
        """
        return self.name
    
    def spawn(self, supervisor: Supervisor) -> None:
        """
        Spawn the obstacle in the simulation environment.
        
        Args:
            supervisor: The supervisor node to add the obstacle to.
        """
        object_string = self.get_object_string()
        supervisor.children_field.importMFNodeFromString(-1, object_string)

    @abstractmethod
    def get_object_string(self) -> str:
        """
        Get the object string representation for the obstacle.

        Returns:
            str: A string representation of the obstacle for the simulation.
        """
        raise NotImplementedError("Subclasses should implement this method.")


class Cuboid(Obstacle):
    """
    Cuboid obstacle in the simulation environment.

    Attributes:
        name (str): Name of the cuboid obstacle.
        pose (list): Initial pose of the cuboid [x, y, yaw].
        dimensions (list): Dimensions of the cuboid [length, width, height].
        dynamic (bool): Whether the cuboid is dynamic (movable) or static.
    """
    def get_object_string(self) -> str:
        length, width, height = self.dimensions
        x, y, angle = self.initial_pose
        z = height / 2.0

        physics_string = 'physics NULL'
        if self.dynamic:
            physics_string = 'physics Physics { density ' + str(self.density) + ' }'

        return 'DEF ' + self.name + ' SolidBox {' + \
               ' appearance PBRAppearance {baseColor 0 0 0 metalness 0 roughness 0.5} ' + \
               ' translation ' + str(x) + ' ' + str(y) + ' ' + str(z) + \
               ' rotation 0 0 1 ' + str(angle) + ' size ' + str(length) + ' ' + str(width) + ' ' + str(height) + \
               ' ' + physics_string + ' }'
               

class TShape(Obstacle):
    """
    T-shaped obstacle in the simulation environment.

    Attributes:
        name (str): Name of the T-shaped obstacle.
        pose (list): Initial pose of the T-shape [x, y, yaw].
        dimensions (list): Dimensions of the T-shape [top_length, top_width, stem_width, stem_length, height].
        dynamic (bool): Whether the T-shape is dynamic (movable) or static.
    """
    def get_object_string(self) -> str:
        top_length, top_width, stem_width, stem_length, height = self.dimensions
        x, y, angle = self.initial_pose
        z = height / 2.0

        physics_string = 'physics NULL'
        if self.dynamic:
            physics_string = 'physics Physics { density ' + str(self.density) + ' }'

        return 'DEF ' + self.name + ' SolidTShape {' + \
               ' translation ' + str(x) + ' ' + str(y) + ' ' + str(z) + \
               ' rotation 0 0 1 ' + str(angle) + \
               ' appearance PBRAppearance {baseColor 0 0 0 metalness 0 roughness 0.5} ' + \
               ' topSize ' + str(top_length) + ' ' + str(top_width) + ' ' + str(height) + \
               ' stemSize ' + str(stem_width) + ' ' + str(stem_length) + ' ' + str(height) + \
               ' ' + physics_string + ' }'


class Cylinder(Obstacle):
    """
    Cylinder obstacle in the simulation environment.

    Attributes:
        name (str): Name of the cylinder obstacle.
        pose (list): Initial pose of the cylinder [x, y, yaw].
        dimensions (list): Dimensions of the cylinder [radius, height].
        dynamic (bool): Whether the cylinder is dynamic (movable) or static.
    """
    def get_object_string(self) -> str:
        radius, height = self.dimensions
        x, y, angle = self.initial_pose
        z = height / 2.0

        physics_string = 'physics NULL'
        if self.dynamic:
            physics_string = 'physics Physics { density ' + str(self.density) + ' }'

        return 'DEF ' + self.name + ' SolidCylinder {' + \
               ' translation ' + str(x) + ' ' + str(y) + ' ' + str(z) + \
               ' rotation 0 0 1 ' + str(angle) + \
               ' appearance PBRAppearance {baseColor 0 0 0 metalness 0 roughness 0.5} ' + \
               ' radius ' + str(radius) + ' height ' + str(height) + \
               ' ' + physics_string + ' }'

    
    
