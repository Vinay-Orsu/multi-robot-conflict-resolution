from abc import ABC, abstractmethod
from shapely.geometry import Polygon


class StaticObstacle(ABC):
    def __init__(self, name: str, pose: list, dimensions: list):
        self.name = name
        self.initial_pose = [pose[0], pose[1], pose[2], pose[3]]
        self.dimensions = dimensions

    def get_name(self) -> str:
        """
        Get the name of the entity.

        Returns:
            str: The name of the entity.
        """
        return self.name
    
    def get_polygon(self) -> Polygon:
        """
        Get the polygon representation of the entity.
        
        Returns:
            Polygon: A Shapely Polygon representing the entity.
        """
        points = self.get_contour_points()
        points.append(points[0])  # Close the polygon by appending the first point
        return Polygon(points)
    
    def spawn(self, supervisor) -> None:
        """
        Spawn the entity in the simulation environment.
        
        Args:
            supervisor: The supervisor node to add the entity to.
        """
        object_string = self.get_object_string()
        supervisor.children_field.importMFNodeFromString(-1, object_string)

    @abstractmethod
    def get_object_string(self) -> str:
        """
        Get the object string representation for the entity.

        Returns:
            str: A string representation of the entity for the simulation.
        """
        raise NotImplementedError("Subclasses should implement this method.")


class Cuboid(StaticObstacle):
    def get_object_string(self) -> str:
        length, width, height = self.dimensions
        x, y, z, angle = self.initial_pose
        return 'DEF ' + self.name + ' SolidBox {' + \
               ' appearance PBRAppearance {baseColor 0 0 0 metalness 0 roughness 0.5} ' + \
               ' translation ' + str(x) + ' ' + str(y) + ' ' + str(z) + \
               ' rotation 0 0 1 ' + str(angle) + ' size ' + str(length) + ' ' + str(width) + ' ' + str(height) + ' }'
               

class TShape(StaticObstacle):
    def get_object_string(self) -> str:
        top_length, top_width, stem_width, stem_length, height = self.dimensions
        x, y, z, angle = self.initial_pose
        return 'DEF ' + self.name + ' SolidTShape {' + \
               ' translation ' + str(x) + ' ' + str(y) + ' ' + str(z) + \
               ' rotation 0 0 1 ' + str(angle) + \
               ' appearance PBRAppearance {baseColor 0 0 0 metalness 0 roughness 0.5} ' + \
               ' topSize ' + str(top_length) + ' ' + str(top_width) + ' ' + str(height) + \
               ' stemSize ' + str(stem_width) + ' ' + str(stem_length) + ' ' + str(height) + ' }'


class Cylinder(StaticObstacle):
    def get_object_string(self) -> str:
        radius, height = self.dimensions
        x, y, z, angle = self.initial_pose
        return 'DEF ' + self.name + ' SolidCylinder {' + \
               ' translation ' + str(x) + ' ' + str(y) + ' ' + str(z) + \
               ' rotation 0 0 1 ' + str(angle) + \
               ' appearance PBRAppearance {baseColor 0 0 0 metalness 0 roughness 0.5} ' + \
               ' radius ' + str(radius) + ' height ' + str(height) + ' }'

    
    
