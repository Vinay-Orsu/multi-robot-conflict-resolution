from environments.env import Environment

class Crossing(Environment):
    """
    Environment for crossing scenarios.
    This environment is designed to simulate crossing scenarios with multiple robots.
    """
    
    def __init__(self, supervisor, road_width: float, road_length: float, robots: list):
        super().__init__(supervisor)
        self.robots = robots
        self.road_width = road_width
        self.road_length = road_length

    def initialize(self) -> None:
        """
        Initialize the crossing environment.
        This method sets up the environment for crossing scenarios.
        """
        crossroad_string = 'DEF crossroad Crossroad { ' + \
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
    
    def get_spawn_points(self) -> list:
        """
        Get available spawn points for robots in the crossing environment.
        
        Returns:
            list: A list of available spawn points.
        """
        return [(0, 2), (2, 0), (0, -2), (-2, 0)]


