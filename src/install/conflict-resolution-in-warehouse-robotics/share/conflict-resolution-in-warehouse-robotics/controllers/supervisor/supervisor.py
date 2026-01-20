from controller import Supervisor, Robot, Camera 
from shapely.geometry import Polygon, Point
from ament_index_python.packages import get_package_share_directory
import numpy as np  
import sys 
import os
import matplotlib.pyplot as plt
import datetime 
import re 
import random

# Local imports
PKG = 'conflict-resolution-in-warehouse-robotics'
SHARE = get_package_share_directory(PKG)
sys.path.append(os.path.join(SHARE))
sys.path.append(os.path.join(SHARE, 'conflict-resolution-in-warehouse-robotics'))

from environments.crossing import Crossing
from environments.corridor import Corridor
from environments.t_junction import TJunction
from environments.warehouse import Warehouse

import params
from turtlebot_webots import TurtlebotWebots
from utils import get_configurations, STATE, SimObject, a_star_path, world_to_grid, grid_to_world


CONFIG = get_configurations('params')


class Controller(Supervisor): 
    def __init__(self):
        super(Supervisor, self).__init__() 
        self.root_node = self.getRoot()
        self.children_field = self.root_node.getField('children')

        # list of robots
        self.robots = [] 

        # generate scene 
        self.generate_scene(
            environment=CONFIG['environment'],
            n_robots=CONFIG['n_robots'],
        )

        # Supervisor instance
        self.robot = self.getFromDef('supervisor')

        # do one time step to have correct IDs of all objects
        self.step(CONFIG['time_step'])

    def generate_scene(self, environment: str, n_robots: int) -> None:
        """
        Automatically generate scene based on params.py

        Args:
            environment (str): Name of the scene to generate.
            n_robots (int): Number of robots to initialize.
        """
        print(f"Scene: {environment}, Robots: {n_robots}")

        print("Initializing viewpoint ...", end='\t')
        self.initialize_viewpoint()
        print("[OK]")

        print("Initializing environment ...", end='\t')
        self.initialize_env(environment)
        print("[OK]")

        print("Initializing robots ...", end='\t')
        self.initialize_robots(n_robots)
        print("[OK]")
    
    def initialize_viewpoint(self) -> None:
        """
        Initialize the viewpoint.
        """
        pass  # TODO: Implement viewpoint initialization if needed

    def initialize_env(self, scene) -> None:
        """
        Initialize the environment based on the given parameters in param.py.
        """
        if scene == "crossing":
            self.env = Crossing(
                self,
                road_width=1.5,
                road_length=4.0
            )
        elif scene == "corridor":
            self.env = Corridor(
                self,
                lane_width=1.5,
                lane_count=2,
                road_length=6.0
            )
        elif scene == "t-junction":
            self.env = TJunction(
                self,
                lane_width=1.5,
                lane_count=2,
                branch_length=6.0
            )
        elif scene == "warehouse":
            self.env = Warehouse(
                self
            )
        else:
            raise ValueError(f"Unknown environment: {scene}")
        self.env.initialize()

    def initialize_robots(self, n_robots: int) -> None:
        """
        Initialize robot positions.

        Args:
            n_robots (int): Number of robots to initialize.
        """
        spawn_area = self.env.get_spawn_area()
        miny, minx, maxy, maxx = spawn_area.bounds
        print(f"Spawn area bounds: {spawn_area.bounds}")
        for i in range(n_robots):
            while True:
                x = random.uniform(minx, maxx)
                y = random.uniform(miny, maxy)
                tmp_robot = Point(x, y).buffer(CONFIG['robot_radius'])
                if spawn_area.contains(tmp_robot):
                    break
                # TODO: Add collision checks here
            print(f"Robot {i} spawn point: ({x}, {y})")
            theta = random.uniform(-np.pi, np.pi)
            robot_model = TurtlebotWebots(
                id=i, 
                initial_pose=(x, y, 0.007, theta), 
                controller=CONFIG['controller']
            )
            robot_model.spawn(self)
            robot_node = self.getFromDef(robot_model.namespace)
            self.robots.append(SimObject(robot_model, robot_node))
            
    def run(self):
        grid = self.env.get_grid(resolution=CONFIG['resolution'])

        # plt.figure(figsize=(8, 8))
        # plt.imshow(grid)  # reversed: 0 = white (free), 1 = black (obstacle)
        # plt.title("A* Grid Map")

        for i, robot in enumerate(self.robots):
            start_x, start_y, _ = robot.node.getField('translation').getSFVec3f()

        # plt.show()

        while self.step(CONFIG['time_step']) != -1:
            continue


if __name__=='__main__':
    controller = Controller()
    try: 
        controller.run()
    finally:
        pass # TODO
    

