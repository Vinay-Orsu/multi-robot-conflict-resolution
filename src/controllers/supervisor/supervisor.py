from controller import Supervisor, Robot, Camera 
import numpy as np  
import sys 
import os
sys.path.append(os.path.join('..', '..', 'conflict-resolution-in-warehouse-robotics'))
import params
from turtlebot_webots import TurtlebotWebots
from utils import STATE, SimObject, a_star_path, world_to_grid, grid_to_world

# from objects import Cuboid, TShape, Cylinder, Entity

sys.path.append(os.path.join('..', '..'))
from environments.crossing import Crossing

import matplotlib.pyplot as plt
import datetime 
import re 
import random

class Controller(Supervisor): 
    def __init__(self):
        super(Supervisor, self).__init__() 
        self.root_node = self.getRoot()
        self.children_field = self.root_node.getField('children')

         # list of robots
        self.robots = [] 

        # generate scene 
        self.generate_scene(
            scene=params.env,
            robot_list=params.robots
        )

        # Supervisor instance
        self.robot = self.getFromDef('supervisor')
        
        ## do one time step to have correct IDs of all objects 
        self.step(params.TIME_STEP)          

    def generate_scene(self, scene: str, robot_list: list) -> None: 
        """
        Automatically generate scene based on params.py

        Args:
            scene (str): Name of the scene to generate.
            robot_list (list): List of robots to initialize.
        """
        print(f"Scene: {scene}")

        print("Initializing viewpoint ...", end='\t')
        self.initialize_viewpoint()
        print("[OK]")

        print("Initializing environment ...", end='\t')
        self.initialize_env(scene)
        print("[OK]")

        print("Initializing robots ...", end='\t')
        self.initialize_robots(robot_list)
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
            self.env = Crossing(self, 1.5, 3.0)
        self.env.initialize()

    def initialize_robots(self, robot_list) -> None:
        """
        Initialize robot positions.

        Args:
            n_robots (int): Number of robots to initialize.
            safety_radius (float): Minimum radius to object center
        """
        spawn_points = self.env.get_spawn_points(robot_list)
        for i, (x, y, theta) in enumerate(spawn_points):
            robot_model = TurtlebotWebots(i, (x, y, 0.007, theta))
            robot_model.spawn(self)
            robot_node = self.getFromDef(robot_model.name)
            self.robots.append(SimObject(robot_model, robot_node))
            
    def run(self):
        grid = self.env.get_grid(resolution=params.resolution)
       
        # plt.figure(figsize=(8, 8))
        # plt.imshow(grid)  # reversed: 0 = white (free), 1 = black (obstacle)
        # plt.title("A* Grid Map")

        for i, robot in enumerate(self.robots):
            start_x, start_y, _ = robot.node.getField('translation').getSFVec3f()
            start = world_to_grid(start_x, start_y, params.resolution, grid.shape[0])
            goal_x, goal_y, _ = self.env.get_goal_points(params.shift)[i]
            goal = world_to_grid(goal_x, goal_y, params.resolution, grid.shape[0])

            path = a_star_path(
                grid, 
                start_point=start,
                end_point=goal,
            )

            # rows, cols = zip(*path)
            # plt.scatter(cols, rows, s=10, marker='o')
            # print(f"Robot {i} path: {path[0]}")
            path_world = [grid_to_world(r, c, params.resolution, grid.shape[0]) for r, c in path]
            # print(f"Robot {i} path in world coordinates: {path_world[0]}")
                
            # Publish path to robot TODO: ROS2
            robot.node.getField("customData").setSFString(repr(path_world))

        # plt.show()

        while self.step(params.TIME_STEP) != -1:
            continue


if __name__=='__main__':
    controller = Controller() 
    try: 
        controller.run()
    finally:
        pass # TODO
    

