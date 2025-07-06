from controller import Supervisor, Robot, Camera 
import numpy as np  
import sys 
import os
sys.path.append('..')
import params
# from objects import Cuboid, TShape, Cylinder, Entity
from turtlebot import Turtlebot
from shapely.geometry import Polygon

sys.path.append(os.path.join('..', '..'))
from environments.crossing import Crossing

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
            robots=params.robots  # List of robots to spawn
        )

        # Supervisor instance
        self.robot = self.getFromDef('supervisor')
        
        ## do one time step to have correct IDs of all objects 
        self.step(params.TIME_STEP)          

    def generate_scene(self, scene: str, robots: list): 
        """
        Automatically generate scene based on params.py

        Args:

        """
        print(f"Scene: {scene}")

        print("Initializing viewpoint ...", end='\t')
        self.initialize_viewpoint()
        print("[OK]")

        print("Initializing environment ...", end='\t')
        self.initialize_env()
        print("[OK]")
    
    def initialize_viewpoint(self) -> None:
        """
        Initialize the viewpoint.
        """
        pass  # TODO: Implement viewpoint initialization if needed

    def initialize_env(self) -> None:
        """
        Initialize the environment based on the given parameters in param.py.
        """
        if params.env == "crossing":
            self.env = Crossing(self, 1.5, 3.0, params.robots)
        self.env.initialize()

    def initialize_robots(self, robots: int) -> None:
        """
        Initialize robot positions.

        Args:
            n_robots (int): Number of robots to initialize.
            safety_radius (float): Minimum radius to object center
        """
        positions = []
        for i in range(0, n_robots):

            # create robot instance
            robot_model = Turtlebot(i, (x, y, 0.007, theta),
                              controller_name="robot_control")
            robot_model.spawn(self)
            robot_node = self.getFromDef(robot_model.name)
            self.robots.append(SimObject(robot_model, robot_node))
            
    def run(self):
        # feedback loop
        while self.step(params.TIME_STEP) != -1:
            pass             


if __name__=='__main__':
    controller = Controller() 
    try: 
        controller.run()
    finally:
        pass # TODO
    

