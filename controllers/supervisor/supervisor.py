# Supervisor with the Spawn offset for warehouse scenario, 
# and with the repeated publishing of initialpose and goals for reliability. 
# Also includes dynamic obstacles support.
from controller import Supervisor
from shapely.geometry import Point
import numpy as np
import sys
import os
import yaml
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from typing import Optional

from conflict_resolution_in_warehouse_robotics.environments.env import Crossing, Corridor, TJunction, Warehouse
from conflict_resolution_in_warehouse_robotics.environments.obstacles import Cuboid, TShape, Cylinder
from conflict_resolution_in_warehouse_robotics.webots.turtlebot_webots import TurtlebotWebots
from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config, load_yaml_config, SHARE
from conflict_resolution_in_warehouse_robotics.utils.math import yaw_to_quat
from conflict_resolution_in_warehouse_robotics.utils.types import SimObject

CONFIG = get_params_config()

def _normalize_angle(angle: float) -> float:
    a = float(angle)
    while a > np.pi:
        a -= 2.0 * np.pi
    while a < -np.pi:
        a += 2.0 * np.pi
    return a

class Controller(Supervisor):
    def __init__(self):
        super().__init__()

        print("Supervisor loaded: ", __file__)

        self.root_node = self.getRoot()
        self.children_field = self.root_node.getField('children')

        # ---- Scenario / Environment ----
        self.scenario_id = CONFIG.get('scenario_id', '').strip()
        scenario_path = os.path.join(SHARE, CONFIG['scenarios_dir'], 'scenarios.yaml')
        self.scenario = load_yaml_config(scenario_path, key=self.scenario_id)

        self.init_poses = {}  # robot_id -> (x, y, yaw)
        self.goal_poses = {}  # robot_id -> (x, y, yaw)
        self.robots = []
        self.n_robots = len(self.scenario.get('robots', []))
        self.robot_controller_name = CONFIG.get('robot_controller', 'turtlebot_controller')
        self.dynamic_obstacles = []

        self._generate_scene()

        # ---- ROS2 init ----
        rclpy.init(args=None)
        self.ros_node = Node("webots_supervisor_initializer")

        # ---- AMCL / Nav2 init ----
        self.initpose_pubs = {}  # robot_id -> publisher
        self.goal_pubs = {}  # robot_id -> publisher

        self._initialposes_published = False
        self._initialpose_repeats = int(CONFIG.get("initialpose_repeats", 3))  # default 3 # TODO increase?
        self._initialpose_sent_count = 0
        self._goals_published = False
        self._goal_repeats = int(CONFIG.get("goal_repeats", 3))  # default 3 # TODO increase?
        self._goal_sent_count = 0

        self._init_initialpose_publishers()
        self._init_goal_publishers()


    def _generate_scene(self) -> None:
        if CONFIG.get('verbose', False):
            print(f"[INFO] Initializing scenario: {self.scenario_id}, robots: {self.n_robots}")
        self.initialize_environment()
        self.initialize_obstacles()
        self.initialize_robots()
        if CONFIG.get('verbose', False):
            print(f"[INFO] Scene generation complete.")


    def initialize_environment(self) -> None:
        environment_name = self.scenario.get('environment', "")

        if environment_name == "corridor":
            self.environment = Corridor(
                width=CONFIG.get('corridor_width', 3.0), 
                length=CONFIG.get('corridor_length', 6.0)
            )
        elif environment_name in ("t-junction", "t_junction", "tjunction"):
            self.environment = TJunction(
                width=CONFIG.get('t_junction_width', 3.0), 
                branch_length=CONFIG.get('t_junction_branch_length', 6.0)
            )
        elif environment_name == "crossing":
            self.environment = Crossing(
                width=CONFIG.get('crossing_width', 1.5), 
                branch_length=CONFIG.get('crossing_branch_length', 4.0)
            )
        elif environment_name == "warehouse":
            self.environment = Warehouse()
        else:
            raise ValueError(f"Unknown environment: {environment_name}")

        self.environment.initialize(self)
        if CONFIG.get('verbose', False):
            print(f"[INFO] Initialized environment: {environment_name}")


    def initialize_obstacles(self) -> None:
        obstacles = self.scenario.get("obstacles", [])
        for obs in obstacles:
            obs_type = obs.get("type", "").lower()
            name = obs.get("name", f"obstacle_{random.randint(0, 1e6)}")
            pose = obs.get("pose", None)  # x, y, z, yaw
            dimensions = obs.get("dimensions", None)
            dynamic = obs.get("dynamic", False)

            if pose is None or dimensions is None:
                print(f"[WARNING] Obstacle {name} missing pose or dimensions, skipping.")
                continue

            if obs_type == "cuboid":
                obstacle = Cuboid(name, pose, dimensions, dynamic)
            elif obs_type == "tshape":
                obstacle = TShape(name, pose, dimensions, dynamic)
            elif obs_type == "cylinder":
                obstacle = Cylinder(name, pose, dimensions, dynamic)
            else:
                print(f"[WARNING] Unknown obstacle type: {obs_type}, skipping.")
                continue

            obstacle.spawn(self)
            if CONFIG.get('verbose', False):
                print(f"[INFO] Spawned {obs_type} named '{name}' at {pose} with dimensions {dimensions}.")

            if dynamic:
                node = self.getFromDef(name)
                if node is None:
                    print(f"[WARNING] Could not find DEF '{name}' for dynamic obstacle.")
                    continue

                axis = obs.get("axis", "x")  # movement axis
                speed = obs.get("speed", 0.1)  # m/s
                bounds = obs.get("bounds", [-1.0, 1.0])  # movement bounds along axis

                self.dynamic_obstacles.append({
                    "name": name,
                    "node": node,
                    "axis": axis,
                    "speed": speed,
                    "bounds": bounds
                })

                if CONFIG.get('verbose', False):
                    print(f"[INFO] Configured dynamic obstacle '{name}' moving along {axis}-axis at {speed} m/s within bounds {bounds}.")


    def initialize_robots(self) -> None:
        robots = self.scenario.get("robots", [])
        robots = sorted(robots, key=lambda r: int(r["id"]))

        for robot in robots:
            rid = int(robot["id"])
            spawn = robot.get("spawn", None)
            goal = robot.get("goal", None)
            amcl_init = robot.get("amcl_init", None)

            # Spawn pose
            if spawn is None or (not isinstance(spawn, list)) or len(spawn) != 3:
                raise ValueError(f"Robot {rid} must have spawn: [x,y,yaw]")
            sx, sy, syaw = spawn

            use_random_spawn = bool(CONFIG.get('random_spawn', False))
            if use_random_spawn:
                # Deviate spawn within a radius and angle
                radius = float(CONFIG.get('spawn_radius', 0.2))
                yaw_deg = float(CONFIG.get('spawn_yaw', 30))
                yaw_rad = np.radians(random.uniform(-yaw_deg, yaw_deg))
                angle = random.uniform(0, 2 * np.pi)
                dist = random.uniform(0, radius)
                sx += dist * np.cos(angle)
                sy += dist * np.sin(angle)
                syaw += yaw_rad

            # Compute AMCL init pose
            init_pose = None
            if (not use_random_spawn) and isinstance(amcl_init, list) and len(amcl_init) == 3:
                init_pose = (float(amcl_init[0]), float(amcl_init[1]), float(amcl_init[2]))
            else:
                # Compute AMCL init from amcl_offset only (ignore spawn_offset).
                amcl_offset = self.scenario.get("amcl_offset", None)
                if isinstance(amcl_offset, list) and len(amcl_offset) == 3:
                    offset_x, offset_y, offset_yaw = (float(amcl_offset[0]), float(amcl_offset[1]), float(amcl_offset[2]))
                    base_x = -(float(sx) - offset_x)
                    base_y = -(float(sy) - offset_y)
                    base_yaw = _normalize_angle(float(syaw) + offset_yaw)
                    init_pose = (base_x, base_y, base_yaw)

            if init_pose is None:
                init_pose = (float(sx), float(sy), float(syaw))

            self.init_poses[rid] = (float(init_pose[0]), float(init_pose[1]), float(init_pose[2]))
    
            if CONFIG.get('verbose', False):
                print(f"[INFO] turtle{rid} spawn: x={sx:.3f}, y={sy:.3f}, yaw={syaw:.3f}")

            # Simulation spawn
            robot_model = TurtlebotWebots(
                id=rid,
                initial_pose=(float(sx), float(sy), 0.01, float(syaw)),
                controller=self.robot_controller_name
            )
            robot_model.spawn(self)
            robot_node = self.getFromDef(robot_model.namespace)
            if robot_node is None:
                raise RuntimeError(
                    f"Could not get robot DEF '{robot_model.namespace}'. "
                    f"Check TurtlebotWebots.namespace naming."
                )
            self.robots.append(SimObject(robot_model, robot_node))

            # Goal pose
            gx, gy, gyaw = goal
            self.goal_poses[rid] = (float(gx), float(gy), float(gyaw))
            if CONFIG.get('verbose', False):
                print(f"[INFO] turtle{rid} goal: x={gx:.3f}, y={gy:.3f}, yaw={gyaw:.3f}")
        

    def _step_dynamic_obstacles(self) -> None:
        for obs in self.dynamic_obstacles:
            node = obs["node"]
            axis = obs["axis"]
            speed = obs["speed"]
            bounds = obs["bounds"]

            # Get current position
            pos = node.getField("translation").getSFVec3f()
            x, y, z = float(pos[0]), float(pos[1]), float(pos[2])

            if axis == "x":
                coord = x
            elif axis == "y":
                coord = y
            else:
                print(f"[WARNING] Unknown axis '{axis}' for dynamic obstacle '{obs['name']}', skipping.")
                continue

            if coord < bounds[0] or coord > bounds[1]:
                speed = -speed  # Reverse direction
                obs["speed"] = speed

            vx = speed if axis == "x" else 0.0
            vy = speed if axis == "y" else 0.0

            node.setVelocity([vx, vy, 0.0, 0.0, 0.0, 0.0])


    # ---------------- AMCL initialization ----------------
    def _init_initialpose_publishers(self) -> None:
        """
        Initialize publishers for each robot's initialpose.
        """
        for sim_obj in self.robots:
            robot_id = int(sim_obj.model.id)

            topics = [
                f"/turtle{robot_id}/initialpose",
                f"/turtle{robot_id}/amcl/initialpose",
            ]

            pubs = []
            for t in topics:
                pubs.append(self.ros_node.create_publisher(PoseWithCovarianceStamped, t, 10))
                if CONFIG.get('verbose', False):
                    print(f"[AMCL] Will publish initialpose on: {t}")

            self.initpose_pubs[robot_id] = pubs


    def _init_goal_publishers(self) -> None:
        """
        Initialize publishers for each robot's goal.
        """
        for sim_obj in self.robots:
            robot_id = int(sim_obj.model.id)

            # Nav2 commonly listens to goal_pose (PoseStamped)
            topic = f"/turtle{robot_id}/goal_pose"
            self.goal_pubs[robot_id] = self.ros_node.create_publisher(PoseStamped, topic, 10)
            if CONFIG.get('verbose', False):
                print(f"[AMCL] Will publish goal on: {topic}")


    def _make_initialpose_msg(self, x: float, y: float, yaw: float) -> PoseWithCovarianceStamped:
        """
        Create an initialpose message for AMCL.

        Args:
            x (float): X position.
            y (float): Y position.
            yaw (float): Yaw angle in radians.

        Returns:
            PoseWithCovarianceStamped: The initialpose message.
        """
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"

        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0

        qx, qy, qz, qw = yaw_to_quat(float(yaw))
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        cov = [0.0] * 36
        cov[0] = 0.05 * 0.05
        cov[7] = 0.05 * 0.05
        cov[35] = 0.10 * 0.10
        msg.pose.covariance = cov
        return msg


    def _make_goal_msg(self, x: float, y: float, yaw: float) -> PoseStamped:
        """
        Create a goal message for navigation.

        Args:
            x (float): X position.
            y (float): Y position.
            yaw (float): Yaw angle in radians.

        Returns:
            PoseStamped: The goal message.
        """
        msg = PoseStamped()
        msg.header.frame_id = "map"

        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0

        qx, qy, qz, qw = yaw_to_quat(float(yaw))
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg


    def publish_initialposes_reliably(self) -> None:
        """
        Publish the initialpose for each robot repeatedly for reliability.
        """
        if self._initialposes_published:
            return

        now = self.ros_node.get_clock().now().to_msg()

        for rid, (x, y, yaw) in self.init_poses.items():
            pubs = self.initpose_pubs.get(rid, [])
            if not pubs:
                continue

            msg = self._make_initialpose_msg(x, y, yaw)
            msg.header.stamp = now

            for pub in pubs:
                pub.publish(msg)

        if self._initialpose_sent_count == 0:
            if CONFIG.get('verbose', False):
                print(f"[AMCL] Publishing initialposes {self._initialpose_repeats} times...")

        self._initialpose_sent_count += 1

        if self._initialpose_sent_count >= self._initialpose_repeats:
            self._initialposes_published = True
            if CONFIG.get('verbose', False):
                print("[AMCL] Done publishing initialposes repeatedly.")

        rclpy.spin_once(self.ros_node, timeout_sec=0.0)


    def publish_goals_reliably(self) -> None:
        """
        Publish the goal for each robot repeatedly for reliability.
        """
        if self._goals_published:
            return

        now = self.ros_node.get_clock().now().to_msg()

        any_goal = False
        for rid, goal in self.goal_poses.items():
            if not goal:
                continue
            any_goal = True

            gx, gy, gyaw = goal
            pub = self.goal_pubs.get(rid, None)
            if pub is None:
                continue

            msg = self._make_goal_msg(gx, gy, gyaw)
            msg.header.stamp = now
            pub.publish(msg)

        # If no goals at all, mark as done (avoid spamming)
        if not any_goal:
            self._goals_published = True
            return

        if self._goal_sent_count == 0:
            if CONFIG.get('verbose', False):
                print(f"[GOAL] Publishing goals {self._goal_repeats} times...")

        self._goal_sent_count += 1

        if self._goal_sent_count >= self._goal_repeats:
            self._goals_published = True
            if CONFIG.get('verbose', False):
                print("[GOAL] Done publishing goals repeatedly.")

        rclpy.spin_once(self.ros_node, timeout_sec=0.0)


    # ---------------- Main loop ----------------
    def run(self):
        ts = int(CONFIG.get('time_step', 64))
        try:
            while self.step(ts) != -1:
                if self.dynamic_obstacles:
                    self._step_dynamic_obstacles()

                # 1) First ensure AMCL init is set
                if not self._initialposes_published:
                    self.publish_initialposes_reliably()
                else:
                    # 2) After AMCL init has been sent reliably, send goals reliably
                    if not self._goals_published:
                        self.publish_goals_reliably()

                rclpy.spin_once(self.ros_node, timeout_sec=0.0)
        finally:
            try:
                self.ros_node.destroy_node()
            except Exception:
                pass
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    c = Controller()
    c.run()
