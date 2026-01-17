from controller import Supervisor
from shapely.geometry import Point
from ament_index_python.packages import get_package_share_directory
import numpy as np
import sys
import os
import yaml
import random
import math

# ROS2
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from typing import Optional

# Local imports
PKG = 'conflict-resolution-in-warehouse-robotics'
SHARE = get_package_share_directory(PKG)

# Ensure local package python modules are visible
sys.path.append(os.path.join(SHARE))
sys.path.append(os.path.join(SHARE, 'conflict-resolution-in-warehouse-robotics'))

from environments.crossing import Crossing
from environments.corridor import Corridor
from environments.t_junction import TJunction
from environments.warehouse import Warehouse

from turtlebot_webots import TurtlebotWebots
from utils import get_configurations, SimObject

CONFIG = get_configurations('params')


def yaw_to_quat(yaw: float):
    """Convert yaw (rad) to quaternion (x,y,z,w) with roll=pitch=0."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _normalize_goals(goals_field):
    """
    Accept either:
      goals: [x,y,yaw]
      
      goals: [[x,y,yaw], [x,y,yaw], ...]
    Returns: list of [x,y,yaw]
    """
    if goals_field is None:
        return []

    if isinstance(goals_field, list):
        # single goal: [x,y,yaw]
        if len(goals_field) == 3 and all(isinstance(v, (int, float)) for v in goals_field):
            return [[float(goals_field[0]), float(goals_field[1]), float(goals_field[2])]]

        # list of goals: [[...],[...]]
        out = []
        for g in goals_field:
            if (not isinstance(g, list)) or len(g) != 3:
                raise ValueError(f"goals entries must be [x,y,yaw]. Got: {g}")
            out.append([float(g[0]), float(g[1]), float(g[2])])
        return out

    raise ValueError(f"Invalid goals type: {type(goals_field)}")


class Controller(Supervisor):
    def __init__(self):
        super().__init__()

        print("=== SUPERVISOR LOADED ===")
        print("FILE:", __file__)
        print("SHARE:", SHARE)
        print("=========================")

        self.root_node = self.getRoot()
        self.children_field = self.root_node.getField('children')

        self.robots = []
        self.n_robots = CONFIG.get('n_robots', None)
        self.robot_controller_name = CONFIG.get('robot_controller', 'turtlebot_controller')
        self.robot_radius = float(CONFIG.get('robot_radius', 0.175))

        # Webots spawn poses (world coords)
        self.webots_spawn_pose = {}  # robot_id -> (x, y, yaw)

        # AMCL init poses (RViz/map coords)
        self.amcl_init_pose = {}     # robot_id -> (x, y, yaw)

        # Goals (RViz/map coords)
        self.goal_poses = {}         # robot_id -> list[[x,y,yaw], ...]

        # ---- ROS2 init ----
        rclpy.init(args=None)
        self.ros_node = Node("webots_supervisor_initializer")

        # robot_id -> list of initialpose publishers
        self.initpose_pubs = {}

        # robot_id -> goal publisher
        self.goal_pubs = {}

        # publish initialposes repeatedly for N steps
        self._initialposes_published = False
        self._initialpose_repeats = int(CONFIG.get("initialpose_repeats", 3))  # default 3 # TODO increase?
        self._initialpose_sent_count = 0

        # publish goals repeatedly for N steps (AFTER initialposes)
        self._goals_published = False
        self._goal_repeats = int(CONFIG.get("goal_repeats", 3))  # default 3 # TODO increase?
        self._goal_sent_count = 0

        self.scenario = CONFIG.get('scenario_id', '').strip()
        self.generate_scene(
            environment=CONFIG.get('environment', 'warehouse'),
        )

        # one timestep so Webots nodes exist
        self.step(int(CONFIG.get('time_step', 64)))

        # set up publishers AFTER robots exist
        self._init_initialpose_publishers()
        self._init_goal_publishers()

    def generate_scene(self, environment: str) -> None:
        print(f"[INFO] Scene: {environment}, Scenario: {self.scenario}, Robots: {self.n_robots}")
        self.initialize_viewpoint()
        self.initialize_environment(environment)
        self.initialize_robots()

    def initialize_viewpoint(self) -> None:
        pass

    def initialize_environment(self, environment) -> None:
        environment = str(environment).strip().lower()

        if environment == "crossing":
            self.env = Crossing(self, road_width=1.5, road_length=4.0)
        elif environment == "corridor":
            self.env = Corridor(self, lane_width=1.5, lane_count=2, road_length=6.0)
        elif environment in ("t-junction", "t_junction", "tjunction"):
            self.env = TJunction(self, lane_width=1.5, lane_count=2, branch_length=6.0)
        elif environment == "warehouse":
            self.env = Warehouse(self)
        else:
            raise ValueError(f"Unknown environment: {environment}")

        self.env.initialize()

    def _get_scenario_entry(self) -> dict:
        scenario_yaml = str(CONFIG.get("scenario_yaml", "")).strip()
        scenario_id = str(CONFIG.get("scenario_id", "")).strip()

        print("[INFO] scenario_yaml:", scenario_yaml)
        print("[INFO] scenario_id  :", scenario_id)

        if scenario_yaml:
            resolved = os.path.join(SHARE, scenario_yaml)
            with open(resolved, 'r') as f:
                data = yaml.safe_load(f)

            if not scenario_id:
                raise ValueError("scenario_yaml is set but scenario_id is EMPTY. Fix params.yaml.")

            scenarios = data["scenarios"]
            if scenario_id not in scenarios:
                raise ValueError(
                    f"scenario_id '{scenario_id}' not found in YAML. "
                    f"Available: {list(scenarios.keys())}"
                )

            entry = scenarios[scenario_id]
            if not isinstance(entry, dict) or "robots" not in entry:
                raise ValueError(f"Scenario '{scenario_id}' must have a 'robots:' list.")

            return entry

        return {}

    def initialize_robots(self) -> None:
        scenario_dict = self._get_scenario_entry()
        n_robots = CONFIG.get('n_robots', None)

        if scenario_dict:
            self._scenario_robot_init(scenario_dict)

        elif n_robots is not None:
            self._random_robot_init(n_robots)
        

    def _random_robot_init(self, n_robots: int):
        print("[WARN] scenario_yaml is not set. Using RANDOM spawns (debug only).")
        spawn_area = self.env.get_spawn_area()
        miny, minx, maxy, maxx = spawn_area.bounds
        print(f"[INFO] Spawn bounds: {spawn_area.bounds}")

        for i in range(n_robots):
            while True:
                x = random.uniform(minx, maxx)
                y = random.uniform(miny, maxy)
                tmp_robot = Point(x, y).buffer(self.robot_radius)
                if spawn_area.contains(tmp_robot):
                    break

            yaw = random.uniform(-np.pi, np.pi)

            self.webots_spawn_pose[i] = (float(x), float(y), float(yaw))
            self.amcl_init_pose[i] = (float(x), float(y), float(yaw))
            self.goal_poses[i] = []  # random mode: no goals

            print(f"[RANDOM] turtle{i} spawn(world): x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}")

            robot_model = TurtlebotWebots(
                id=i,
                initial_pose=(x, y, 0.007, yaw),
                controller=self.robot_controller_name
            )
            robot_model.spawn(self)
            robot_node = self.getFromDef(robot_model.namespace)
            self.robots.append(SimObject(robot_model, robot_node))

    def _scenario_robot_init(self, scenario: dict):
        robots = scenario.get("robots", [])
        robots = sorted(robots, key=lambda r: int(r["id"]))

        for r in robots:
            rid = int(r["id"])

            # --- Webots spawn (world) ---
            spawn = r.get("spawn", None)
            if spawn is None or (not isinstance(spawn, list)) or len(spawn) != 3:
                raise ValueError(f"Robot {rid} must have spawn: [x,y,yaw]")
            sx, sy, syaw = spawn
            self.webots_spawn_pose[rid] = (float(sx), float(sy), float(syaw))

            print(f"[SCENARIO] turtle{rid} spawn(Webots/world): x={sx:.3f}, y={sy:.3f}, yaw={syaw:.3f}")

            robot_model = TurtlebotWebots(
                id=rid,
                initial_pose=(float(sx), float(sy), 0.007, float(syaw)),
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

            # --- AMCL init (RViz/map) ---
            amcl_init = r.get("amcl_init", None)
            if amcl_init is not None:
                if (not isinstance(amcl_init, list)) or len(amcl_init) != 3:
                    raise ValueError(f"Robot {rid} amcl_init must be [x,y,yaw] in RViz/map frame")
                ax, ay, ayaw = amcl_init
                self.amcl_init_pose[rid] = (float(ax), float(ay), float(ayaw))
                print(f"[AMCL] turtle{rid} init(map/RViz): x={ax:.3f}, y={ay:.3f}, yaw={ayaw:.3f}")
            else:
                # fallback
                self.amcl_init_pose[rid] = (float(sx), float(sy), float(syaw))
                print(f"[AMCL][WARN] turtle{rid} no amcl_init -> fallback to spawn as map init")

            # --- GOALS (RViz/map) ---
            goals_field = r.get("goals", None)
            goals_list = _normalize_goals(goals_field)
            self.goal_poses[rid] = goals_list
            if goals_list:
                gx, gy, gyaw = goals_list[0]
                print(f"[GOAL] turtle{rid} goal(map/RViz): x={gx:.3f}, y={gy:.3f}, yaw={gyaw:.3f}")
            else:
                print(f"[GOAL][WARN] turtle{rid} has no goals in scenario YAML.")

    # ---------------- AMCL initialization (initialpose) ----------------
    def _init_initialpose_publishers(self):
        for sim_obj in self.robots:
            robot_id = int(sim_obj.model.id)

            topics = [
                f"/turtle{robot_id}/initialpose",
                f"/turtle{robot_id}/amcl/initialpose",
            ]

            pubs = []
            for t in topics:
                pubs.append(self.ros_node.create_publisher(PoseWithCovarianceStamped, t, 10))
                print(f"[AMCL] Will publish initialpose on: {t}")

            self.initpose_pubs[robot_id] = pubs

    def _init_goal_publishers(self):
        for sim_obj in self.robots:
            robot_id = int(sim_obj.model.id)

            # Nav2 commonly listens to goal_pose (PoseStamped)
            topic = f"/turtle{robot_id}/goal_pose"
            self.goal_pubs[robot_id] = self.ros_node.create_publisher(PoseStamped, topic, 10)
            print(f"[GOAL] Will publish goal on: {topic}")

    def _make_initialpose_msg(self, x: float, y: float, yaw: float) -> PoseWithCovarianceStamped:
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

    def publish_initialposes_reliably(self):
        if self._initialposes_published:
            return

        now = self.ros_node.get_clock().now().to_msg()

        for rid, (x, y, yaw) in self.amcl_init_pose.items():
            pubs = self.initpose_pubs.get(rid, [])
            if not pubs:
                continue

            msg = self._make_initialpose_msg(x, y, yaw)
            msg.header.stamp = now

            for pub in pubs:
                pub.publish(msg)

        if self._initialpose_sent_count == 0:
            print(f"[AMCL] Publishing initialposes {self._initialpose_repeats} times...")

        self._initialpose_sent_count += 1

        if self._initialpose_sent_count >= self._initialpose_repeats:
            self._initialposes_published = True
            print("[AMCL] Done publishing initialposes repeatedly.")

        rclpy.spin_once(self.ros_node, timeout_sec=0.0)

    def publish_goals_reliably(self):
        """
        Publish the FIRST goal for each robot repeatedly for reliability.
        (Later you can extend this to sequences / next-goal logic.)
        """
        if self._goals_published:
            return

        now = self.ros_node.get_clock().now().to_msg()

        any_goal = False
        for rid, goals in self.goal_poses.items():
            if not goals:
                continue
            any_goal = True

            gx, gy, gyaw = goals[0]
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
            print(f"[GOAL] Publishing goals {self._goal_repeats} times...")

        self._goal_sent_count += 1

        if self._goal_sent_count >= self._goal_repeats:
            self._goals_published = True
            print("[GOAL] Done publishing goals repeatedly.")

        rclpy.spin_once(self.ros_node, timeout_sec=0.0)

    def run(self):
        ts = int(CONFIG.get('time_step', 64))
        try:
            while self.step(ts) != -1:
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
