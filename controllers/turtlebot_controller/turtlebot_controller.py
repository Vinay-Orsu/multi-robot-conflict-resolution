# Supervisor with the Spawn offset for warehouse scenario with logger 
# + baseline + livepoint + detection cmd_vel modes (switchable via config and topic),
# Added Time and spawn delays to make rviz and webots pose sync for logging runs 
# and with the repeated publishing of initialpose and goals for reliability. 
# Also includes dynamic obstacles support.
from controller import Supervisor
from shapely.geometry import Point
import numpy as np
import sys
import os
import yaml
import random
import json
import time
from datetime import datetime
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from std_msgs.msg import String, Bool
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from typing import Optional, List


from conflict_resolution_in_warehouse_robotics.nodes.scenario_logger import ScenarioRunLogger


from conflict_resolution_in_warehouse_robotics.environments.env import Crossing, Corridor, TJunction, Warehouse
from conflict_resolution_in_warehouse_robotics.environments.obstacles import Cuboid, TShape, Cylinder
from conflict_resolution_in_warehouse_robotics.webots.turtlebot_webots import TurtlebotWebots
from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config, load_yaml_config, SHARE
from conflict_resolution_in_warehouse_robotics.utils.math import yaw_to_quat
from conflict_resolution_in_warehouse_robotics.utils.types import SimObject

CONFIG = get_params_config()
TEST_ALL_CMD_VEL_MODES = ("baseline", "livepoint", "detection")

def _normalize_angle(angle: float) -> float:
    a = float(angle)
    while a > np.pi:
        a -= 2.0 * np.pi
    while a < -np.pi:
        a += 2.0 * np.pi
    return a

def _parse_cmd_vel_mode(value) -> str:
    """
    Map user config into canonical cmd_vel modes.
    """
    if value is None:
        return "detection"
    if isinstance(value, bool):
        return "detection" if value is False else "detection"

    s = str(value).strip().lower()
    if not s:
        return "detection"
    s = s.replace(" ", "")

    if s in ("test_all", "testall", "all"):
        return "test_all"
    if s in ("false", "off", "default"):
        return "detection"
    if "detection" in s:
        return "detection"
    if "livepoint" in s or "filtered" in s:
        return "livepoint"
    if "baseline" in s or "nav2" in s or "nominal" in s:
        return "baseline"
    return "detection"

def _expand_cmd_vel_modes(value) -> List[str]:
    mode = _parse_cmd_vel_mode(value)
    if mode == "test_all":
        return list(TEST_ALL_CMD_VEL_MODES)
    return [mode]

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
        if not self.scenario:
            raise ValueError(f"Scenario '{self.scenario_id}' not found in {scenario_path}")

        self.init_poses = {}  # robot_id -> (x, y, yaw)
        self.goal_poses = {}  # robot_id -> (x, y, yaw)
        self.robots = []
        self.n_robots = len(self.scenario.get('robots', []))
        self.robot_controller_name = CONFIG.get('robot_controller', 'turtlebot_controller')
        self.dynamic_obstacles = []
        self.obstacle_nodes = []

        self._generate_scene()

        # ---- ROS2 init ----
        rclpy.init(args=None)
        self.ros_node = Node("webots_supervisor_initializer")
        # Latched mode topic so controllers joining later still get the active mode.
        mode_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.cmd_vel_mode_pub = self.ros_node.create_publisher(String, "/cmd_vel_mode", mode_qos)
        # Latched start topic to gate robot motion until init + goals are ready.
        start_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.start_pub = self.ros_node.create_publisher(Bool, "/robots_start", start_qos)
        self._start_gate_enabled = bool(CONFIG.get("wait_for_start", True))
        self._start_sent = False
        self._start_wait_warned = False
        self.requested_cmd_vel_mode = _parse_cmd_vel_mode(CONFIG.get('cmd_vel_mode', False))
        self.cmd_vel_mode_sequence = _expand_cmd_vel_modes(CONFIG.get('cmd_vel_mode', False))
        if CONFIG.get('verbose', False):
            print(
                f"[INFO] cmd_vel_mode={self.requested_cmd_vel_mode}, "
                f"sequence={self.cmd_vel_mode_sequence}"
            )

        # ---- AMCL / Nav2 init ----
        self.initpose_pubs = {}  # robot_id -> publisher
        self.goal_pubs = {}  # robot_id -> publisher

        self._initialposes_published = True
        self._initialpose_repeats = int(CONFIG.get("initialpose_repeats", 3))  # default 3 # TODO increase?
        self._initialpose_sent_count = 0
        self._goals_published = True
        self._goal_repeats = int(CONFIG.get("goal_repeats", 3))  # default 3 # TODO increase?
        self._goal_sent_count = 0
        self._goals_release_wall_time = 0.0
        self._goal_publish_delay_sec = max(0.0, float(CONFIG.get("initialpose_to_goal_delay_sec", 0.5)))
        self._amcl_wait_timeout_sec = max(0.0, float(CONFIG.get("amcl_wait_timeout_sec", 3.0)))
        self._amcl_ready_deadline_wall = 0.0
        self._amcl_wait_warned = False
        self._run_sequence_id = 0
        self._amcl_pose_seen_run = {}
        self._robot_spawn_height = float(CONFIG.get("robot_spawn_height", 0.05))

        self._init_initialpose_publishers()
        self._init_goal_publishers()
        self._init_amcl_pose_subscribers()

        # ---- Logging ON/OFF ----
        self.enable_logging = bool(CONFIG.get('logging', {}).get('enable', True))
        if CONFIG.get('verbose', False):
            print(f"[INFO] Logging enabled: {self.enable_logging}")

        # Logger created per run (fresh state)
        self.logger_node = None
        self._logger_started = False
        self._log_written = False


    # ---------------- Summary file ----------------
    def _publish_cmd_vel_mode(self, mode: str) -> None:
        msg = String()
        msg.data = mode
        self.cmd_vel_mode_pub.publish(msg)

    def _publish_start_signal(self, allow: bool) -> None:
        msg = Bool()
        msg.data = bool(allow)
        self.start_pub.publish(msg)
        if CONFIG.get('verbose', False):
            print(f"[START] robots_start={msg.data}")

    def _pose_valid(self, pose) -> bool:
        if not isinstance(pose, (list, tuple)) or len(pose) != 3:
            return False
        try:
            return all(np.isfinite(float(v)) for v in pose)
        except Exception:
            return False

    def _all_robots_ready_to_start(self) -> bool:
        expected_ids = [int(sim_obj.model.id) for sim_obj in self.robots]
        for rid in expected_ids:
            if rid not in self.init_poses or not self._pose_valid(self.init_poses[rid]):
                return False
            if rid not in self.goal_poses or not self._pose_valid(self.goal_poses[rid]):
                return False
            if self._amcl_pose_seen_run.get(rid) != self._run_sequence_id:
                return False
        return True

    def write_summary_file(self, mode: str, run_files: List[Path]) -> None:
        """
        Writes per-mode summary from provided run files.
        """
        if not run_files:
            print("[SUMMARY] No run files found, skipping summary.")
            return
        run_files = sorted(run_files)
        scenario_dir = run_files[0].parent

        per_robot = {}
        runs = 0
        sim_outage = None

        for rf in run_files:
            data = json.loads(rf.read_text())
            runs += 1
            sim_outage = data.get("sim_communication_outage", sim_outage)

            for robot in data.get("robots", []):
                rid = robot["robot_id"]
                if rid not in per_robot:
                    per_robot[rid] = {
                        "success": [],
                        "time_to_goal_sec": [],
                        "total_conflict_time_sec": [],
                        "time_after_conflict_sec": [],
                    }

                per_robot[rid]["success"].append(bool(robot.get("success", False)))

                if robot.get("time_to_goal_sec") is not None:
                    per_robot[rid]["time_to_goal_sec"].append(float(robot["time_to_goal_sec"]))

                if robot.get("total_conflict_time_sec") is not None:
                    per_robot[rid]["total_conflict_time_sec"].append(float(robot["total_conflict_time_sec"]))

                if robot.get("time_to_goal_after_first_conflict_sec") is not None:
                    per_robot[rid]["time_after_conflict_sec"].append(
                        float(robot["time_to_goal_after_first_conflict_sec"])
                    )

        def mean(lst):
            return (sum(lst) / len(lst)) if lst else None

        summary = {
            "scenario_id": self.scenario_id,
            "cmd_vel_mode": mode,
            "runs": runs,
            "sim_communication_outage": sim_outage,
            "robots": {},
            "run_files": [f.name for f in run_files],
        }

        for rid, vals in per_robot.items():
            summary["robots"][f"turtle{rid}"] = {
                "success_rate": mean([1 if s else 0 for s in vals["success"]]),
                "avg_time_to_goal_sec": mean(vals["time_to_goal_sec"]),
                "avg_total_conflict_time_sec": mean(vals["total_conflict_time_sec"]),
                "avg_time_after_first_conflict_sec": mean(vals["time_after_conflict_sec"]),
            }

        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_file = scenario_dir / f"{self.scenario_id}_{mode}_summary_{ts}.json"
        out_file.write_text(json.dumps(summary, indent=2))
        print(f"[SUMMARY] Saved: {out_file}")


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
        if not environment_name:
            raise ValueError(f"Scenario '{self.scenario_id}' missing 'environment' key.")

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

            node = self.getFromDef(name)
            if node is None:
                print(f"[WARNING] Could not find DEF '{name}' for obstacle.")
                continue
            self.obstacle_nodes.append({
                "name": name,
                "node": node,
            })

            if dynamic:

                axis = obs.get("axis", "x")  # movement axis
                speed = obs.get("speed", 0.1)  # m/s
                bounds = obs.get("bounds", [-1.0, 1.0])  # movement bounds along axis
                translation_field = node.getField("translation")
                rotation_field = node.getField("rotation")
                initial_translation = (
                    list(translation_field.getSFVec3f()) if translation_field is not None else None
                )
                initial_rotation = (
                    list(rotation_field.getSFRotation()) if rotation_field is not None else None
                )

                self.dynamic_obstacles.append({
                    "name": name,
                    "node": node,
                    "axis": axis,
                    "speed": speed,
                    "initial_speed": float(speed),
                    "bounds": bounds,
                    "initial_translation": initial_translation,
                    "initial_rotation": initial_rotation,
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

    def _update_object_collisions(self) -> None:
        if not self.obstacle_nodes or not self.robots:
            return
        if self.logger_node is None or not hasattr(self.logger_node, "update_object_collisions"):
            return

        robot_radius = float(CONFIG.get("robot_radius", 0.175))
        threshold = float(CONFIG.get("object_collision_distance", 2.0 + robot_radius))

        colliding = []
        for sim_obj in self.robots:
            rid = int(sim_obj.model.id)
            node = sim_obj.node
            trans_f = node.getField("translation") if node is not None else None
            if trans_f is None:
                continue
            pos = trans_f.getSFVec3f()
            rx, ry = float(pos[0]), float(pos[1])

            for obs in self.obstacle_nodes:
                onode = obs.get("node")
                if onode is None:
                    continue
                otrans = onode.getField("translation")
                if otrans is None:
                    continue
                opos = otrans.getSFVec3f()
                ox, oy = float(opos[0]), float(opos[1])
                if np.hypot(rx - ox, ry - oy) <= threshold:
                    colliding.append((rid, obs.get("name", "object")))

        self.logger_node.update_object_collisions(colliding)

    def _update_robot_collisions(self) -> None:
        if not self.robots:
            return
        if self.logger_node is None or not hasattr(self.logger_node, "update_robot_collisions"):
            return

        robot_radius = float(CONFIG.get("robot_radius", 0.175))
        threshold = float(CONFIG.get("collision_distance", 2.0 * robot_radius))

        # Collect positions
        positions = []
        for sim_obj in self.robots:
            rid = int(sim_obj.model.id)
            node = sim_obj.node
            trans_f = node.getField("translation") if node is not None else None
            if trans_f is None:
                continue
            pos = trans_f.getSFVec3f()
            positions.append((rid, float(pos[0]), float(pos[1])))

        colliding = []
        for i in range(len(positions)):
            rid_a, ax, ay = positions[i]
            for j in range(i + 1, len(positions)):
                rid_b, bx, by = positions[j]
                if np.hypot(ax - bx, ay - by) <= threshold:
                    colliding.append((rid_a, rid_b))

        self.logger_node.update_robot_collisions(colliding)

    def _reset_dynamic_obstacles(self) -> None:
        for obs in self.dynamic_obstacles:
            node = obs["node"]
            trans_f = node.getField("translation")
            rot_f = node.getField("rotation")
            initial_translation = obs.get("initial_translation")
            initial_rotation = obs.get("initial_rotation")
            if trans_f is not None and initial_translation is not None:
                trans_f.setSFVec3f(list(initial_translation))
            if rot_f is not None and initial_rotation is not None:
                rot_f.setSFRotation(list(initial_rotation))
            obs["speed"] = float(obs.get("initial_speed", obs.get("speed", 0.0)))
            try:
                node.setVelocity([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
                node.resetPhysics()
            except Exception:
                pass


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

    def _init_amcl_pose_subscribers(self) -> None:
        for sim_obj in self.robots:
            robot_id = int(sim_obj.model.id)
            topic = f"/turtle{robot_id}/amcl_pose"
            self.ros_node.create_subscription(
                PoseWithCovarianceStamped,
                topic,
                lambda _msg, rid=robot_id: self._on_amcl_pose(rid),
                10,
            )
            if CONFIG.get('verbose', False):
                print(f"[AMCL] Subscribed for readiness: {topic}")

    def _on_amcl_pose(self, robot_id: int) -> None:
        if self._run_sequence_id > 0:
            self._amcl_pose_seen_run[robot_id] = self._run_sequence_id

    def _amcl_ready_for_goals(self) -> bool:
        expected_ids = [int(sim_obj.model.id) for sim_obj in self.robots]
        ready = all(self._amcl_pose_seen_run.get(rid) == self._run_sequence_id for rid in expected_ids)
        if ready:
            return True
        if self._amcl_ready_deadline_wall <= 0.0:
            return False
        if time.time() >= self._amcl_ready_deadline_wall:
            if (not self._amcl_wait_warned) and CONFIG.get('verbose', False):
                missing = [rid for rid in expected_ids if self._amcl_pose_seen_run.get(rid) != self._run_sequence_id]
                print(
                    f"[WARN] AMCL pose wait timeout ({self._amcl_wait_timeout_sec:.1f}s). "
                    f"Continuing goals with missing robots: {missing}"
                )
            self._amcl_wait_warned = True
            return True
        return False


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
            self._goals_release_wall_time = time.time() + self._goal_publish_delay_sec
            self._amcl_ready_deadline_wall = self._goals_release_wall_time + self._amcl_wait_timeout_sec
            if CONFIG.get('verbose', False):
                print(
                    f"[AMCL] Done publishing initialposes repeatedly. "
                    f"Goal publish delay={self._goal_publish_delay_sec:.2f}s"
                )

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


    # ---------------- Main loop helpers ----------------

    def _teleport_robot(self, sim_obj, x: float, y: float, yaw: float) -> None:
        node = sim_obj.node
        trans_f = node.getField("translation")
        rot_f = node.getField("rotation")
        try:
            node.setVelocity([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        except Exception:
            pass
        if trans_f is not None:
            trans_f.setSFVec3f([float(x), float(y), float(self._robot_spawn_height)])
        if rot_f is not None:
            rot_f.setSFRotation([0.0, 0.0, 1.0, float(yaw)])
        try:
            node.resetPhysics()
            node.setVelocity([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        except Exception:
            pass

    def _prepare_run(self) -> None:
        self._initialposes_published = False
        self._initialpose_sent_count = 0
        self._goals_published = False
        self._goal_sent_count = 0
        self._goals_release_wall_time = 0.0
        self._amcl_ready_deadline_wall = 0.0
        self._amcl_wait_warned = False
        self._start_sent = False
        self._start_wait_warned = False
        self._run_sequence_id += 1
        self._amcl_pose_seen_run.clear()
        self._reset_dynamic_obstacles()
        # Reset start gate for this run; will open once init + goals are ready.
        self._publish_start_signal(False)
        if not self._start_gate_enabled:
            self._publish_start_signal(True)
            self._start_sent = True

        spawn_poses = {}
        robots = sorted(self.scenario.get("robots", []), key=lambda r: int(r["id"]))
        for robot in robots:
            rid = int(robot["id"])
            spawn = robot.get("spawn", None)
            amcl_init = robot.get("amcl_init", None)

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
                    offset_x, offset_y, offset_yaw = (
                        float(amcl_offset[0]), float(amcl_offset[1]), float(amcl_offset[2])
                    )
                    base_x = -(float(sx) - offset_x)
                    base_y = -(float(sy) - offset_y)
                    base_yaw = _normalize_angle(float(syaw) + offset_yaw)
                    init_pose = (base_x, base_y, base_yaw)

            if init_pose is None:
                init_pose = (float(sx), float(sy), float(syaw))

            self.init_poses[rid] = (float(init_pose[0]), float(init_pose[1]), float(init_pose[2]))
            spawn_poses[rid] = (float(sx), float(sy), float(syaw))

        for sim_obj in self.robots:
            rid = int(sim_obj.model.id)
            if rid not in spawn_poses:
                continue
            x, y, yaw = spawn_poses[rid]
            self._teleport_robot(sim_obj, x, y, yaw)

        ts = int(CONFIG.get('time_step', 64))
        for _ in range(3):
            if self.step(ts) == -1:
                break
        # Re-apply once after settling to keep robots upright and stable.
        for sim_obj in self.robots:
            rid = int(sim_obj.model.id)
            if rid not in spawn_poses:
                continue
            x, y, yaw = spawn_poses[rid]
            self._teleport_robot(sim_obj, x, y, yaw)
        for _ in range(2):
            if self.step(ts) == -1:
                break


    # ---------------- Main loop ----------------
    def run(self):
        ts = int(CONFIG.get('time_step', 64))

        runs_per_scenario = int(CONFIG.get('runs_per_scenario', 1))
        if runs_per_scenario < 1:
            runs_per_scenario = 1

        if not self.enable_logging:
            runs_per_scenario = 1

        run_timeout_sec = float(CONFIG.get('run_timeout_sec', 0.0))
        timeout_enabled = run_timeout_sec > 0.0

        # Store logs under this package directory (no hard-coded package name).
        # base_log_dir = Path(__file__).resolve().parents[2] / 'experiment_logs'
        base_log_dir = Path('/home/vinay/Downloads/conflict-resolution-in-warehouse-robotics/config/experiment_logs')
        sim_outage_flag = bool(CONFIG.get('sim_communication_outage', False))

        try:
            for cmd_vel_mode in self.cmd_vel_mode_sequence:
                if CONFIG.get('verbose', False):
                    print(f"[INFO] Running mode '{cmd_vel_mode}'")
                mode_run_files = []

                for run_idx in range(1, runs_per_scenario + 1):
                    self._prepare_run()
                    self._publish_cmd_vel_mode(cmd_vel_mode)

                    if self.enable_logging:
                        try:
                            if self.logger_node is not None:
                                self.logger_node.destroy_node()
                        except Exception:
                            pass

                        robot_ids = list(range(self.n_robots))
                        self.logger_node = ScenarioRunLogger(
                            scenario_id=str(self.scenario_id),
                            robot_ids=robot_ids,
                            namespace_prefix='turtle',
                            sim_communication_outage=sim_outage_flag,
                            collision_source="supervisor",
                        )
                        self._logger_started = False
                        self._log_written = False

                    run_start_wall = time.time()

                    while self.step(ts) != -1:
                        self._publish_cmd_vel_mode(cmd_vel_mode)

                        if self.dynamic_obstacles:
                            self._step_dynamic_obstacles()
                        if self.enable_logging and self.logger_node is not None and self._logger_started:
                            self._update_robot_collisions()
                            self._update_object_collisions()

                        # 1) First ensure AMCL init is set
                        if not self._initialposes_published:
                            self.publish_initialposes_reliably()
                        else:
                            # 2) Start logger before first goal publish to avoid stale status races.
                            if (
                                self.enable_logging
                                and self.logger_node is not None
                                and (not self._logger_started)
                            ):
                                self.logger_node.start_run()
                                self._logger_started = True
                            # 3) After AMCL init has been sent reliably, send goals reliably
                            if not self._goals_published:
                                if (
                                    time.time() >= self._goals_release_wall_time
                                    and self._amcl_ready_for_goals()
                                ):
                                    self.publish_goals_reliably()

                        # 4) Release start gate only after init + goals are fully ready for all robots.
                        if self._start_gate_enabled and (not self._start_sent):
                            if self._initialposes_published and self._goals_published:
                                if self._all_robots_ready_to_start():
                                    self._publish_start_signal(True)
                                    self._start_sent = True
                                elif (not self._start_wait_warned) and CONFIG.get('verbose', False):
                                    expected_ids = [int(sim_obj.model.id) for sim_obj in self.robots]
                                    missing_init = [
                                        rid for rid in expected_ids
                                        if rid not in self.init_poses or not self._pose_valid(self.init_poses[rid])
                                    ]
                                    missing_goal = [
                                        rid for rid in expected_ids
                                        if rid not in self.goal_poses or not self._pose_valid(self.goal_poses[rid])
                                    ]
                                    missing_amcl = [
                                        rid for rid in expected_ids
                                        if self._amcl_pose_seen_run.get(rid) != self._run_sequence_id
                                    ]
                                    print(
                                        "[START] Waiting for all robots to initialize and goals to be ready. "
                                        f"Missing init={missing_init}, goals={missing_goal}, amcl_pose={missing_amcl}"
                                    )
                                    self._start_wait_warned = True

                        rclpy.spin_once(self.ros_node, timeout_sec=0.0)

                        if self.enable_logging and self.logger_node is not None:
                            rclpy.spin_once(self.logger_node, timeout_sec=0.0)

                        if (self.enable_logging and self.logger_node is not None and self._logger_started
                                and self.logger_node.all_done() and (not self._log_written)):
                            data = self.logger_node.as_dict()
                            data["run_index"] = run_idx
                            data["cmd_vel_mode"] = cmd_vel_mode

                            out_dir = base_log_dir / str(self.scenario_id)
                            out_dir.mkdir(parents=True, exist_ok=True)
                            ts_now = datetime.now().strftime("%Y%m%d_%H%M%S")
                            out_file = out_dir / (
                                f"{self.scenario_id}_{cmd_vel_mode}_run_{run_idx:02d}_{ts_now}.json"
                            )
                            out_file.write_text(json.dumps(data, indent=2))
                            print(f"[LOGGER] Saved: {out_file}")
                            mode_run_files.append(out_file)

                            self._log_written = True
                            break

                        if timeout_enabled and (time.time() - run_start_wall) > run_timeout_sec:
                            print(
                                f"[WARN] Run {run_idx} ({cmd_vel_mode}) timed out "
                                f"after {run_timeout_sec:.1f}s."
                            )
                            if self.enable_logging and self.logger_node is not None:
                                self.logger_node.mark_timed_out()
                                data = self.logger_node.as_dict()
                                data["run_index"] = run_idx
                                data["cmd_vel_mode"] = cmd_vel_mode
                                data["timed_out"] = True
                                data["run_failed"] = True
                                data["failure_reason"] = "timeout"

                                out_dir = base_log_dir / str(self.scenario_id)
                                out_dir.mkdir(parents=True, exist_ok=True)
                                ts_now = datetime.now().strftime("%Y%m%d_%H%M%S")
                                out_file = out_dir / (
                                    f"{self.scenario_id}_{cmd_vel_mode}_run_{run_idx:02d}_timeout_{ts_now}.json"
                                )
                                out_file.write_text(json.dumps(data, indent=2))
                                print(f"[LOGGER] Saved (timeout): {out_file}")
                                mode_run_files.append(out_file)
                            break

                if self.enable_logging:
                    self.write_summary_file(cmd_vel_mode, mode_run_files)

        finally:
            try:
                if self.enable_logging and self.logger_node is not None:
                    self.logger_node.destroy_node()
            except Exception:
                pass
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
