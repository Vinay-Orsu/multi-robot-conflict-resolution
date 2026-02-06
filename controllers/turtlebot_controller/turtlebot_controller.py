<<<<<<< HEAD
# working code with v1 and resolution + step count
import math
import sys, os
=======
# Supervisor with the Spawn offset for warehouse scenario with logger 
# + baseline + livepoint + detection cmd_vel modes (switchable via config and topic),
# Added Time and spawn delays to make rviz and webots pose sync for logging runs 
# and with the repeated publishing of initialpose and goals for reliability. 
# Also includes dynamic obstacles support.
from controller import Supervisor
from shapely.geometry import Point
>>>>>>> a48d41a (Update controller and supervisor)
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
<<<<<<< HEAD
from rclpy.duration import Duration  # at top
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatusArray, GoalStatus
from rclpy.time import Time
from builtin_interfaces.msg import Time as TimeMsg
=======
from typing import Optional, List
>>>>>>> a48d41a (Update controller and supervisor)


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

<<<<<<< HEAD
MAX_SPEED = CONFIG['max_wheel_vel']     
WHEEL_RAD = CONFIG['robot_wheel_radius']
TRACK_WIDTH  = CONFIG['robot_wheel_separation']
# LIDAR_YAW_OFFSET = CONFIG['lidar_yaw_offset']
LIDAR_YAW_OFFSET = math.pi / 2  # Adjusted for TurtleBot4 in Webots
=======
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
>>>>>>> a48d41a (Update controller and supervisor)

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

<<<<<<< HEAD
        # --- Motors ---
        self.left_motor  = self.getDevice('left_wheel_joint')
        self.right_motor = self.getDevice('right_wheel_joint')
        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        # --- Encoders (tolerate absence with fallback) ---
        self.encoders_ok = True
        try:
            self.left_enc  = self.left_motor.getPositionSensor()
            self.right_enc = self.right_motor.getPositionSensor()
            self.left_enc.enable(self.time_step)
            self.right_enc.enable(self.time_step)
            self.prev_left  = finite(self.left_enc.getValue(), 0.0)
            self.prev_right = finite(self.right_enc.getValue(), 0.0)
            self.have_prev = True
        except Exception:
            self.encoders_ok = False
            self.prev_left = self.prev_right = 0.0
            self.have_prev = False
            self.get_logger().warn("Encoders not available; falling back to integrating /cmd_vel for odometry.")

        # --- ROS I/O ---
        self.nom_v = 0.0
        self.nom_w = 0.0
        self.fil_v = 0.0
        self.fil_w = 0.0

        self.last_nom_time = self.get_clock().now()
        self.last_filt_time = self.get_clock().now()

        self.cmd_timeout = Duration(seconds=0.5)

        self.nom_sub   = self.create_subscription(Twist, 'cmd_vel', self._on_cmd_nominal, 10)
        self.filt_sub   = self.create_subscription(Twist, 'cmd_vel_filtered', self._on_cmd_filtered, 10)
        # Once AMCL receives an initial pose, it should start publishing map->odom. We'll stop seeding it then.
        self.initialpose_sub = self.create_subscription(
            PoseWithCovarianceStamped, 'initialpose', self._on_initialpose, 10
        )
        # Detection inputs disabled for now
        # self.path_sub  = self.create_subscription(Path, 'plan', self._on_path, 10)
        # self.map_sub   = self.create_subscription(OccupancyGrid, 'map', self._on_map, 10)
        self.odom_pub  = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.scan_pub  = self.create_publisher(LaserScan, 'scan', 10)
        # Publish clock on global /clock so Nav2/AMCL get sim time
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)

        qos_tf = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_tf_static = QoSProfile(
=======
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
>>>>>>> a48d41a (Update controller and supervisor)
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
<<<<<<< HEAD
        # Publish TF only on global /tf and /tf_static (recommended for multi-robot with namespaced frame_ids).
        self.tf_pub = self.create_publisher(TFMessage, '/tf', qos_profile=qos_tf)
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', qos_profile=qos_tf_static)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
     
        self._publish_static_transforms()
        self.get_logger().info(f"Frames: base={self.base_frame}, odom={self.odom_frame}, map={self.map_frame}, scan={self.scan_frame}")

        # Pose state
        self.x = 0.0; self.y = 0.0; self.yaw = 0.0
        self.last_log_sec = -1
        self.sent_static_tf = False
        # V1 lidar conflict handling (used to switch to filtered cmd_vel)
        self.v1_conflict_active = False
        self.v1_last_reason = ""
        self.v1_ignore_when_rotating = True
        self.v1_rotation_linear_max = 0.02  # m/s
        self.v1_rotation_angular_min = 0.1  # rad/s
        # Debounce switching between cmd_vel and cmd_vel_filtered.
        # Allow a switch at most every N control steps.
        self.v1_switch_cooldown_steps = 0
        self.v1_switch_cooldown = 0
        # Smooth source handoff: prefer old executed cmd over newly selected cmd.
        self.switch_blend_old_weight = 0.8
        self.switch_blend_steps = 6
        self.switch_blend_steps_left = 0
        self.prev_exec_v = 0.0
        self.prev_exec_w = 0.0

    # ---------- ROS callback ----------
    def _on_cmd_nominal(self, msg):
        self.nom_v = float(msg.linear.x)
        self.nom_w = float(msg.angular.z)
        self.last_nom_time = self.get_clock().now()

    def _on_cmd_filtered(self, msg):
        self.fil_v = float(msg.linear.x)
        self.fil_w = float(msg.angular.z)
        self.last_filt_time = self.get_clock().now()

    def _on_initialpose(self, _msg: PoseWithCovarianceStamped):
        if not self._initial_pose_received:
            self.get_logger().info("Initial pose received; disabling map->odom seeding so AMCL can own it.")
        self._initial_pose_received = True
=======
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
>>>>>>> a48d41a (Update controller and supervisor)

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

<<<<<<< HEAD
        # Wider center/diagonal zones for better detection.
        center_zone = [
            r for i, r in enumerate(ranges)
            if abs(normalize_angle(-self.fov / 2 + i * self.fov / self.nb + LIDAR_YAW_OFFSET)) < np.radians(15.0)
        ]
        diagonal_zone = [
            r for i, r in enumerate(ranges)
            if np.radians(15.0) <= abs(normalize_angle(-self.fov / 2 + i * self.fov / self.nb + LIDAR_YAW_OFFSET)) < np.radians(60.0)
        ]
        close_zone = ranges

        # More sensitive thresholds - trigger earlier.
        center_blocked = sum(r < 0.6 for r in center_zone)  # 60cm for center
        diagonal_blocked = sum(r < 0.5 for r in diagonal_zone)  # 50cm for diagonal
        close_blocked = sum(r < 0.25 for r in close_zone)  # 25cm for any point (emergency stop)

        center_partial = center_blocked >= 4
        diagonal_partial = diagonal_blocked >= 12
        close_partial = close_blocked >= 4

        conflict = center_partial or diagonal_partial or close_partial
        full_block = center_partial and diagonal_partial

        if full_block:
            reason = f"[v1] FULL BLOCK - center hits={center_blocked}, diagonal hits={diagonal_blocked}"
        elif conflict:
            reason = f"[v1] center hits={center_blocked}, diagonal hits={diagonal_blocked}, close hits={close_blocked}"
        else:
            reason = ""

        return conflict, full_block, reason
=======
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
>>>>>>> a48d41a (Update controller and supervisor)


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

<<<<<<< HEAD
            # 3) V1 conflict detection (switch to filtered cmd_vel on conflict)
            v1_active = False
            v1_msg = ""
            if ranges is not None:
                v1_conflict, v1_full_block, v1_msg = self._lidar_zone_conflict(ranges)
                if self.v1_ignore_when_rotating:
                    rotating = (
                        abs(self.nom_v) < self.v1_rotation_linear_max
                        and abs(self.nom_w) > self.v1_rotation_angular_min
                    )
                    if rotating:
                        v1_conflict, v1_full_block, v1_msg = False, False, ""
                v1_active = v1_conflict or v1_full_block

            # Debounce switching between cmd_vel and cmd_vel_filtered.
            # Only allow switching every N control steps to avoid rapid flapping.
            if self.v1_switch_cooldown > 0:
                self.v1_switch_cooldown -= 1
            switched_this_step = False
            if v1_active != self.v1_conflict_active and self.v1_switch_cooldown == 0:
                if v1_active and v1_msg:
                    self.get_logger().warn(f"{v1_msg} -> switching to cmd_vel_filtered")
                elif not v1_active and self.v1_conflict_active:
                    self.get_logger().info("[v1] conflict cleared -> using cmd_vel")
                self.v1_conflict_active = v1_active
                self.v1_switch_cooldown = self.v1_switch_cooldown_steps
                switched_this_step = True
            if v1_active:
                # Keep cooldown topped up while conflict is active.
                self.v1_switch_cooldown = self.v1_switch_cooldown_steps
            self.v1_last_reason = v1_msg
            if switched_this_step:
                self.switch_blend_steps_left = self.switch_blend_steps
=======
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
>>>>>>> a48d41a (Update controller and supervisor)

                    run_start_wall = time.time()

<<<<<<< HEAD
            if self.v1_conflict_active:
                if use_filtered:
                    v_target = self.fil_v
                    w_target = self.fil_w
                else:
                    # Conflict active but filtered is stale; stop for safety.
                    v_target = 0.0
                    w_target = 0.0
            else:
                if use_nominal:
                    v_target = self.nom_v
                    w_target = self.nom_w
                elif use_filtered:
                    v_target = self.fil_v
                    w_target = self.fil_w
                else:
                    v_target = 0.0
                    w_target = 0.0

            v_exec = v_target
            w_exec = w_target
            if self.switch_blend_steps_left > 0:
                old_weight = min(max(self.switch_blend_old_weight, 0.0), 0.99)
                new_weight = 1.0 - old_weight
                v_exec = old_weight * self.prev_exec_v + new_weight * v_target
                w_exec = old_weight * self.prev_exec_w + new_weight * w_target
                self.switch_blend_steps_left -= 1
            self.prev_exec_v = v_exec
            self.prev_exec_w = w_exec
=======
                    while self.step(ts) != -1:
                        self._publish_cmd_vel_mode(cmd_vel_mode)

                        if self.dynamic_obstacles:
                            self._step_dynamic_obstacles()
                        if self.enable_logging and self.logger_node is not None and self._logger_started:
                            self._update_robot_collisions()
                            self._update_object_collisions()
>>>>>>> a48d41a (Update controller and supervisor)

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


<<<<<<< HEAD
                self.yaw = normalize_angle(self.yaw + d_yaw)
                self.x  += d_s * np.cos(self.yaw)
                self.y  += d_s * np.sin(self.yaw)

                left_pos, right_pos = lp, rp
            else:
                # Fallback if no encoders
                self.yaw = normalize_angle(self.yaw + self.fil_w * self.dt)
                self.x   += self.fil_v * np.cos(self.yaw) * self.dt
                self.y   += self.fil_v * np.sin(self.yaw) * self.dt

            # Final sanitize (no NaNs in TF/quaternions)
            if not np.isfinite(self.yaw): self.yaw = 0.0
            if not np.isfinite(self.x):   self.x   = 0.0
            if not np.isfinite(self.y):   self.y   = 0.0
            
            # if abs(self.x) < 0.01 and abs(self.y) < 0.01 and abs(self.yaw) < 0.01:
            #     self.get_logger().warn(" Odometry appears to have reset to origin!")


            # 6) TF + messages (publish transforms before scan so filters have data)
            self._publish_seed_map_to_odom(sim_time)
            self._publish_tf(sim_time)
            self._publish_odom_and_js(sim_time, left_pos, right_pos, v_exec, w_exec)

            # 7) Publish scan after TF so message filters find transforms
            if sim_t >= self.tf_warmup_duration:
                ranges = self._publish_scan(sim_time, ranges)

            # 8) Drive motors after voting
            self.left_motor.setVelocity(w_l)
            self.right_motor.setVelocity(w_r)

def main():
    if not rclpy.ok():
        rclpy.init(args=None)
    ctrl = TurtlebotController()
    try:
        ctrl.run()
    finally:
        ctrl.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
=======
if __name__ == '__main__':
    c = Controller()
    c.run()
>>>>>>> a48d41a (Update controller and supervisor)
