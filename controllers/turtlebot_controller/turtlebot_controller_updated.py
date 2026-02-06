# working code with v1 and resolution + logging + baseline + all
import math
import sys, os
import numpy as np
import time
from controller import Robot
from ament_index_python.packages import get_package_share_directory

# ==== ROS 2 bits ====
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from sensor_msgs.msg import JointState, LaserScan
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.duration import Duration  # at top
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatusArray, GoalStatus
from rclpy.time import Time
from builtin_interfaces.msg import Time as TimeMsg
from std_msgs.msg import Bool, String

from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config
from conflict_resolution_in_warehouse_robotics.utils.math import normalize_angle, finite, quat_to_yaw

CONFIG = get_params_config()

def _parse_cmd_vel_mode(value) -> str:
    """
    Map user config to a control mode.
    Modes:
      - baseline: use only /cmd_vel
      - livepoint: use only /cmd_vel_filtered
      - detection: existing flow (detect + switch)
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
    if "livepoint" in s or "filtered" in s or "cmd_vel_filtered" in s:
        return "livepoint"
    if "baseline" in s or "nav2" in s or "cmd_vel" in s or "nominal" in s:
        return "baseline"
    return "detection"

MAX_SPEED = CONFIG['max_wheel_vel']     
WHEEL_RAD = CONFIG['robot_wheel_radius']
TRACK_WIDTH  = CONFIG['robot_wheel_separation']
# LIDAR_YAW_OFFSET = CONFIG['lidar_yaw_offset']
LIDAR_YAW_OFFSET = math.pi / 2  # Adjusted for TurtleBot4 in Webots

class TurtlebotController(Robot, Node):
    def __init__(self):
        Robot.__init__(self)
        self.namespace = self.getName()
        Node.__init__(self, 'turtlebot_controller_ros', namespace=self.namespace)
        self.last_cmd_time = self.get_clock().now()
        self.cmd_timeout = Duration(seconds=0.5)
        self.fil_v = 0.0
        self.fil_w = 0.0
        # Use simulation time (so Nav2/SLAM sync to /clock)
        self.set_parameters([Parameter('use_sim_time', value=True)])

        # Frame IDs (namespaced by robot name)
        self.base_frame = f"{self.namespace}/base_link"
        self.odom_frame = f"{self.namespace}/odom"
        self.scan_frame = f"{self.namespace}/scan"
        # Use global map frame so map server/RViz fixed frame stay "map"
        self.map_frame  = "map"
        # Track namespaced map frame in case map messages use it
        self.namespaced_map_frame = f"{self.namespace}/map"
        self.tf_warmup_duration = 0.5  # seconds to seed TF before publishing scans
        # Seed map->odom unless AMCL/SLAM will publish it
        self.seed_map_odom = self.declare_parameter('seed_map_odom', True).value
        self._initial_pose_received = False
        # Keep simulated time monotonic even if Webots resets (prevents TF/scan drops).
        self._sim_time_offset = 0.0
        self._last_sim_time = None

        # Match Webots world step
        self.time_step = int(self.getBasicTimeStep()) or 64
        self.dt = self.time_step / 1000.0

        self.get_logger().info("TurtlebotController starting up…")
        # print("Devices on this robot:")
        # for i in range(self.getNumberOfDevices()):
        #     print(f" - {self.getDeviceByIndex(i).getName()}")

        # --- Lidar ---
        self.lidar = self.getDevice('rplidar')
        self.lidar.enable(self.time_step)
        self.lidar.enablePointCloud()
        self.nb  = int(self.lidar.getHorizontalResolution())
        self.fov = float(self.lidar.getFov())             # radians
        self.rmin = float(self.lidar.getMinRange())
        self.rmax = float(self.lidar.getMaxRange())
        self.scan_time = self.dt

        # Lidar pose (edit to match your PROTO if needed)
        self.laser_tx, self.laser_ty, self.laser_tz = 0.10, 0.00, 0.10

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
        # V1 conflict signal for supervisor/logger
        self.conflict_v1_pub = self.create_publisher(Bool, 'conflict_v1_active', 10)
        mode_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.cmd_mode_sub = self.create_subscription(
            String, '/cmd_vel_mode', self._on_cmd_vel_mode, qos_profile=mode_qos
        )
        # Start gate: hold motion until supervisor signals all robots are ready.
        self.wait_for_start = bool(CONFIG.get("wait_for_start", True))
        self._start_allowed = not self.wait_for_start
        self._start_last = self._start_allowed
        if self.wait_for_start:
            self.start_sub = self.create_subscription(
                Bool, '/robots_start', self._on_start_signal, qos_profile=mode_qos
            )

        qos_tf = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_tf_static = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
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
        self._last_pub_v1_conflict = None
        self.cmd_vel_mode = _parse_cmd_vel_mode(CONFIG.get("cmd_vel_mode", False))
        self.get_logger().info(f"cmd_vel_mode={self.cmd_vel_mode}")

    # ---------- ROS callback ----------
    def _on_cmd_nominal(self, msg):
        self.nom_v = float(msg.linear.x)
        self.nom_w = float(msg.angular.z)
        self.last_nom_time = self.get_clock().now()

    def _on_cmd_filtered(self, msg):
        self.fil_v = float(msg.linear.x)
        self.fil_w = float(msg.angular.z)
        self.last_filt_time = self.get_clock().now()

    def _on_cmd_vel_mode(self, msg: String) -> None:
        new_mode = _parse_cmd_vel_mode(msg.data)
        if new_mode == "test_all":
            new_mode = "detection"
        if new_mode != self.cmd_vel_mode:
            self.get_logger().info(
                f"cmd_vel_mode update: {self.cmd_vel_mode} -> {new_mode}"
            )
            self.cmd_vel_mode = new_mode

    def _on_start_signal(self, msg: Bool) -> None:
        if not self.wait_for_start:
            return
        self._start_allowed = bool(msg.data)
        if self._start_allowed != self._start_last:
            if self._start_allowed:
                self.get_logger().info("Start signal received; enabling motion.")
            else:
                self.get_logger().warn("Start signal cleared; holding motion.")
            self._start_last = self._start_allowed

    def _publish_v1_conflict(self, active: bool) -> None:
        """Publish V1 conflict state only when it changes (reduces spam)."""
        if self._last_pub_v1_conflict is not None and active == self._last_pub_v1_conflict:
            return
        msg = Bool()
        msg.data = bool(active)
        self.conflict_v1_pub.publish(msg)
        self._last_pub_v1_conflict = bool(active)

    def _on_initialpose(self, _msg: PoseWithCovarianceStamped):
        if not self._initial_pose_received:
            self.get_logger().info("Initial pose received; disabling map->odom seeding so AMCL can own it.")
        self._initial_pose_received = True

    def _on_nav_status(self, msg: GoalStatusArray):
        """
        Listen to Nav2 NavigateToPose action status. Mark goal_reached on SUCCEEDED,
        clear it when a goal is accepted/executing.
        """
        # If no statuses, do nothing
        if not msg.status_list:
            return
        # Consider the most recent status entry
        latest = msg.status_list[-1]
        if latest.status in (
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        ):
            self.goal_reached = False
        elif latest.status == GoalStatus.STATUS_SUCCEEDED:
            if not self.goal_reached:
                self.get_logger().info("Goal reached (Nav2 result). Stopping robot.")
            self.goal_reached = True
        elif latest.status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
            self.goal_reached = False

    def _on_path(self, msg: Path):
        path = msg.poses
        if not path:
            return
        path_frame = msg.header.frame_id or "map"
        transform = None
        if path_frame != self.odom_frame:
            try:
                transform = self.tf_buffer.lookup_transform(self.odom_frame, path_frame, Time())
            except Exception as e:
                self.get_logger().warn(f"Could not transform path {path_frame}->{self.odom_frame}; using raw points. ({e})")
        def _transform_point(x, y):
            if not transform:
                return x, y
            return self._apply_transform_xy(x, y, transform)
        # Early signature to suppress repeated near-goal handling/logs.
        goal_pose = path[-1].pose.position
        goal_x, goal_y = _transform_point(goal_pose.x, goal_pose.y)
        total_len = 0.0
        for a, b in zip(path, path[1:]):
            ax, ay = _transform_point(a.pose.position.x, a.pose.position.y)
            bx, by = _transform_point(b.pose.position.x, b.pose.position.y)
            total_len += np.hypot(bx - ax, by - ay)
        same_goal = (
            self.last_goal_pose
            and np.hypot(goal_x - self.last_goal_pose[0], goal_y - self.last_goal_pose[1]) < 0.05
        )
        same_length = self.last_path_length is not None and abs(total_len - self.last_path_length) < 0.1
        # Skip handling identical replans when we're already at goal or within a short debounce window.
        now_time = time.time()
        if same_goal and same_length and (self.goal_reached or (now_time - self.last_path_sig_time) < 2.0):
            return
        self.last_goal_pose = (goal_x, goal_y)
        self.last_path_length = total_len
        self.last_path_sig_time = now_time
        self.path_points = [_transform_point(p.pose.position.x, p.pose.position.y) for p in path]
        self.prev_remaining_distance = self._calc_remaining_path_length()
        if self.prev_remaining_distance is not None:
            self.get_logger().info(f"Received path with {len(self.path_points)} points, remaining distance {self.prev_remaining_distance:.2f} m")
        self.conflict_counter["distance"] = 0
        self.conflict_counter["velocity"] = 0
        self.conflict_active = False
        self.conflict_reason = None
        prev_goal_reached = self.goal_reached
        self.goal_reached = self.prev_remaining_distance is not None and self.prev_remaining_distance < self.goal_threshold
        if self.goal_reached and not prev_goal_reached:
            self.get_logger().info("Goal already within threshold on new path. Stopping robot.")
        self.path_received_time = time.time()

        # If the path is very short and we're already within the goal tolerance, treat as goal reached.
        MIN_PATH_FOR_MINI_GOALS = 0.30
        if total_len < MIN_PATH_FOR_MINI_GOALS and self.prev_remaining_distance is not None and self.prev_remaining_distance < self.goal_threshold:
            if not self.goal_reached:
                self.get_logger().info(f"Path length {total_len:.2f} m < {MIN_PATH_FOR_MINI_GOALS:.2f} m; treating as goal reached.")
            self.goal_reached = True
            self.mini_goals = []
            return

        # If we are stopped in conflict and the path is effectively the same, ignore to avoid spam/reset.
        if self.overall_conflict_active and same_goal and same_length:
            return

        # If we are effectively at the goal already, skip mini-goals to avoid reach spam.
        if self.prev_remaining_distance is not None and self.prev_remaining_distance < self.goal_threshold:
            self.mini_goals = []
            return

        # During conflict, do not reset mini-goal timers; keep existing state.
        if self.overall_conflict_active:
            return

        # Filter dense points: enforce a minimum spacing to avoid immediate reach of clustered waypoints.
        min_spacing = 0.1
        filtered = []
        last_x = last_y = None
        for p in path:
            x = p.pose.position.x
            y = p.pose.position.y
            if last_x is None or np.hypot(x - last_x, y - last_y) >= min_spacing:
                filtered.append(p)
                last_x, last_y = x, y
        path = filtered if filtered else path

        step = max(1, len(path) // self.num_mini_goals)
        goal_positions = [_transform_point(p.pose.position.x, p.pose.position.y) for p in path[::step]]
        final_goal = path[-1].pose.position
        final_goal_xy = _transform_point(final_goal.x, final_goal.y)
        if not goal_positions:
            goal_positions.append(final_goal_xy)
        if (abs(goal_positions[-1][0] - final_goal_xy[0]) > 1e-3 or
                abs(goal_positions[-1][1] - final_goal_xy[1]) > 1e-3):
            goal_positions.append(final_goal_xy)
        if len(goal_positions) > 1:
            goal_positions = goal_positions[1:]
        self.mini_goals = goal_positions
        self.reached_goals.clear()
        self.delayed_goals.clear()
        self.blocked_goals.clear()
        self.goal_time_targets.clear()
        self.distances_from_start.clear()
        if not self.mini_goals:
            self.start_time = None
            return
        self.start_time = time.time()
        start_pos = path[0].pose.position
        start_xy = _transform_point(start_pos.x, start_pos.y)
        total_path_distance = 0.0
        for (x, y) in self.mini_goals:
            dx = x - start_xy[0]
            dy = y - start_xy[1]
            dist = np.hypot(dx, dy)
            self.distances_from_start.append(dist)
            total_path_distance = max(total_path_distance, dist)
            target_time = max(dist / self.estimated_speed, self.min_goal_time)
            self.goal_time_targets.append(target_time)
        est_total_time = total_path_distance / self.estimated_speed if self.estimated_speed > 0 else 0.0
        self.get_logger().info(f"Mini-goal plan loaded: {len(self.mini_goals)} goals, est time {est_total_time:.1f}s")

    def _on_map(self, msg: OccupancyGrid):
        self.map = msg

    def _apply_transform_xy(self, x, y, transform: TransformStamped):
        t = transform.transform.translation
        r = transform.transform.rotation
        yaw = quat_to_yaw(r.x, r.y, r.z, r.w)
        cos_y = np.cos(yaw)
        sin_y = np.sin(yaw)
        # Rotate then translate
        tx = cos_y * x - sin_y * y + t.x
        ty = sin_y * x + cos_y * y + t.y
        return tx, ty

    def _sim_time_msg(self, sim_t: float) -> TimeMsg:
        """Build a builtin_interfaces/Time from a float seconds timestamp."""
        t = TimeMsg()
        t.sec = int(sim_t)
        t.nanosec = int((sim_t - int(sim_t)) * 1e9)
        return t

    def _monotonic_sim_time(self) -> float:
        """
        Return a monotonic simulation time in seconds.
        Webots time can jump backwards on world reset; this applies an offset so stamps never go backwards.
        """
        raw = float(self.getTime())
        adjusted = raw + self._sim_time_offset
        if self._last_sim_time is not None and adjusted < (self._last_sim_time - 1e-6):
            # Time went backwards; shift forward so adjusted == last_sim_time.
            self._sim_time_offset += (self._last_sim_time - adjusted)
            adjusted = raw + self._sim_time_offset
        self._last_sim_time = adjusted
        return adjusted

    def _publish_clock(self, time_msg):
        clk = Clock()
        clk.clock = time_msg
        self.clock_pub.publish(clk)

    def _send_tf(self, transforms, static=False):
        """Publish TF(s) on global /tf or /tf_static."""
        if not isinstance(transforms, list):
            transforms = [transforms]
        msg = TFMessage(transforms=transforms)
        if static:
            self.tf_static_pub.publish(msg)
        else:
            self.tf_pub.publish(msg)

    def _publish_static_transforms(self):
        """Publish static transforms once (no map->odom here; AMCL should own map->odom)."""
        transforms = []

        # base_link -> scan
        laser_tf = TransformStamped()
        laser_tf.header.stamp = TimeMsg()  # static TF
        laser_tf.header.frame_id = self.base_frame
        laser_tf.child_frame_id = self.scan_frame
        laser_tf.transform.translation.x = self.laser_tx
        laser_tf.transform.translation.y = self.laser_ty
        laser_tf.transform.translation.z = self.laser_tz

        yaw = 3 * np.pi / 2
        cy = np.cos(yaw * 0.5)
        sy = np.sin(yaw * 0.5)
        laser_tf.transform.rotation.z = sy
        laser_tf.transform.rotation.w = cy

        transforms.append(laser_tf)

        # Optional alias for namespaced map topic frames (rarely needed).
        if self.namespaced_map_frame != self.map_frame:
            m = TransformStamped()
            m.header.stamp = TimeMsg()
            m.header.frame_id = self.map_frame
            m.child_frame_id = self.namespaced_map_frame
            m.transform.rotation.w = 1.0
            transforms.append(m)

        if transforms:
            self._send_tf(transforms, static=True)

    def _publish_seed_map_to_odom(self, stamp: TimeMsg):
        """
        Publish a temporary identity map->odom on /tf (dynamic) to keep the TF tree connected
        before AMCL is initialized. Stop once an initial pose is received.
        """
        if not self.seed_map_odom or self._initial_pose_received:
            return
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.rotation.w = 1.0
        self._send_tf(t, static=False)

    def _publish_scan(self, stamp, ranges=None):
        distances = ranges if ranges is not None else self.lidar.getRangeImage()
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self.scan_frame
        scan.angle_min = -self.fov * 0.5
        scan.angle_max =  self.fov * 0.5
        scan.angle_increment = self.fov / float(self.nb)
        scan.time_increment = 0.0
        scan.scan_time = self.scan_time
        scan.range_min = self.rmin
        scan.range_max = self.rmax
        # scan.ranges = [r if r > 0.0 else float('inf') for r in distances]
        # Reverse scan order to match ROS (CCW) convention
        scan.ranges = list(reversed([r if r > 0.0 else float('inf') for r in distances]))

        self.scan_pub.publish(scan)
        return distances

    def _publish_tf(self, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id  = self.base_frame

        # yaw_corrected = normalize_angle(self.yaw - np.pi)
        # cy = np.cos(yaw_corrected * 0.5)
        # sy = np.sin(yaw_corrected * 0.5)

        cy = np.cos(self.yaw * 0.5)
        sy = np.sin(self.yaw * 0.5)
        t.transform.translation.x = float(self.x)
        t.transform.translation.y = float(self.y)
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = sy
        t.transform.rotation.w = cy

        self._send_tf(t)



    
    def _publish_odom_and_js(
        self,
        stamp,
        left_pos,
        right_pos,
        cmd_v,
        cmd_w
    ) -> None:
        # yaw_corrected = normalize_angle(self.yaw - np.pi)
        # cy = np.cos(yaw_corrected * 0.5)
        # sy = np.sin(yaw_corrected * 0.5)

        cy = np.cos(self.yaw * 0.5)
        sy = np.sin(self.yaw * 0.5)

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.odom_frame
        od.child_frame_id  = self.base_frame
        od.pose.pose.position.x = float(self.x)
        od.pose.pose.position.y = float(self.y)
        od.pose.pose.orientation.x = 0.0
        od.pose.pose.orientation.y = 0.0
        od.pose.pose.orientation.z = sy
        od.pose.pose.orientation.w = cy
        od.twist.twist.linear.x  = float(cmd_v)
        od.twist.twist.angular.z = float(cmd_w)
        self.odom_pub.publish(od)

        js = JointState()
        js.header.stamp = stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [left_pos, right_pos]
        self.joint_pub.publish(js)

    def _detect_conflict_velocity(self, w_left, w_right):
        """
        Detect conflicts based on velocity (robot stalled or moving too slowly).
        Uses wheel angular speeds to compute linear/angular velocity estimates.
        """
        if self.goal_reached or (abs(self.fil_v) < 0.05 and abs(self.fil_w) < 0.05):
            self.conflict_counter["velocity"] = 0
            return False
        v_left = w_left * WHEEL_RAD
        v_right = w_right * WHEEL_RAD
        v = (v_left + v_right) / 2.0
        omega = (v_right - v_left) / TRACK_WIDTH
        if abs(v) < self.p_max_lin_vel / 10 and abs(omega) < self.p_max_angular_vel / 10:
            self.conflict_counter["velocity"] += 1
            if self.conflict_counter["velocity"] > self.conflict_threshold:
                return True
        else:
            self.conflict_counter["velocity"] = 0
        return False

    def _calc_remaining_path_length(self):
        """
        Approximate remaining path length from current pose to end of stored path.
        Uses nearest point on path to start the remaining distance calculation.
        """
        if not self.path_points:
            return None
        robot_pos = (self.x, self.y)
        # find nearest path index
        nearest_idx = 0
        best_d2 = float('inf')
        for i, (px, py) in enumerate(self.path_points):
            d2 = (px - robot_pos[0])**2 + (py - robot_pos[1])**2
            if d2 < best_d2:
                best_d2 = d2
                nearest_idx = i

        remaining = np.sqrt(best_d2)
        # add remaining path segments
        for a, b in zip(self.path_points[nearest_idx:], self.path_points[nearest_idx+1:]):
            remaining += np.hypot(b[0] - a[0], b[1] - a[1])
        return remaining

    def _detect_conflict_path_distance(self, previous_distance, current_distance):
        """
        Detect conflicts based on progress along the stored path.
        If the progress is less than a threshold, increment conflict counter.
        """
        if previous_distance is None or current_distance is None:
            return False
        # If we're effectively at goal, do not treat as conflict
        if current_distance < self.goal_threshold:
            return False
        # Grace period after receiving a path to allow orientation/initial commands
        if self.path_received_time and (time.time() - self.path_received_time) < self.path_progress_grace:
            return False
        # Only consider distance conflict when commanded to move forward
        if abs(self.fil_v) < 0.05:
            return False
        progress = previous_distance - current_distance
        if progress < self.progress_threshold:
            self.conflict_counter["distance"] += 1
            if self.conflict_counter["distance"] > self.conflict_threshold:
                return True
        else:
            self.conflict_counter["distance"] = 0
        return False

    # === Detection helpers from swap_controller_2 ( mini-goal timing) ===
    def _laser_conflict(self, ranges):
        if not ranges:
            return False
        inc = self.fov / float(self.nb)
        for i, r in enumerate(ranges):
            angle = -self.fov * 0.5 + i * inc
            if abs(angle) < self.forward_cone_angle * 0.5 and r < self.stop_threshold:
                return True
        return False

    def _is_in_obstacle(self, x, y):
        if not self.map:
            return False
        res = self.map.info.resolution
        origin = self.map.info.origin.position
        width = self.map.info.width
        height = self.map.info.height

        mx = int((x - origin.x) / res)
        my = int((y - origin.y) / res)
        if mx < 0 or mx >= width or my < 0 or my >= height:
            return False
        idx = my * width + mx
        val = self.map.data[idx]
        return val > 50

    def _check_mini_goals_progress(self):
        """
        Tracks mini-goal timing/obstacle conflicts (from swap_controller_2).
        Returns True while any outstanding mini-goal is delayed or blocked.
        """
        # Do not accumulate delays while already stopped/conflicted or not commanded to move.
        if self.overall_conflict_active or abs(self.fil_v) < 0.05:
            return False

        conflict = False
        if not self.mini_goals or self.start_time is None:
            return conflict

        now = time.time()
        for i, (gx, gy) in enumerate(self.mini_goals):
            if i in self.reached_goals:
                continue

            dist = np.hypot(gx - self.x, gy - self.y)

            if self.map and i not in self.blocked_goals and self._is_in_obstacle(gx, gy):
                self.get_logger().warn(
                    f"[v2] Mini-goal {i} blocked at ({gx:.2f}, {gy:.2f})"
                )
                self.blocked_goals.add(i)
                conflict = True

            if now - self.start_time > self.goal_time_targets[i] and i not in self.delayed_goals:
                self.get_logger().warn(
                    f"[v2] Mini-goal {i} delayed: exceeded target {self.goal_time_targets[i]:.1f}s"
                )
                self.delayed_goals.add(i)
                conflict = True

            if dist < self.reach_radius:
                label = chr(65 + i)
                dist_from_start = self.distances_from_start[i] if i < len(self.distances_from_start) else dist
                if i in self.delayed_goals:
                    self.get_logger().info(f"[v2] Reached delayed mini-goal {label} ({dist_from_start:.2f} m)")
                    self.delayed_goals.discard(i)
                else:
                    self.get_logger().info(f"[v2] Reached mini-goal {label} ({dist_from_start:.2f} m)")
                self.get_logger().info(f"[v2] Time from start: {now - self.start_time:.2f}s")
                self.reached_goals.add(i)

        outstanding_delays = any(i not in self.reached_goals for i in self.delayed_goals)
        outstanding_blocks = any(i not in self.reached_goals for i in self.blocked_goals)
        return conflict or outstanding_delays or outstanding_blocks

    # === Detection helper from swap_controller_1 (center/diagonal lidar gating) ===
    def _lidar_zone_conflict(self, ranges):
        """
        Detect conflicts based on v1-style lidar zones (center + diagonal).
        Returns: (conflict, full_block, reason)
            - conflict: True if any zone has enough hits (triggers filtered cmd)
            - full_block: True if BOTH center AND diagonal are blocked
            - reason: Description string
        """
        if not ranges:
            return False, False, ""

        # Wider center/diagonal zones for better detection.
        center_zone = [
            r for i, r in enumerate(ranges)
            if abs(normalize_angle(-self.fov / 2 + i * self.fov / self.nb + LIDAR_YAW_OFFSET)) < np.radians(15.0)
        ]
        diagonal_zone = [
            r for i, r in enumerate(ranges)
            if np.radians(15.0) <= abs(normalize_angle(-self.fov / 2 + i * self.fov / self.nb + LIDAR_YAW_OFFSET)) < np.radians(45.0)
        ]

        # More sensitive thresholds - trigger earlier.
        center_blocked = sum(r < 0.6 for r in center_zone)  # 60cm for center
        diagonal_blocked = sum(r < 0.5 for r in diagonal_zone)  # 50cm for diagonal

        center_partial = center_blocked >= 4
        diagonal_partial = diagonal_blocked >= 12

        conflict = center_partial or diagonal_partial
        full_block = center_partial and diagonal_partial

        if full_block:
            reason = f"[v1] FULL BLOCK - center hits={center_blocked}, diagonal hits={diagonal_blocked}"
        elif conflict:
            reason = f"[v1] center hits={center_blocked}, diagonal hits={diagonal_blocked}"
        else:
            reason = ""

        return conflict, full_block, reason



        # base_link -> base_scan stays as is (since it’s already correct)
    # ---------- main loop ----------
    def run(self):
        while self.step(self.time_step) != -1:
            rclpy.spin_once(self, timeout_sec=0.0)

            # 1) Build sim time and publish /clock
            sim_t = self._monotonic_sim_time()
            sim_time = self._sim_time_msg(sim_t)
            self._publish_clock(sim_time)

            # 2) Read lidar once (for v1 conflict + scan publish)
            ranges = None
            if sim_t >= self.tf_warmup_duration:
                ranges = self.lidar.getRangeImage()

            # 3) V1 conflict detection (switch to filtered cmd_vel on conflict)
            if self.cmd_vel_mode == "detection":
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
                    if v1_active != self.v1_conflict_active:
                        if v1_active and v1_msg:
                            self.get_logger().warn(f"{v1_msg} -> switching to cmd_vel_filtered")
                        elif not v1_active and self.v1_conflict_active:
                            self.get_logger().info("[v1] conflict cleared -> using cmd_vel")
                    self.v1_conflict_active = v1_active
                    self.v1_last_reason = v1_msg
                    self._publish_v1_conflict(self.v1_conflict_active)
                else:
                    self.v1_conflict_active = False
                    self.v1_last_reason = ""
                    self._publish_v1_conflict(False)
            else:
                self.v1_conflict_active = False
                self.v1_last_reason = ""
                self._publish_v1_conflict(False)

            # 4) Kinematics: determine wheel speeds from commands
            now = self.get_clock().now()
            use_filtered = (now - self.last_filt_time) <= self.cmd_timeout
            use_nominal = (now - self.last_nom_time) <= self.cmd_timeout

            if self.cmd_vel_mode == "baseline":
                if use_nominal:
                    v_exec = self.nom_v
                    w_exec = self.nom_w
                else:
                    v_exec = 0.0
                    w_exec = 0.0
            elif self.cmd_vel_mode == "livepoint":
                if use_filtered:
                    v_exec = self.fil_v
                    w_exec = self.fil_w
                else:
                    v_exec = 0.0
                    w_exec = 0.0
            else:
                if self.v1_conflict_active:
                    if use_filtered:
                        v_exec = self.fil_v
                        w_exec = self.fil_w
                    else:
                        # Conflict active but filtered is stale; stop for safety.
                        v_exec = 0.0
                        w_exec = 0.0
                else:
                    if use_nominal:
                        v_exec = self.nom_v
                        w_exec = self.nom_w
                    elif use_filtered:
                        v_exec = self.fil_v
                        w_exec = self.fil_w
                    else:
                        v_exec = 0.0
                        w_exec = 0.0

            # Hold motion until supervisor signals start (prevents early movement on stale goals).
            if self.wait_for_start and not self._start_allowed:
                v_exec = 0.0
                w_exec = 0.0

            v_l = v_exec - 0.5 * w_exec * TRACK_WIDTH
            v_r = v_exec + 0.5 * w_exec * TRACK_WIDTH
            w_l = max(-MAX_SPEED, min(MAX_SPEED, v_l / WHEEL_RAD))
            w_r = max(-MAX_SPEED, min(MAX_SPEED, v_r / WHEEL_RAD))

            # 5) Odometry integration with strong guards
            left_pos = right_pos = 0.0
            if self.encoders_ok:
                lp = finite(self.left_enc.getValue(), 0.0)
                rp = finite(self.right_enc.getValue(), 0.0)
                if not self.have_prev:
                    self.prev_left, self.prev_right = lp, rp
                    self.have_prev = True
                d_left  = (lp - self.prev_left)  * WHEEL_RAD
                d_right = (rp - self.prev_right) * WHEEL_RAD
                self.prev_left, self.prev_right = lp, rp

                d_s   = finite(0.5 * (d_left + d_right), 0.0)
                d_yaw = finite((d_right - d_left) / TRACK_WIDTH, 0.0)
                # ROTATION_SCALE = 14.6  # empirically calibrated
                # d_yaw = ROTATION_SCALE * (d_right - d_left) / TRACK_WIDTH


                self.yaw = normalize_angle(self.yaw + d_yaw)
                self.x  += d_s * np.cos(self.yaw)
                self.y  += d_s * np.sin(self.yaw)

                left_pos, right_pos = lp, rp
            else:
                # Fallback if no encoders
                self.yaw = normalize_angle(self.yaw + w_exec * self.dt)
                self.x   += v_exec * np.cos(self.yaw) * self.dt
                self.y   += v_exec * np.sin(self.yaw) * self.dt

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
