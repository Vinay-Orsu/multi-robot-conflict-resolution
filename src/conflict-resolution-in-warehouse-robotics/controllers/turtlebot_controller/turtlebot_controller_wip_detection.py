#wip detection
from controller import Robot
import math, time

# ==== ROS 2 bits ====
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from sensor_msgs.msg import JointState, LaserScan
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from rclpy.duration import Duration  # at top
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatusArray, GoalStatus
from rclpy.time import Time
# ----- helpers -----
def finite(x, default=0.0):
    try:
        xf = float(x)
    except Exception:
        return default
    if math.isnan(xf) or math.isinf(xf):
        return default
    return xf

MAX_SPEED   = 6.28          # rad/s (Webots motor limit)
# WHEEL_RAD   = 0.033         # m
# TRACK_WIDTH = 0.160         # m

WHEEL_RAD = 0.03575
TRACK_WIDTH  = 0.233

BASE_FRAME  = "base_link"
ODOM_FRAME  = "odom"
SCAN_FRAME  = "base_scan"   # frame for /scan
LIDAR_YAW_OFFSET = 0.0


class SwapController(Robot, Node):
    def __init__(self):
        Robot.__init__(self)
        Node.__init__(self, 'swap_controller_ros')
        self.last_cmd_time = self.get_clock().now()
        self.cmd_timeout = Duration(seconds=0.5)
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        # Use simulation time (so Nav2/SLAM sync to /clock)
        self.set_parameters([Parameter('use_sim_time', value=True)])

        # Match Webots world step
        self.time_step = int(self.getBasicTimeStep()) or 64
        self.dt = self.time_step / 1000.0

        self.get_logger().info("SwapController starting up…")
        print("Devices on this robot:")
        for i in range(self.getNumberOfDevices()):
            print(f" - {self.getDeviceByIndex(i).getName()}")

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
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.cmd_sub   = self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.path_sub  = self.create_subscription(Path, '/plan', self._on_path, 10)
        self.map_sub   = self.create_subscription(OccupancyGrid, '/map', self._on_map, 10)
        self.odom_pub  = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.scan_pub  = self.create_publisher(LaserScan, '/scan', 10)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.tf        = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Nav2 NavigateToPose status listener (use action status to mark goal reached)
        self.nav_status_sub = self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status', self._on_nav_status, 10
        )
        self.nav_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # Pose state
        self.x = 0.0; self.y = 0.0; self.yaw = 0.0
        self.last_log_sec = -1
        self.sent_static_tf = False
        # Conflict detection (from robot.py, adapted for this ROS driver)
        self.conflict_counter = {"distance": 0, "velocity": 0}
        self.conflict_threshold = 10
        self.progress_threshold = 0.01  # meters of forward progress required
        self.p_max_lin_vel = MAX_SPEED * WHEEL_RAD
        self.p_max_angular_vel = (2 * MAX_SPEED * WHEEL_RAD) / TRACK_WIDTH
        self.conflict_active = False
        self.conflict_reason = None
        self.goal_reached = False
        # Align with Nav2 goal checker tolerances (nav2_params_2.yaml general_goal_checker)
        self.goal_threshold = 0.25  # meters to declare goal reached
        self.goal_release_threshold = 0.30  # meters to exit goal state
        self.path_points = []
        self.prev_remaining_distance = None
        self.path_received_time = None
        self.path_progress_grace = 2.0  # seconds to allow initial orientation before checking progress
        # Conflict detection (v2 laser + mini-goals)
        self.stop_threshold = 0.3
        self.forward_cone_angle = math.radians(30)
        self.laser_conflict_active = False
        self.num_mini_goals = 10
        self.reach_radius = 0.3
        self.estimated_speed = 0.25
        self.min_goal_time = 0.5
        self.mini_goals = []
        self.goal_time_targets = []
        self.distances_from_start = []
        self.reached_goals = set()
        self.delayed_goals = set()
        self.blocked_goals = set()
        self.start_time = None
        self.map = None
        # Majority voting bookkeeping
        self.detector_flags = {"v1": False, "v2": False, "v3": False}
        self.detector_messages = {"v1": "", "v2": "", "v3": ""}
        self.overall_conflict_active = False
        self.last_goal_pose = None
        self.last_path_length = None
        self.last_path_sig_time = 0.0
        self.get_logger().info("Conflict detection voting active (v1 lidar zones, v2 cone/mini-goals, v3 velocity/path).")

    # ---------- ROS callback ----------
    def _on_cmd(self, msg):
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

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
        if path_frame != ODOM_FRAME:
            try:
                transform = self.tf_buffer.lookup_transform(ODOM_FRAME, path_frame, Time())
            except Exception as e:
                self.get_logger().warn(f"Could not transform path {path_frame}->{ODOM_FRAME}; using raw points. ({e})")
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
            total_len += math.hypot(bx - ax, by - ay)
        same_goal = (
            self.last_goal_pose
            and math.hypot(goal_x - self.last_goal_pose[0], goal_y - self.last_goal_pose[1]) < 0.05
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
            if last_x is None or math.hypot(x - last_x, y - last_y) >= min_spacing:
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
            dist = math.hypot(dx, dy)
            self.distances_from_start.append(dist)
            total_path_distance = max(total_path_distance, dist)
            target_time = max(dist / self.estimated_speed, self.min_goal_time)
            self.goal_time_targets.append(target_time)
        est_total_time = total_path_distance / self.estimated_speed if self.estimated_speed > 0 else 0.0
        self.get_logger().info(f"Mini-goal plan loaded: {len(self.mini_goals)} goals, est time {est_total_time:.1f}s")

    def _on_map(self, msg: OccupancyGrid):
        self.map = msg

    # ---------- helpers ----------
    @staticmethod
    def _wrap(a):
        while a >  math.pi: a -= 2*math.pi
        while a < -math.pi: a += 2*math.pi
        return a

    @staticmethod
    def _quat_to_yaw(qx, qy, qz, qw):
        # Planar yaw extraction (ignores roll/pitch; safe for Nav2 map->odom)
        return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

    def _apply_transform_xy(self, x, y, transform: TransformStamped):
        t = transform.transform.translation
        r = transform.transform.rotation
        yaw = self._quat_to_yaw(r.x, r.y, r.z, r.w)
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        # Rotate then translate
        tx = cos_y * x - sin_y * y + t.x
        ty = sin_y * x + cos_y * y + t.y
        return tx, ty

    def _publish_clock(self):
        sim_t = self.getTime()    # Webots sim time (seconds)
        clk = Clock()
        clk.clock.sec = int(sim_t)
        clk.clock.nanosec = int((sim_t - int(sim_t)) * 1e9)
        self.clock_pub.publish(clk)
        return self.get_clock().now().to_msg()

    def _publish_scan(self, stamp):
        distances = self.lidar.getRangeImage()
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = SCAN_FRAME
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

    # def _publish_tf(self, stamp):
    #     # odom -> base_link
    #     t = TransformStamped()
    #     t.header.stamp = stamp
    #     t.header.frame_id = ODOM_FRAME
    #     t.child_frame_id  = BASE_FRAME
    #     cy = math.cos(self.yaw * 0.5); sy = math.sin(self.yaw * 0.5)
    #     t.transform.translation.x = float(self.x)
    #     t.transform.translation.y = float(self.y)
    #     t.transform.translation.z = 0.0
    #     t.transform.rotation.z = sy
    #     t.transform.rotation.w = cy
    #     self.tf.sendTransform(t)

    #     # base_link -> base_scan
    #     ls = TransformStamped()
    #     ls.header.stamp = stamp
    #     ls.header.frame_id = BASE_FRAME
    #     ls.child_frame_id  = SCAN_FRAME
    #     ls.transform.translation.x = self.laser_tx
    #     ls.transform.translation.y = self.laser_ty
    #     ls.transform.translation.z = self.laser_tz
    #     ls.transform.rotation.w = 1.0
    #     self.tf.sendTransform(ls)

    # def _publish_odom_and_js(self, stamp, left_pos, right_pos):
    #     cy = math.cos(self.yaw * 0.5); sy = math.sin(self.yaw * 0.5)
    #     od = Odometry()
    #     od.header.stamp = stamp
    #     od.header.frame_id = ODOM_FRAME
    #     od.child_frame_id  = BASE_FRAME
    #     od.pose.pose.position.x = float(self.x)
    #     od.pose.pose.position.y = float(self.y)
    #     od.pose.pose.orientation.z = sy
    #     od.pose.pose.orientation.w = cy
    #     od.twist.twist.linear.x  = float(self.cmd_v)
    #     od.twist.twist.angular.z = float(self.cmd_w)
    #     self.odom_pub.publish(od)

    #     js = JointState()
    #     js.header.stamp = stamp
    #     js.name = ['left_wheel_joint', 'right_wheel_joint']
    #     js.position = [left_pos, right_pos]
    #     self.joint_pub.publish(js)

    def _publish_tf(self, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = ODOM_FRAME
        t.child_frame_id  = BASE_FRAME

        # yaw_corrected = self._wrap(self.yaw - math.pi)
        # cy = math.cos(yaw_corrected * 0.5)
        # sy = math.sin(yaw_corrected * 0.5)

        cy = math.cos(self.yaw * 0.5)
        sy = math.sin(self.yaw * 0.5)
        t.transform.translation.x = float(self.x)
        t.transform.translation.y = float(self.y)
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = sy
        t.transform.rotation.w = cy

        self.tf.sendTransform(t)



    
    def _publish_odom_and_js(self, stamp, left_pos, right_pos):
        # yaw_corrected = self._wrap(self.yaw - math.pi)
        # cy = math.cos(yaw_corrected * 0.5)
        # sy = math.sin(yaw_corrected * 0.5)

        cy = math.cos(self.yaw * 0.5)
        sy = math.sin(self.yaw * 0.5)

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = ODOM_FRAME
        od.child_frame_id  = BASE_FRAME
        od.pose.pose.position.x = float(self.x)
        od.pose.pose.position.y = float(self.y)
        od.pose.pose.orientation.x = 0.0
        od.pose.pose.orientation.y = 0.0
        od.pose.pose.orientation.z = sy
        od.pose.pose.orientation.w = cy
        od.twist.twist.linear.x  = float(self.cmd_v)
        od.twist.twist.angular.z = float(self.cmd_w)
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
        if self.goal_reached or (abs(self.cmd_v) < 0.05 and abs(self.cmd_w) < 0.05):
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

        remaining = math.sqrt(best_d2)
        # add remaining path segments
        for a, b in zip(self.path_points[nearest_idx:], self.path_points[nearest_idx+1:]):
            remaining += math.hypot(b[0] - a[0], b[1] - a[1])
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
        if abs(self.cmd_v) < 0.05:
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
        if self.overall_conflict_active or abs(self.cmd_v) < 0.05:
            return False

        conflict = False
        if not self.mini_goals or self.start_time is None:
            return conflict

        now = time.time()
        for i, (gx, gy) in enumerate(self.mini_goals):
            if i in self.reached_goals:
                continue

            dist = math.hypot(gx - self.x, gy - self.y)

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
        if not ranges:
            return False, ""
        center_zone = [
            r for i, r in enumerate(ranges)
            if abs(self._wrap(-self.fov / 2 + i * self.fov / self.nb + LIDAR_YAW_OFFSET)) < math.radians(1.0)
        ]
        diagonal_zone = [
            r for i, r in enumerate(ranges)
            if math.radians(1.0) <= abs(self._wrap(-self.fov / 2 + i * self.fov / self.nb + LIDAR_YAW_OFFSET)) < math.radians(10.0)
        ]

        center_blocked = sum(r < 0.4 for r in center_zone)
        diagonal_blocked = sum(r < 0.2 for r in diagonal_zone)
        conflict = center_blocked >= 2 or diagonal_blocked >= 6
        reason = f"[v1] center hits={center_blocked}, diagonal hits={diagonal_blocked}" if conflict else ""
        return conflict, reason



        # base_link -> base_scan stays as is (since it’s already correct)
    # ---------- main loop ----------
    def run(self):
        while self.step(self.time_step) != -1:
            rclpy.spin_once(self, timeout_sec=0.0)

            # 1) CLOCK first
            now = self._publish_clock()

            # 2) LIDAR
            ranges = self._publish_scan(now)

            # 3) Kinematics: /cmd_vel -> wheel angular speeds (rad/s)
            v_l = self.cmd_v - 0.5 * self.cmd_w * TRACK_WIDTH
            v_r = self.cmd_v + 0.5 * self.cmd_w * TRACK_WIDTH
            if (self.get_clock().now() - self.last_cmd_time) > self.cmd_timeout:
                v_l = 0.0; v_r = 0.0
            w_l = max(-MAX_SPEED, min(MAX_SPEED, v_l / WHEEL_RAD))
            w_r = max(-MAX_SPEED, min(MAX_SPEED, v_r / WHEEL_RAD))
            velocity_conflict = self._detect_conflict_velocity(w_l, w_r)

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


                self.yaw = self._wrap(self.yaw + d_yaw)
                self.x  += d_s * math.cos(self.yaw)
                self.y  += d_s * math.sin(self.yaw)

                left_pos, right_pos = lp, rp
            else:
                # Fallback if no encoders
                self.yaw = self._wrap(self.yaw + self.cmd_w * self.dt)
                self.x   += self.cmd_v * math.cos(self.yaw) * self.dt
                self.y   += self.cmd_v * math.sin(self.yaw) * self.dt

            # Final sanitize (no NaNs in TF/quaternions)
            if not math.isfinite(self.yaw): self.yaw = 0.0
            if not math.isfinite(self.x):   self.x   = 0.0
            if not math.isfinite(self.y):   self.y   = 0.0
            
            # if abs(self.x) < 0.01 and abs(self.y) < 0.01 and abs(self.yaw) < 0.01:
            #     self.get_logger().warn("⚠️ Odometry appears to have reset to origin!")


            # 6) TF + messages
            self._publish_tf(now)
            # 2b) Static TF: base_link -> base_scan
            # 2b) Static TF: base_link -> base_scan
            laser_tf = TransformStamped()
            laser_tf.header.stamp = now
            laser_tf.header.frame_id = BASE_FRAME
            laser_tf.child_frame_id = SCAN_FRAME
            laser_tf.transform.translation.x = self.laser_tx
            laser_tf.transform.translation.y = self.laser_ty
            laser_tf.transform.translation.z = self.laser_tz

            # Rotate 180° around Z if lidar faces backward
            # below working for SLAM
            # ---
            yaw = 3*math.pi/2
            # yaw = 0
            cy = math.cos(yaw * 0.5)
            sy = math.sin(yaw * 0.5)
            laser_tf.transform.rotation.x = 0.0
            laser_tf.transform.rotation.y = 0.0
            laser_tf.transform.rotation.z = sy
            laser_tf.transform.rotation.w = cy
            # ---
            # Rotate 180° around X to flip z-down to z-up (LiDAR mounted sideways)
            # roll = 0 #math.pi
            # pitch = 0.0
            # yaw = math.pi / 2   # rotate 90° about Z so right-facing lidar looks forward

            # cy = math.cos(yaw * 0.5)
            # sy = math.sin(yaw * 0.5)
            # cp = math.cos(pitch * 0.5)
            # sp = math.sin(pitch * 0.5)
            # cr = math.cos(roll * 0.5)
            # sr = math.sin(roll * 0.5)

            # laser_tf.transform.rotation.w = cr * cp * cy + sr * sp * sy
            # laser_tf.transform.rotation.x = sr * cp * cy - cr * sp * sy
            # laser_tf.transform.rotation.y = cr * sp * cy + sr * cp * sy
            # laser_tf.transform.rotation.z = cr * cp * sy - sr * sp * cy


            self.tf.sendTransform(laser_tf)
            # if not self.sent_static_tf:
            #     self.tf.sendTransform(laser_tf)
            #     self.sent_static_tf = True


            self._publish_odom_and_js(now, left_pos, right_pos)

            # 7) Heartbeat once per second
            sim_sec = int(self.getTime())
            if sim_sec != self.last_log_sec:
                self.get_logger().info(f"t={self.getTime():.1f}s v={self.cmd_v:.2f} w={self.cmd_w:.2f} "
                                       f"x={self.x:.2f} y={self.y:.2f} yaw={self.yaw:.2f}")
                self.last_log_sec = sim_sec

            # Path progress conflict detection (distance-based) -- v3 part
            current_distance = self._calc_remaining_path_length()
            if current_distance is not None and current_distance < self.goal_threshold:
                if not self.goal_reached:
                    self.get_logger().info("Goal reached. Stopping robot.")
                    self.goal_reached = True
                self.conflict_counter["distance"] = 0
                self.conflict_counter["velocity"] = 0
                self.prev_remaining_distance = current_distance
                w_l = w_r = 0.0
            elif current_distance is not None and current_distance > self.goal_release_threshold:
                self.goal_reached = False

            if current_distance is None:
                distance_conflict = False
            else:
                distance_conflict = self._detect_conflict_path_distance(self.prev_remaining_distance, current_distance)
            self.prev_remaining_distance = current_distance

            # --- Per-detector flags ---
            # v1: center/diagonal lidar gate
            v1_conflict, v1_msg = self._lidar_zone_conflict(ranges)
            # v2: laser forward cone + mini-goal timing/obstacle
            v2_laser_conflict = self._laser_conflict(ranges)
            if v2_laser_conflict and not self.laser_conflict_active:
                self.get_logger().warn("[v2] Laser conflict: obstacle ahead.")
                self.laser_conflict_active = True
            elif not v2_laser_conflict and self.laser_conflict_active:
                self.get_logger().info("[v2] Obstacle cleared.")
                self.laser_conflict_active = False
            v2_progress_conflict = self._check_mini_goals_progress()
            v2_conflict = v2_laser_conflict or v2_progress_conflict

            # v3: velocity stall OR insufficient path progress
            v3_conflict = velocity_conflict or distance_conflict
            v3_msg = "[v3] velocity stall" if velocity_conflict else ""
            if distance_conflict:
                v3_msg = "[v3] insufficient path progress"

            self.detector_flags["v1"] = v1_conflict
            self.detector_flags["v2"] = v2_conflict
            self.detector_flags["v3"] = v3_conflict
            self.detector_messages["v1"] = v1_msg
            self.detector_messages["v2"] = "[v2] mini-goal conflict" if v2_conflict else ""
            self.detector_messages["v3"] = v3_msg

            votes = sum(1 for v in self.detector_flags.values() if v)
            if self.goal_reached:
                w_l = w_r = 0.0
            elif votes >= 2:
                w_l = w_r = 0.0
                if not self.overall_conflict_active:
                    reasons = ", ".join([m for m in self.detector_messages.values() if m])
                    self.get_logger().warn(f"Conflict (votes {votes}/3). Stopping robot. Reasons: {reasons}")
                    self.overall_conflict_active = True
            elif self.overall_conflict_active and votes < 2:
                self.get_logger().info("Conflicts cleared (below 2/3). Resuming commands.")
                self.overall_conflict_active = False

            # 8) Drive motors after voting
            self.left_motor.setVelocity(w_l)
            self.right_motor.setVelocity(w_r)

def main():
    if not rclpy.ok():
        rclpy.init(args=None)
    ctrl = SwapController()
    try:
        ctrl.run()
    finally:
        ctrl.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
