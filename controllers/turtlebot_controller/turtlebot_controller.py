from __future__ import annotations

import math
from typing import List, Optional, Tuple

import numpy as np
from controller import Robot

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped, Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

# Local imports
from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config, get_configurations
from conflict_resolution_in_warehouse_robotics.utils.math import normalize_angle, finite


CONFIG = get_params_config()
DETECTION = get_configurations("detection")

LIDAR_YAW_OFFSET = math.pi / 2  # Adjusted for TurtleBot4


class TurtlebotController(Robot, Node):
    """
    Turtlebot controller for Webots + ROS 2.
    Publishes: odom, joint_states, scan, TF, /clock
    Subscribes: cmd_vel, cmd_vel_filtered, initialpose
    """

    # ---------------------- init ----------------------
    def __init__(self) -> None:
        Robot.__init__(self)
        self.namespace = self.getName()
        Node.__init__(self, "turtlebot_controller_ros", namespace=self.namespace)

        # Use simulation time (so Nav2/SLAM sync to /clock)
        self.set_parameters([Parameter("use_sim_time", value=True)])

        # Frames (namespaced by robot name)
        self.base_frame = f"{self.namespace}/base_link"
        self.odom_frame = f"{self.namespace}/odom"
        self.scan_frame = f"{self.namespace}/scan"
        self.map_frame = "map"
        self.namespaced_map_frame = f"{self.namespace}/map"

        # TF warmup
        self.tf_warmup_duration = 0.5
        self.seed_map_odom = self.declare_parameter("seed_map_odom", True).value
        self._initial_pose_received = False

        # Keep sim time monotonic even if Webots resets (prevents TF/scan drops)
        self._sim_time_offset = 0.0
        self._last_sim_time: Optional[float] = None

        # Match Webots world step
        self.time_step = int(self.getBasicTimeStep()) or 64
        self.dt = self.time_step / 1000.0

        # --- Robot kinematics constants ---
        self.max_speed = float(CONFIG["max_wheel_vel"])
        self.wheel_radius = float(CONFIG["robot_wheel_radius"])
        self.wheel_separation = float(CONFIG["robot_wheel_separation"])  # fixed spelling

        # --- Devices: lidar ---
        self.lidar = self.getDevice("rplidar")
        self.lidar.enable(self.time_step)
        self.lidar.enablePointCloud()
        self.nb = int(self.lidar.getHorizontalResolution())
        self.fov = float(self.lidar.getFov())
        self.rmin = float(self.lidar.getMinRange())
        self.rmax = float(self.lidar.getMaxRange())
        self.scan_time = self.dt

        # Lidar pose (match your PROTO if needed)
        self.laser_tx, self.laser_ty, self.laser_tz = 0.10, 0.00, 0.10

        # --- Devices: motors ---
        self.left_motor = self.getDevice("left_wheel_joint")
        self.right_motor = self.getDevice("right_wheel_joint")
        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        # --- Encoders (tolerate absence) ---
        self.encoders_ok = True
        try:
            self.left_enc = self.left_motor.getPositionSensor()
            self.right_enc = self.right_motor.getPositionSensor()
            self.left_enc.enable(self.time_step)
            self.right_enc.enable(self.time_step)
            self.prev_left = finite(self.left_enc.getValue(), 0.0)
            self.prev_right = finite(self.right_enc.getValue(), 0.0)
            self.have_prev = True
        except Exception:
            self.encoders_ok = False
            self.prev_left = 0.0
            self.prev_right = 0.0
            self.have_prev = False
            self.get_logger().warn(
                "Encoders not available; falling back to integrating cmd_vel_filtered for odometry."
            )

        # --- Cmd state ---
        self.nom_v = 0.0
        self.nom_w = 0.0
        self.fil_v = 0.0
        self.fil_w = 0.0
        self.last_nom_time = self.get_clock().now()
        self.last_filt_time = self.get_clock().now()
        self.cmd_timeout = Duration(seconds=0.5)

        # --- Detection params (flat keys) ---
        self._load_detection_params()

        # --- ROS I/O ---
        self.create_subscription(Twist, "cmd_vel", self._on_cmd_nominal, 10)
        self.create_subscription(Twist, "cmd_vel_filtered", self._on_cmd_filtered, 10)
        self.create_subscription(PoseWithCovarianceStamped, "initialpose", self._on_initialpose, 10)

        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self.scan_pub = self.create_publisher(LaserScan, "scan", 10)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.conflict_v1_pub = self.create_publisher(Bool, "conflict_v1_active", 10)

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

        self.tf_pub = self.create_publisher(TFMessage, "/tf", qos_profile=qos_tf)
        self.tf_static_pub = self.create_publisher(TFMessage, "/tf_static", qos_profile=qos_tf_static)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self._publish_static_transforms()

        # --- Pose state ---
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # --- V1 switching state ---
        self.v1_conflict_active = False
        self.v1_last_reason = ""
        self.v1_switch_cooldown = 0
        self.switch_blend_steps_left = 0
        self.prev_exec_v = 0.0
        self.prev_exec_w = 0.0
        self._last_pub_v1_conflict: Optional[bool] = None

        if CONFIG.get("verbose", False):
            self.get_logger().info(
                f"Frames: base={self.base_frame}, odom={self.odom_frame}, map={self.map_frame}, scan={self.scan_frame}"
            )

        # Optional: map/path hooks remain supported if you re-enable them later
        self.map: Optional[OccupancyGrid] = None
        self.path_points: List[Tuple[float, float]] = []
        self.path_received_time: Optional[float] = None

    # ---------------------- detection params ----------------------

    def _load_detection_params(self) -> None:
        # Angles (deg)
        self.center_half_angle_deg = float(DETECTION.get("center_half_angle_deg", 15.0))
        self.diagonal_min_angle_deg = float(DETECTION.get("diagonal_min_angle_deg", 15.0))
        self.diagonal_max_angle_deg = float(DETECTION.get("diagonal_max_angle_deg", 60.0))

        # Distances (m)
        self.center_distance = float(DETECTION.get("center_distance", 0.60))
        self.diagonal_distance = float(DETECTION.get("diagonal_distance", 0.50))
        self.close_distance = float(DETECTION.get("close_distance", 0.25))

        # Hit counts
        self.center_min_hits = int(DETECTION.get("center_min_hits", 4))
        self.diagonal_min_hits = int(DETECTION.get("diagonal_min_hits", 12))
        self.close_min_hits = int(DETECTION.get("close_min_hits", 4))

        # Ignore when rotating
        self.ignore_when_rotating = bool(DETECTION.get("ignore_when_rotating", True))
        self.rotation_linear_max = float(DETECTION.get("rotation_linear_max", 0.02))
        self.rotation_angular_min = float(DETECTION.get("rotation_angular_min", 0.10))

        # Switching
        self.switch_cooldown_steps = int(DETECTION.get("switch_cooldown_steps", 0))
        self.blend_old_weight = float(DETECTION.get("blend_old_weight", 0.8))
        self.blend_steps = int(DETECTION.get("blend_steps", 6))

        # Path/velocity conflict helpers (kept for completeness)
        self.min_forward_vel = float(DETECTION.get("min_forward_vel", 0.05))
        self.progress_threshold = float(DETECTION.get("progress_threshold", 0.01))
        self.progress_grace_time = float(DETECTION.get("progress_grace_time", 1.0))
        self.stall_divisor = float(DETECTION.get("stall_divisor", 10))

    # ---------------------- ROS callbacks ----------------------
    def _on_cmd_nominal(self, msg: Twist) -> None:
        self.nom_v = float(msg.linear.x)
        self.nom_w = float(msg.angular.z)
        self.last_nom_time = self.get_clock().now()

    def _on_cmd_filtered(self, msg: Twist) -> None:
        self.fil_v = float(msg.linear.x)
        self.fil_w = float(msg.angular.z)
        self.last_filt_time = self.get_clock().now()

    def _on_initialpose(self, _msg: PoseWithCovarianceStamped) -> None:
        if not self._initial_pose_received:
            self.get_logger().info("Initial pose received; disabling map->odom seeding so AMCL can own it.")
        self._initial_pose_received = True

    def _publish_v1_conflict(self, active: bool) -> None:
        """Publish conflict state only on edges."""
        if self._last_pub_v1_conflict is not None and active == self._last_pub_v1_conflict:
            return
        msg = Bool()
        msg.data = bool(active)
        self.conflict_v1_pub.publish(msg)
        self._last_pub_v1_conflict = bool(active)

    # ---------------------- time helpers ----------------------
    def _sim_time_msg(self, sim_t: float) -> TimeMsg:
        t = TimeMsg()
        t.sec = int(sim_t)
        t.nanosec = int((sim_t - int(sim_t)) * 1e9)
        return t

    def _monotonic_sim_time(self) -> float:
        raw = float(self.getTime())
        adjusted = raw + self._sim_time_offset
        if self._last_sim_time is not None and adjusted < (self._last_sim_time - 1e-6):
            self._sim_time_offset += (self._last_sim_time - adjusted)
            adjusted = raw + self._sim_time_offset
        self._last_sim_time = adjusted
        return adjusted

    def _publish_clock(self, time_msg: TimeMsg) -> None:
        clk = Clock()
        clk.clock = time_msg
        self.clock_pub.publish(clk)

    # ---------------------- TF helpers ----------------------
    def _send_tf(self, transforms, static: bool = False) -> None:
        if not isinstance(transforms, list):
            transforms = [transforms]
        msg = TFMessage(transforms=transforms)
        if static:
            self.tf_static_pub.publish(msg)
        else:
            self.tf_pub.publish(msg)

    def _publish_static_transforms(self) -> None:
        transforms: List[TransformStamped] = []

        # base_link -> scan
        laser_tf = TransformStamped()
        laser_tf.header.stamp = TimeMsg()  # static TF
        laser_tf.header.frame_id = self.base_frame
        laser_tf.child_frame_id = self.scan_frame
        laser_tf.transform.translation.x = float(self.laser_tx)
        laser_tf.transform.translation.y = float(self.laser_ty)
        laser_tf.transform.translation.z = float(self.laser_tz)

        yaw = 3 * np.pi / 2
        laser_tf.transform.rotation.z = float(np.sin(yaw * 0.5))
        laser_tf.transform.rotation.w = float(np.cos(yaw * 0.5))
        transforms.append(laser_tf)

        # Optional alias for namespaced map frame
        if self.namespaced_map_frame != self.map_frame:
            m = TransformStamped()
            m.header.stamp = TimeMsg()
            m.header.frame_id = self.map_frame
            m.child_frame_id = self.namespaced_map_frame
            m.transform.rotation.w = 1.0
            transforms.append(m)

        self._send_tf(transforms, static=True)

    def _publish_seed_map_to_odom(self, stamp: TimeMsg) -> None:
        if not self.seed_map_odom or self._initial_pose_received:
            return
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.rotation.w = 1.0
        self._send_tf(t, static=False)

    def _publish_tf(self, stamp: TimeMsg) -> None:
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame

        cy = np.cos(self.yaw * 0.5)
        sy = np.sin(self.yaw * 0.5)

        t.transform.translation.x = float(self.x)
        t.transform.translation.y = float(self.y)
        t.transform.translation.z = 0.0
        t.transform.rotation.z = float(sy)
        t.transform.rotation.w = float(cy)

        self._send_tf(t)

    # ---------------------- messages ----------------------
    def _publish_scan(self, stamp: TimeMsg, ranges: Optional[List[float]] = None) -> List[float]:
        distances = ranges if ranges is not None else self.lidar.getRangeImage()

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self.scan_frame
        scan.angle_min = -self.fov * 0.5
        scan.angle_max = self.fov * 0.5
        scan.angle_increment = self.fov / float(self.nb)
        scan.time_increment = 0.0
        scan.scan_time = float(self.scan_time)
        scan.range_min = float(self.rmin)
        scan.range_max = float(self.rmax)

        # Reverse scan order to match ROS (CCW) convention
        scan.ranges = list(reversed([r if r > 0.0 else float("inf") for r in distances]))
        self.scan_pub.publish(scan)
        return list(distances)

    def _publish_odom_and_js(
        self,
        stamp: TimeMsg,
        left_pos: float,
        right_pos: float,
        cmd_v: float,
        cmd_w: float,
    ) -> None:
        cy = np.cos(self.yaw * 0.5)
        sy = np.sin(self.yaw * 0.5)

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x = float(self.x)
        od.pose.pose.position.y = float(self.y)
        od.pose.pose.orientation.z = float(sy)
        od.pose.pose.orientation.w = float(cy)
        od.twist.twist.linear.x = float(cmd_v)
        od.twist.twist.angular.z = float(cmd_w)
        self.odom_pub.publish(od)

        js = JointState()
        js.header.stamp = stamp
        js.name = ["left_wheel_joint", "right_wheel_joint"]
        js.position = [float(left_pos), float(right_pos)]
        self.joint_pub.publish(js)

    # ---------------------- detection ----------------------
    def _lidar_zone_conflict(self, ranges: List[float]) -> Tuple[bool, bool, str]:
        """
        V1 lidar gating: center + diagonal + close.
        Returns: (conflict, full_block, reason)
        """
        if not ranges:
            return False, False, ""

        center_half = np.radians(self.center_half_angle_deg)
        diag_min = np.radians(self.diagonal_min_angle_deg)
        diag_max = np.radians(self.diagonal_max_angle_deg)

        # Precompute angles once
        inc = self.fov / float(self.nb)

        center_hits = 0
        diag_hits = 0
        close_hits = 0

        for i, r in enumerate(ranges):
            # Normalize angle into base frame with offset
            angle = normalize_angle(-self.fov * 0.5 + i * inc + LIDAR_YAW_OFFSET)
            aabs = abs(angle)

            if r < self.close_distance:
                close_hits += 1

            if aabs < center_half:
                if r < self.center_distance:
                    center_hits += 1
            elif diag_min <= aabs < diag_max:
                if r < self.diagonal_distance:
                    diag_hits += 1

        center_partial = center_hits >= self.center_min_hits
        diag_partial = diag_hits >= self.diagonal_min_hits
        close_partial = close_hits >= self.close_min_hits

        conflict = center_partial or diag_partial or close_partial
        full_block = center_partial and diag_partial

        if full_block:
            reason = f"[v1] FULL BLOCK center={center_hits} diag={diag_hits}"
        elif conflict:
            reason = f"[v1] center={center_hits} diag={diag_hits} close={close_hits}"
        else:
            reason = ""

        return conflict, full_block, reason

    # ---------------------- main loop ----------------------
    def run(self) -> None:
        while self.step(self.time_step) != -1:
            rclpy.spin_once(self, timeout_sec=0.0)

            # 1) Sim time + /clock
            sim_t = self._monotonic_sim_time()
            sim_time = self._sim_time_msg(sim_t)
            self._publish_clock(sim_time)

            # 2) Read lidar once (for v1 conflict + scan publish)
            ranges: Optional[List[float]] = None
            if sim_t >= self.tf_warmup_duration:
                ranges = list(self.lidar.getRangeImage())

            # 3) V1 conflict detection
            v1_active = False
            v1_msg = ""
            if ranges is not None:
                v1_conflict, v1_full_block, v1_msg = self._lidar_zone_conflict(ranges)

                if self.ignore_when_rotating:
                    rotating = (abs(self.nom_v) < self.rotation_linear_max) and (abs(self.nom_w) > self.rotation_angular_min)
                    if rotating:
                        v1_conflict, v1_full_block, v1_msg = False, False, ""

                v1_active = v1_conflict or v1_full_block

            # Debounce switching between cmd_vel and cmd_vel_filtered
            if self.v1_switch_cooldown > 0:
                self.v1_switch_cooldown -= 1

            switched_this_step = False
            if v1_active != self.v1_conflict_active and self.v1_switch_cooldown == 0:
                if v1_active and v1_msg:
                    self.get_logger().warn(f"{v1_msg} -> switching to cmd_vel_filtered")
                elif (not v1_active) and self.v1_conflict_active:
                    self.get_logger().info("[v1] conflict cleared -> using cmd_vel")

                self.v1_conflict_active = v1_active
                self.v1_switch_cooldown = self.switch_cooldown_steps
                switched_this_step = True

            if v1_active:
                # Keep cooldown topped up while conflict is active
                self.v1_switch_cooldown = self.switch_cooldown_steps

            self.v1_last_reason = v1_msg
            self._publish_v1_conflict(self.v1_conflict_active)

            if switched_this_step:
                self.switch_blend_steps_left = self.blend_steps

            # 4) Select command source
            now = self.get_clock().now()
            use_filtered = (now - self.last_filt_time) <= self.cmd_timeout
            use_nominal = (now - self.last_nom_time) <= self.cmd_timeout

            if self.v1_conflict_active:
                if use_filtered:
                    v_target, w_target = self.fil_v, self.fil_w
                else:
                    v_target, w_target = 0.0, 0.0  # filtered stale => stop
            else:
                if use_nominal:
                    v_target, w_target = self.nom_v, self.nom_w
                elif use_filtered:
                    v_target, w_target = self.fil_v, self.fil_w
                else:
                    v_target, w_target = 0.0, 0.0

            # 4b) Blend during switching to avoid flapping jerk
            v_exec, w_exec = v_target, w_target
            if self.switch_blend_steps_left > 0:
                old_w = float(np.clip(self.blend_old_weight, 0.0, 0.99))
                new_w = 1.0 - old_w
                v_exec = old_w * self.prev_exec_v + new_w * v_target
                w_exec = old_w * self.prev_exec_w + new_w * w_target
                self.switch_blend_steps_left -= 1

            self.prev_exec_v, self.prev_exec_w = v_exec, w_exec

            # 5) Convert (v,w) to wheel angular speeds
            v_l = v_exec - 0.5 * w_exec * self.wheel_separation
            v_r = v_exec + 0.5 * w_exec * self.wheel_separation
            w_l = float(np.clip(v_l / self.wheel_radius, -self.max_speed, self.max_speed))
            w_r = float(np.clip(v_r / self.wheel_radius, -self.max_speed, self.max_speed))

            # 6) Odometry integration
            left_pos = right_pos = 0.0
            if self.encoders_ok:
                lp = finite(self.left_enc.getValue(), 0.0)
                rp = finite(self.right_enc.getValue(), 0.0)

                if not self.have_prev:
                    self.prev_left, self.prev_right = lp, rp
                    self.have_prev = True

                d_left = (lp - self.prev_left) * self.wheel_radius
                d_right = (rp - self.prev_right) * self.wheel_radius
                self.prev_left, self.prev_right = lp, rp

                d_s = finite(0.5 * (d_left + d_right), 0.0)
                d_yaw = finite((d_right - d_left) / self.wheel_separation, 0.0)

                self.yaw = normalize_angle(self.yaw + d_yaw)
                self.x += d_s * float(np.cos(self.yaw))
                self.y += d_s * float(np.sin(self.yaw))

                left_pos, right_pos = lp, rp
            else:
                # Fallback: integrate filtered command
                self.yaw = normalize_angle(self.yaw + self.fil_w * self.dt)
                self.x += self.fil_v * float(np.cos(self.yaw)) * self.dt
                self.y += self.fil_v * float(np.sin(self.yaw)) * self.dt

            # Final sanitize
            if not np.isfinite(self.yaw):
                self.yaw = 0.0
            if not np.isfinite(self.x):
                self.x = 0.0
            if not np.isfinite(self.y):
                self.y = 0.0

            # 7) TF + messages (TF before scan so filters have data)
            self._publish_seed_map_to_odom(sim_time)
            self._publish_tf(sim_time)
            self._publish_odom_and_js(sim_time, left_pos, right_pos, v_exec, w_exec)

            if sim_t >= self.tf_warmup_duration:
                ranges = self._publish_scan(sim_time, ranges)

            # 8) Drive motors
            self.left_motor.setVelocity(w_l)
            self.right_motor.setVelocity(w_r)


def main() -> None:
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