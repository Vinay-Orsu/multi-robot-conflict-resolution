#!/usr/bin/env python3

from controller import Robot
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster


def finite(x, default=0.0):
    """Return a finite float, or default if NaN/inf/exception."""
    try:
        xf = float(x)
    except Exception:
        return default
    if math.isnan(xf) or math.isinf(xf):
        return default
    return xf


MAX_SPEED   = 6.28        # Webots motor limit (rad/s)
WHEEL_RAD   = 0.03575     # m
TRACK_WIDTH = 0.233       # m


class TurtlebotController(Robot, Node):
    def __init__(self):
        # Webots part
        Robot.__init__(self)
        self.namespace = self.getName()  # e.g. "turtle0"

        # ROS 2 node (namespaced by robot name)
        Node.__init__(self, 'turtlebot_controller_ros', namespace=self.namespace)

        # Use simulation time (so Nav2 & SLAM use /clock)
        self.set_parameters([Parameter('use_sim_time', value=True)])

        # Frame IDs
        self.base_frame = f"{self.namespace}/base_link"
        self.odom_frame = f"{self.namespace}/odom"
        self.scan_frame = f"{self.namespace}/scan"
        self.map_frame  = "map"  # global frame for AMCL

        # Cmd state
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.cmd_timeout = Duration(seconds=0.5)

        # Webots timestep
        self.time_step = int(self.getBasicTimeStep()) or 64
        self.dt = self.time_step / 1000.0

        self.get_logger().info(f"{self.namespace} controller starting…")

        # ----- LIDAR -----
        self.lidar = self.getDevice('rplidar')
        self.lidar.enable(self.time_step)
        self.lidar.enablePointCloud()
        self.nb  = int(self.lidar.getHorizontalResolution())
        self.fov = float(self.lidar.getFov())
        self.rmin = float(self.lidar.getMinRange())
        self.rmax = float(self.lidar.getMaxRange())
        self.scan_time = self.dt

        # lidar pose relative to base_link
        self.laser_tx, self.laser_ty, self.laser_tz = 0.10, 0.00, 0.10

        # ----- Motors -----
        self.left_motor  = self.getDevice('left_wheel_joint')
        self.right_motor = self.getDevice('right_wheel_joint')
        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        # ----- Encoders -----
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
            self.get_logger().warn(
                f"{self.namespace}: encoders not available, falling back to integrating /cmd_vel."
            )

        # ----- ROS I/O -----
        self.cmd_sub   = self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.odom_pub  = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.scan_pub  = self.create_publisher(LaserScan, 'scan', 10)
        self.clock_pub = self.create_publisher(Clock, 'clock', 10)
        self.tf        = TransformBroadcaster(self)

        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.initialpose_sent = True

        # Pose state
        self.x   = 0.0
        self.y   = 0.0
        self.yaw = 0.0

        self.last_log_sec  = -1

    # ================== Callbacks & helpers ==================

    def _on_cmd(self, msg: Twist):
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    @staticmethod
    def _wrap(a):
        while a >  math.pi:
            a -= 2 * math.pi
        while a < -math.pi:
            a += 2 * math.pi
        return a

    def _sim_time_msg(self) -> Time:
        """Build a builtin_interfaces/Time from Webots simulation time."""
        sim_t = self.getTime()
        t = Time()
        t.sec = int(sim_t)
        t.nanosec = int((sim_t - int(sim_t)) * 1e9)
        return t

    def _publish_clock(self, time_msg: Time):
        """
        Publish /clock based on Webots simulation time.
        This drives all nodes that use use_sim_time=True.
        """
        clk = Clock()
        clk.clock = time_msg
        self.clock_pub.publish(clk)

    def _publish_scan(self, stamp: Time):
        distances = self.lidar.getRangeImage()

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

        # Reverse to follow ROS CCW convention
        scan.ranges = list(reversed([r if r > 0.0 else float('inf') for r in distances]))

        self.scan_pub.publish(scan)

    def _publish_tf_odom(self, stamp: Time):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id  = self.base_frame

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

    def _publish_tf_laser(self, stamp: Time):
        laser_tf = TransformStamped()
        laser_tf.header.stamp = stamp
        laser_tf.header.frame_id = self.base_frame
        laser_tf.child_frame_id  = self.scan_frame

        laser_tf.transform.translation.x = self.laser_tx
        laser_tf.transform.translation.y = self.laser_ty
        laser_tf.transform.translation.z = self.laser_tz

        # Laser pointing forward, no rotation
        #yaw = 0.0
        yaw = -math.pi/2  # if needed to rotate laser
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        laser_tf.transform.rotation.x = 0.0
        laser_tf.transform.rotation.y = 0.0
        laser_tf.transform.rotation.z = sy
        laser_tf.transform.rotation.w = cy

        self.tf.sendTransform(laser_tf)

    def _publish_odom_and_js(self, stamp: Time, left_pos, right_pos):
        cy = math.cos(self.yaw * 0.5)
        sy = math.sin(self.yaw * 0.5)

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
        od.twist.twist.linear.x  = float(self.cmd_v)
        od.twist.twist.angular.z = float(self.cmd_w)
        self.odom_pub.publish(od)

        js = JointState()
        js.header.stamp = stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [left_pos, right_pos]
        self.joint_pub.publish(js)

    def _publish_initial_pose_once(self, stamp: Time):
        if self.initialpose_sent:
            return
        # wait a bit for Nav2 to be ready
        if self.getTime() < 2.0:
            return

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        # Must match AMCL global_frame_id for this robot
        msg.header.frame_id = self.map_frame

        msg.pose.pose.position.x = float(self.x)
        msg.pose.pose.position.y = float(self.y)
        msg.pose.pose.position.z = 0.0

        cy = math.cos(self.yaw * 0.5)
        sy = math.sin(self.yaw * 0.5)
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = sy
        msg.pose.pose.orientation.w = cy

        msg.pose.covariance = [0.0] * 36
        msg.pose.covariance[0]  = 0.01   # var(x)
        msg.pose.covariance[7]  = 0.01   # var(y)
        msg.pose.covariance[35] = 0.05   # var(yaw)

        self.initialpose_pub.publish(msg)
        self.initialpose_sent = True
        self.get_logger().info(f"{self.namespace}: initial pose sent to AMCL")

    # ================== Main loop ==================

    def run(self):
        while self.step(self.time_step) != -1:
            # Let ROS pump callbacks
            rclpy.spin_once(self, timeout_sec=0.0)

            # 1) Build sim time once per step
            sim_time = self._sim_time_msg()

            # 2) Publish /clock
            self._publish_clock(sim_time)

            # 3) LIDAR
            self._publish_scan(sim_time)

            # 4) Compute wheel speeds from cmd_vel + timeout safety
            v_l = self.cmd_v - 0.5 * self.cmd_w * TRACK_WIDTH
            v_r = self.cmd_v + 0.5 * self.cmd_w * TRACK_WIDTH

            if (self.get_clock().now() - self.last_cmd_time) > self.cmd_timeout:
                v_l = 0.0
                v_r = 0.0

            w_l = max(-MAX_SPEED, min(MAX_SPEED, v_l / WHEEL_RAD))
            w_r = max(-MAX_SPEED, min(MAX_SPEED, v_r / WHEEL_RAD))

            self.left_motor.setVelocity(w_l)
            self.right_motor.setVelocity(w_r)

            # 5) Odometry integration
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

                self.yaw = self._wrap(self.yaw + d_yaw)
                self.x  += d_s * math.cos(self.yaw)
                self.y  += d_s * math.sin(self.yaw)

                left_pos, right_pos = lp, rp
            else:
                # Fallback if no encoders
                self.yaw = self._wrap(self.yaw + self.cmd_w * self.dt)
                self.x   += self.cmd_v * math.cos(self.yaw) * self.dt
                self.y   += self.cmd_v * math.sin(self.yaw) * self.dt

            # Guard against NaNs
            if not math.isfinite(self.yaw):
                self.yaw = 0.0
            if not math.isfinite(self.x):
                self.x = 0.0
            if not math.isfinite(self.y):
                self.y = 0.0

            # 6) TF + odom + initial pose
            self._publish_tf_odom(sim_time)
            self._publish_tf_laser(sim_time)
            self._publish_odom_and_js(sim_time, left_pos, right_pos)
            self._publish_initial_pose_once(sim_time)

            # 7) Simple heartbeat once per second
            sim_sec = int(self.getTime())
            if sim_sec != self.last_log_sec:
                # self.get_logger().info(
                #     f"{self.namespace}: t={self.getTime():.1f}s x={self.x:.2f} y={self.y:.2f} yaw={self.yaw:.2f}"
                # )
                self.last_log_sec = sim_sec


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
