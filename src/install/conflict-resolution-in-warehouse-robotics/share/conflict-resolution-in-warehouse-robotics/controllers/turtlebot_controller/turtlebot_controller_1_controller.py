# controller with safteyregion
from controller import Robot
import math, time

# ==== ROS 2 bits ====
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from rclpy.duration import Duration  # at top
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
LIDAR_YAW_OFFSET = -math.pi / 2  # lidar is mounted 90° clockwise relative to base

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
        self.odom_pub  = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.scan_pub  = self.create_publisher(LaserScan, '/scan', 10)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.tf        = TransformBroadcaster(self)

        # Pose state
        self.x = 0.0; self.y = 0.0; self.yaw = 0.0
        self.last_log_sec = -1
        self.sent_static_tf = False

    # ---------- ROS callback ----------
    def _on_cmd(self, msg):
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    # ---------- helpers ----------
    @staticmethod
    def _wrap(a):
        while a >  math.pi: a -= 2*math.pi
        while a < -math.pi: a += 2*math.pi
        return a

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



        # base_link -> base_scan stays as is (since it’s already correct)
    # ---------- main loop ----------
    def run(self):
        while self.step(self.time_step) != -1:
            rclpy.spin_once(self, timeout_sec=0.0)

            # 1) CLOCK first
            now = self._publish_clock()

            # 2) LIDAR
            _ = self._publish_scan(now)

            # 3) Kinematics: /cmd_vel -> wheel angular speeds (rad/s)
            v_l = self.cmd_v - 0.5 * self.cmd_w * TRACK_WIDTH
            v_r = self.cmd_v + 0.5 * self.cmd_w * TRACK_WIDTH
            w_l = max(-MAX_SPEED, min(MAX_SPEED, v_l / WHEEL_RAD))
            w_r = max(-MAX_SPEED, min(MAX_SPEED, v_r / WHEEL_RAD))
            
            v_l = self.cmd_v - 0.5 * self.cmd_w * TRACK_WIDTH
            v_r = self.cmd_v + 0.5 * self.cmd_w * TRACK_WIDTH
            if (self.get_clock().now() - self.last_cmd_time) > self.cmd_timeout:
                v_l = 0.0; v_r = 0.0
                
            # 4) Drive motors (safety gating can be re-enabled later)
            # self.left_motor.setVelocity(w_l)
            # self.right_motor.setVelocity(w_r)
            # 4) Safety / Conflict Detection Layer
            ranges = self.lidar.getRangeImage()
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
            self.in_conflict = center_blocked >= 2 or diagonal_blocked >= 6

            if self.in_conflict:
                self.left_motor.setVelocity(0.0)
                self.right_motor.setVelocity(0.0)
                self.get_logger().warn(" Conflict detected — robot stopped.")
            else:
                self.left_motor.setVelocity(w_l)
                self.right_motor.setVelocity(w_r)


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
