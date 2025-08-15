import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import LaserScan
import math


class LocalExplorer(Node):
    def __init__(self):
        super().__init__('local_explorer')

        # Subscribers
        self.create_subscription(Path, '/plan', self.path_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Timer
        self.timer = self.create_timer(0.1, self.control_loop)

        # State
        self.global_path = []
        self.mini_goal_idx = 0
        self.pose = None
        self.laser_ranges = []

        # Parameters
        self.stop_threshold = 0.3  # meters
        self.forward_cone_angle = math.radians(30)  # ±15°
        self.mini_goal_spacing = 0.5  # meters

    def path_callback(self, msg: Path):
        self.global_path = self.extract_mini_goals(msg.poses)
        self.mini_goal_idx = 0
        self.get_logger().info(f"Received path with {len(self.global_path)} waypoints → {len(self.global_path)} mini-goals")

    def scan_callback(self, msg: LaserScan):
        self.laser_ranges = msg.ranges
        self.scan_angle_min = msg.angle_min
        self.scan_angle_max = msg.angle_max
        self.scan_angle_increment = msg.angle_increment

    def odom_callback(self, msg: Odometry):
        self.pose = msg.pose.pose

    def extract_mini_goals(self, poses):
        mini_goals = []
        last_pos = None
        for pose in poses:
            x = pose.pose.position.x
            y = pose.pose.position.y
            if last_pos is None or self.distance(x, y, *last_pos) > self.mini_goal_spacing:
                mini_goals.append((x, y))
                last_pos = (x, y)
        return mini_goals

    def control_loop(self):
        if not self.pose or not self.global_path or self.mini_goal_idx >= len(self.global_path):
            return

        if self.is_conflict_detected():
            self.stop_robot()
            self.get_logger().info("Conflict detected: stopped")
            return

        # Move toward current mini-goal
        goal_x, goal_y = self.global_path[self.mini_goal_idx]
        robot_x = self.pose.position.x
        robot_y = self.pose.position.y
        dx = goal_x - robot_x
        dy = goal_y - robot_y
        distance = math.hypot(dx, dy)

        if distance < 0.2:
            self.get_logger().info(f"Reached mini-goal {self.mini_goal_idx + 1}")
            self.mini_goal_idx += 1
            self.stop_robot()
            return

        angle_to_goal = math.atan2(dy, dx)
        yaw = self.get_yaw_from_quaternion(self.pose.orientation)
        angle_diff = self.normalize_angle(angle_to_goal - yaw)

        twist = Twist()
        twist.linear.x = 0.3
        twist.angular.z = angle_diff * 1.5
        self.cmd_pub.publish(twist)

    def is_conflict_detected(self):
        if not self.laser_ranges:
            return False
        conflict = False
        for i, r in enumerate(self.laser_ranges):
            angle = self.scan_angle_min + i * self.scan_angle_increment
            if abs(angle) < self.forward_cone_angle / 2.0 and r < self.stop_threshold:
                conflict = True
                break
        return conflict

    def stop_robot(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_pub.publish(twist)

    def distance(self, x1, y1, x2, y2):
        return math.hypot(x2 - x1, y2 - y1)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    def get_yaw_from_quaternion(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = LocalExplorer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

