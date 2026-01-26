#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

# ---------------- PARAMETERS ----------------
STATIC_VEL_THRESH = 0.05     # m/s (below this = static)
CLUSTER_DIST = 0.35          # meters
PRINT_RATE = 1.0             # seconds
DT_EST = 0.1                 # velocity estimation window

# -------------------------------------------

def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a

def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z),
        1.0 - 2.0 * (q.z * q.z)
    )

class NeighborEstimator(Node):
    def __init__(self):
        super().__init__("neighbor_estimator")

        self.sub_scan = self.create_subscription(
            LaserScan, "/scan", self.scan_cb, 10
        )
        self.sub_odom = self.create_subscription(
            Odometry, "/odom", self.odom_cb, 10
        )

        self.pub_cmd = self.create_publisher(
            Twist, "/cmd_vel_filtered", 10
        )

        self.scan = None
        self.odom = None

        self.prev_agents = {}   # id -> (x,y,time)
        self.dynamic_agents = []

        self.last_print = 0.0

        self.timer = self.create_timer(0.05, self.step)

        self.get_logger().info("Neighbor Estimator Node started")

    # ------------------------------------------------

    def odom_cb(self, msg):
        self.odom = msg

    def scan_cb(self, msg):
        self.scan = msg

    # ------------------------------------------------

    def step(self):
        if self.scan is None or self.odom is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        # Robot pose
        rx = self.odom.pose.pose.position.x
        ry = self.odom.pose.pose.position.y
        yaw = quat_to_yaw(self.odom.pose.pose.orientation)

        # Convert scan to points
        pts = []
        angle = self.scan.angle_min
        for r in self.scan.ranges:
            if np.isfinite(r) and 0.05 < r < self.scan.range_max:
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                pts.append((x, y))
            angle += self.scan.angle_increment

        # --- Cluster points ---
        clusters = []
        for p in pts:
            added = False
            for c in clusters:
                if np.linalg.norm(np.array(p) - np.array(c[0])) < CLUSTER_DIST:
                    c.append(p)
                    added = True
                    break
            if not added:
                clusters.append([p])

        agents = []

        # --- Estimate cluster centers ---
        for c in clusters:
            if len(c) < 3:
                continue
            cx = sum(p[0] for p in c) / len(c)
            cy = sum(p[1] for p in c) / len(c)

            # convert to world
            wx = rx + math.cos(yaw) * cx - math.sin(yaw) * cy
            wy = ry + math.sin(yaw) * cx + math.cos(yaw) * cy

            agents.append((wx, wy))

        # --- Velocity estimation ---
        self.dynamic_agents.clear()
        new_prev = {}

        for idx, (ax, ay) in enumerate(agents):
            if idx in self.prev_agents:
                px, py, pt = self.prev_agents[idx]
                dt = max(1e-3, now - pt)
                vx = (ax - px) / dt
                vy = (ay - py) / dt
            else:
                vx = vy = 0.0

            speed = math.hypot(vx, vy)

            if speed > STATIC_VEL_THRESH:
                self.dynamic_agents.append({
                    "x": ax, "y": ay,
                    "vx": vx, "vy": vy
                })

            new_prev[idx] = (ax, ay, now)

        self.prev_agents = new_prev

        # --- PRINT perceived agents ---
        if now - self.last_print > PRINT_RATE:
            self.last_print = now

            ns = self.get_namespace()
            self.get_logger().info(f"[{ns}] perceived dynamic agents:")

            if not self.dynamic_agents:
                self.get_logger().info("  none")
            else:
                for i, a in enumerate(self.dynamic_agents):
                    self.get_logger().info(
                        f"  Agent{i}: "
                        f"x={a['x']:+.2f} y={a['y']:+.2f} "
                        f"vx={a['vx']:+.2f} vy={a['vy']:+.2f}"
                    )

        # --- PASS THROUGH COMMAND FOR NOW ---
        cmd = Twist()
        self.pub_cmd.publish(cmd)

# ------------------------------------------------

def main():
    rclpy.init()
    node = NeighborEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
