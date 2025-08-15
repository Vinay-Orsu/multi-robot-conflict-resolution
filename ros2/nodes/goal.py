#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry, OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
import matplotlib.pyplot as plt
import math
import time

class MiniGoalVisualizer(Node):
    def __init__(self):
        super().__init__('mini_goal_visualizer')
        self.get_logger().info("mini_goal_visualizer node started.")

        self.declare_parameter('num_mini_goals', 10)
        self.reach_radius = 0.3  # meters
        self.estimated_speed = 0.25  # m/s
        self.time_per_goal = 10  # unused now


        self.mini_goals = []
        self.goal_time_targets = []
        self.distances_from_start = []
        self.reached_goals = set()
        self.delayed_goals = set()
        self.start_time = None
        self.last_pose = None
        self.map = None

        self.path_sub = self.create_subscription(Path, '/plan', self.path_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/mini_goal_markers', 10)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)

    def map_callback(self, msg):
        self.map = msg

    def path_callback(self, msg):
        path = msg.poses
        if not path:
            self.get_logger().warn("Received empty path.")
            return

        num_goals = self.get_parameter('num_mini_goals').value
        step = max(1, len(path) // num_goals)
        self.mini_goals = [path[i].pose.position for i in range(0, len(path), step)]

        # Reset
        self.reached_goals.clear()
        self.delayed_goals.clear()
        self.goal_time_targets.clear()
        self.distances_from_start.clear()
        self.start_time = time.time()

        # Compute timing per mini-goal
        start_pos = path[0].pose.position
        total_path_distance = 0.0

        for pos in self.mini_goals:
            dx = pos.x - start_pos.x
            dy = pos.y - start_pos.y
            dist = math.sqrt(dx**2 + dy**2)
            self.distances_from_start.append(dist)
            total_path_distance = max(total_path_distance, dist)
            t_goal = dist / self.estimated_speed
            self.goal_time_targets.append(t_goal)

        est_total_time = total_path_distance / self.estimated_speed
        self.get_logger().info("Planning local space-time mini-goals...")
        self.get_logger().info(f"Total path length: {total_path_distance:.2f} m")
        self.get_logger().info(f"Estimated time to goal: {est_total_time:.1f} seconds")

        # Goal conflict detection
        final_goal = path[-1].pose.position
        if self.map and self.is_in_obstacle(final_goal):
            self.get_logger().error(
                f"Goal conflict detected! Final goal at ({final_goal.x:.2f}, {final_goal.y:.2f}) lies in an obstacle."
            )

        self.publish_markers()

    def odom_callback(self, msg):
        self.last_pose = msg.pose.pose
        self.check_mini_goals_progress()

    def check_mini_goals_progress(self):
        if not self.mini_goals or self.last_pose is None or self.start_time is None:
            return

        current_time = time.time()

        for i, pos in enumerate(self.mini_goals):
            dx = pos.x - self.last_pose.position.x
            dy = pos.y - self.last_pose.position.y
            distance = math.sqrt(dx**2 + dy**2)

            if i in self.reached_goals:
                continue

            # Path conflict detection
            if self.map and self.is_in_obstacle(pos):
                self.get_logger().warn(
                    f" Path conflict: Mini-goal {i} is blocked by obstacle at ({pos.x:.2f}, {pos.y:.2f})"
                )

            # Check for time-based conflict
            if current_time - self.start_time > self.goal_time_targets[i] and i not in self.delayed_goals:
                self.get_logger().warn(
                    f"Conflict at mini-goal {i}: time exceeded target {self.goal_time_targets[i]:.1f} s"
                )
                self.delayed_goals.add(i)

            # Check for reach
            if distance < self.reach_radius:
                dist_from_start = self.distances_from_start[i]
                elapsed = current_time - self.start_time
                label = chr(65 + i)  # A, B, C...

                if i in self.delayed_goals:
                    self.get_logger().info(f" Finally reached delayed mini-goal {label} ({dist_from_start:.2f} m)")
                else:
                    self.get_logger().info(f"Reached mini-goal {label} ({dist_from_start:.2f} m)")
                self.get_logger().info(f"Time taken from start: {elapsed:.2f} seconds")

                self.reached_goals.add(i)

        self.publish_markers()

    def is_in_obstacle(self, pos):
        if not self.map:
            return False
        resolution = self.map.info.resolution
        origin = self.map.info.origin.position
        width = self.map.info.width
        height = self.map.info.height

        mx = int((pos.x - origin.x) / resolution)
        my = int((pos.y - origin.y) / resolution)

        if mx < 0 or mx >= width or my < 0 or my >= height:
            return False

        index = my * width + mx
        value = self.map.data[index]
        return value > 50  # occupied if value > 50

    def publish_markers(self):
        marker_array = MarkerArray()

        for i, pos in enumerate(self.mini_goals):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = pos
            marker.pose.position.z = 0.1
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            marker.color.a = 1.0

            if i in self.reached_goals:
                if i in self.delayed_goals:
                    marker.color.r = 1.0
                    marker.color.g = 0.0
                    marker.color.b = 0.0
                else:
                    marker.color.r = 0.0
                    marker.color.g = 1.0
                    marker.color.b = 0.0
            else:
                r, g, b, _ = self.get_color(i, len(self.mini_goals))
                marker.color.r = r
                marker.color.g = g
                marker.color.b = b

            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)

    def get_color(self, index, total):
        cmap = plt.cm.get_cmap('viridis')
        rgba = cmap(index / max(1, total - 1))
        return rgba

def main(args=None):
    rclpy.init(args=args)
    node = MiniGoalVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
