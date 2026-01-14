#!/usr/bin/env python3
import math, rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
def pose_xyyaw(x, y, yaw=0.0, frame='map'):
    p = PoseStamped(); p.header.frame_id = frame
    p.pose.position.x = float(x); p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw/2.0); p.pose.orientation.w = math.cos(yaw/2.0)
    return p
def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.waitUntilNav2Active()  # SLAM mode (no 'amcl' here)
    waypoints = [pose_xyyaw(0.0,0.0,0.0), pose_xyyaw(2.0,0.0,0.0),
                 pose_xyyaw(2.0,2.0,1.57), pose_xyyaw(0.0,2.0,3.14),
                 pose_xyyaw(-2.0,2.0,-1.57), pose_xyyaw(-2.0,0.0,0.0)]
    nav.followWaypoints(waypoints)
    while not nav.isTaskComplete():
        rclpy.spin_once(nav._node, timeout_sec=0.2)
    print("[auto_patrol] Result:", nav.getResult()); rclpy.shutdown()
if __name__ == '__main__': main()
