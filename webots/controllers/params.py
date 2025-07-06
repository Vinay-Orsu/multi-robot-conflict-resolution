# Setup
env = "crossing"
robots = [True, True, True, True]  # List of robots to spawn

# Turtlebot
r_wheel = 0.035750000000000004  # wheel radius
T_wheels = 0.233  # distance between wheels
robot_width = 0.35
max_speed = 0.31  # maximum speed of the robot in m/s
kp_linear = 20.0  # proportional gain for linear velocity
kp_angular = 1.0  # proportional gain for angular velocity
p_max_lin_vel = 0.1 
p_max_angular_vel = 0.5

# Pathplanning
resolution = 0.1  # resolution of the grid in meters
shift = 2  # number of points to shift the spawn points

# Webots
TIME_STEP = 20  # in ms

# Conflict detection
detection_method = "path distance"  # method for conflict detection
progress_threshold = TIME_STEP/1000 * p_max_lin_vel/2 # threshold for progress detection
conflict_threshold = 10  # number of consecutive conflicts before stopping the robot

