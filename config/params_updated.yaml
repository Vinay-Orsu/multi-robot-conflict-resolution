# ---------------------------------- USER PARAMETERS --------------------------------------- #
scenario_id: crossing_3  # id of the scenario to load from config/scenarios/scenarios.yaml
random_spawn: false               # ignore scenario and spawn robots randomly
sim_communication_outage: true  # simulate communication outages
nav: true                        # use map + nav2
rviz: true
verbose: true
cmd_vel_mode: false           # options: baseline, baseline+livepoint, baseline+livepoint+detection, test_all, false
wait_for_start: true          # gate robot motion until supervisor publishes /robots_start
logging:
  enable: true
runs_per_scenario: 8
run_timeout_sec: 0.0             # per-run timeout in seconds (0 disables timeout)
amcl_wait_timeout_sec: 3.0
#collision_distance: 0.15        # after initialpose, wait this long for fresh /amcl_pose before goals

# --------------------------------- FIXED PARAMETERS --------------------------------------- #
world: supervised_world.wbt
resolution: 0.05
time_step: 100
use_sim_time: true
mode: realtime

# Random spawn parameters
spawn_radius: 0.2
spawn_yaw: 30  # degrees

# Robot parameters
robot_controller: turtlebot_controller
robot_radius: 0.175
robot_wheel_radius: 0.03575
robot_wheel_separation: 0.233
max_linear_vel: 0.31
max_angular_vel: 1.90
min_linear_vel: -0.10
min_angular_vel: -1.90
max_wheel_vel: 6.28
lidar_yaw_offset: 0.0
# Publisher parameters
goal_repeats: 30
initialpose_repeats: 30

# Paths
map_dir: 'config/maps'
rviz_dir: 'config/rviz'
scenarios_dir: 'config'
