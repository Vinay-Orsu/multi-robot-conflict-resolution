# Webots Conflict Resolution - ROS2 Package

This package contains a ROS2 implementation of conflict resolution algorithms for warehouse robotics, converted from the original Webots controllers.

## Overview

The package provides a complete multi-robot system with conflict detection and resolution capabilities for warehouse and industrial environments. It includes path planning, conflict detection, and various resolution strategies.

## Architecture

### Core Components

1. **Conflict Robot Controller** (`conflict_robot_controller.py`)
   - Main robot controller implementing navigation and conflict detection
   - Publishes robot state, velocity commands, and conflict status
   - Subscribes to planned paths and goal poses

2. **Conflict Supervisor** (`conflict_supervisor.py`)
   - Manages the overall system and provides path planning coordination
   - Publishes occupancy grids and path visualizations
   - Registers robots and distributes paths

3. **Path Planner Service** (`path_planner_service.py`)
   - Provides path planning services using A* algorithm
   - Supports both simple and temporal path planning
   - Handles multi-robot coordination

4. **Conflict Resolution Manager** (`conflict_resolution_manager.py`)
   - Implements various conflict resolution strategies
   - Monitors robot interactions and detects conflicts
   - Coordinates resolution actions

5. **Robot State Monitor** (`robot_state_monitor.py`)
   - Monitors all robots in the system
   - Logs performance metrics and conflict statistics
   - Provides system-wide status reporting

### Utility Modules

- **Environment Handler** (`environment_handler.py`): Manages different environment types (crossing, warehouse)
- **Pathfinding Utils** (`pathfinding_utils.py`): Core pathfinding and conflict detection algorithms

## Features

### Conflict Detection
- Path distance-based conflict detection
- Velocity-based conflict detection
- Robot collision detection with safety distances
- Deadlock detection

### Resolution Strategies
- **Priority-based**: Robots yield based on assigned priorities
- **Cooperative**: Collaborative resolution between conflicting robots
- **Reactive**: Simple stop-and-wait strategy
- **Replanning**: Dynamic path replanning when conflicts occur

### Environment Support
- Crossing scenarios with intersecting paths
- Warehouse environments with aisles and shelves
- Custom environment configuration

## Installation

### Prerequisites
- ROS2 (Humble or later)
- Webots 2023b or later
- Python packages: numpy, pathfinding

### Install Dependencies
```bash
# Install pathfinding library
pip install pathfinding

# Install ROS2 dependencies
sudo apt install ros-humble-webots-ros2-driver
sudo apt install ros-humble-navigation2
sudo apt install ros-humble-nav2-bringup
```

### Build the Package
```bash
cd ~/ros2_ws
colcon build --packages-select webots_conflict_resolution
source install/setup.bash
```

## Usage

### Launch the Complete System
```bash
# Launch with default crossing scenario
ros2 launch webots_conflict_resolution conflict_resolution_launch.py

# Launch with specific parameters
ros2 launch webots_conflict_resolution conflict_resolution_launch.py \
    world:=crossing_4robots.wbt \
    num_robots:=4 \
    environment_type:=crossing \
    use_rviz:=true
```

### Launch Individual Components

1. **Start Webots with Supervisor**:
```bash
ros2 launch webots_conflict_resolution conflict_resolution_launch.py
```

2. **Monitor System Status**:
```bash
# View system status
ros2 topic echo /system_status

# View performance metrics
ros2 topic echo /performance_metrics

# View conflict status
ros2 topic echo /conflict_status
```

3. **Control Individual Robots**:
```bash
# Send goal to robot
ros2 topic pub /robot_1/goal_pose geometry_msgs/msg/PoseStamped \
    '{header: {frame_id: "map"}, pose: {position: {x: 5.0, y: 5.0, z: 0.0}}}'

# View robot state
ros2 topic echo /robot_1/robot_state
```

## Configuration

### Robot Parameters
The system supports configuring various robot parameters:
- Maximum linear and angular velocities
- Wheel radius and distance
- Control gains (kp_linear, kp_angular)
- Conflict detection thresholds

### Environment Configuration
Different environment types can be selected:
- `crossing`: Intersection scenario with 4-way traffic
- `warehouse`: Warehouse with aisles and shelves
- Custom environments can be added by extending `EnvironmentHandler`

### Resolution Strategies
Configure conflict resolution strategy:
- `priority_based`: Use robot priorities to resolve conflicts
- `cooperative`: Robots cooperate to resolve conflicts
- `reactive`: Simple stop-and-wait approach
- `replanning`: Dynamic path replanning

## ROS2 Topics

### Published Topics
- `/occupancy_grid` (nav_msgs/OccupancyGrid): Environment occupancy grid
- `/path_visualization` (visualization_msgs/MarkerArray): Path visualization
- `/system_status` (std_msgs/String): Overall system status
- `/conflict_status` (std_msgs/String): Current conflict status
- `/robot_*/planned_path` (nav_msgs/Path): Planned path for each robot
- `/robot_*/robot_state` (std_msgs/String): State of each robot

### Subscribed Topics
- `/robot_*/odom` (nav_msgs/Odometry): Robot odometry
- `/robot_*/conflict_detected` (std_msgs/Bool): Conflict detection signals
- `/robot_*/goal_pose` (geometry_msgs/PoseStamped): Robot goal poses

### Services
- `/plan_all_paths` (std_srvs/Empty): Trigger path planning for all robots
- `/resolve_conflicts` (std_srvs/Empty): Manually trigger conflict resolution

## Visualization

The package includes RViz configuration for visualizing:
- Robot paths (different colors per robot)
- Occupancy grid
- Robot positions and orientations
- Conflict zones and status

Launch RViz with the provided configuration:
```bash
rviz2 -d $(ros2 pkg prefix webots_conflict_resolution)/share/webots_conflict_resolution/config/conflict_resolution.rviz
```

## Comparison with Original Webots Implementation

### What Was Converted

1. **Robot Controller**: 
   - Original: `webots/controllers/robot/robot.py`
   - ROS2: `conflict_robot_controller.py`
   - Changes: Converted Webots API calls to ROS2 publishers/subscribers

2. **Supervisor**:
   - Original: `webots/controllers/supervisor/supervisor.py`
   - ROS2: `conflict_supervisor.py`
   - Changes: Environment management via ROS2 topics instead of Webots API

3. **Utilities**:
   - Original: `webots/controllers/utils.py`, `params.py`
   - ROS2: `pathfinding_utils.py`, `environment_handler.py`
   - Changes: Modularized for ROS2 architecture

### Key Improvements

1. **Modular Architecture**: Separated concerns into distinct ROS2 nodes
2. **Better Monitoring**: Added comprehensive state monitoring and logging
3. **Flexible Configuration**: ROS2 parameter system for easy configuration
4. **Visualization**: Integrated RViz support for better debugging
5. **Scalability**: Easier to add new robots and modify behaviors

### Migration Benefits

- **Standardization**: Uses ROS2 standard message types and conventions
- **Interoperability**: Can work with other ROS2 navigation and planning packages
- **Debugging**: Better tools for monitoring and debugging multi-robot systems
- **Deployment**: Easier deployment across different robots and environments

## Development

### Adding New Resolution Strategies

1. Add new strategy to `ConflictResolutionManager`
2. Implement strategy-specific logic in resolution methods
3. Update configuration options

### Adding New Environment Types

1. Extend `EnvironmentHandler` class
2. Define spawn points and goal points for the environment
3. Create appropriate occupancy grid representation

### Testing

```bash
# Run unit tests (if available)
colcon test --packages-select webots_conflict_resolution

# Monitor system performance
ros2 run webots_conflict_resolution robot_state_monitor
```

## Troubleshooting

### Common Issues

1. **Pathfinding not working**: Install pathfinding library with `pip install pathfinding`
2. **Webots connection issues**: Ensure Webots is running and ROS2 driver is properly configured
3. **Missing world files**: Check that world files are properly copied to the package

### Debug Mode
Enable debug logging:
```bash
ros2 run webots_conflict_resolution conflict_robot_controller --ros-args --log-level debug
```

## License

This package follows the same license as the original Webots implementation.

## Contributing

1. Fork the repository
2. Create a feature branch
3. Make your changes
4. Add tests if applicable
5. Submit a pull request

## Future Enhancements

- Integration with ROS2 Navigation2 stack
- Support for dynamic obstacles
- Machine learning-based conflict prediction
- Real-time performance optimization
- Integration with fleet management systems
