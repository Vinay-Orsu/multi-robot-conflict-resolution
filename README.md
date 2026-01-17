# Conflict Resolution in Warehouse Robotics

## Getting Started

## Conflicts
### Naming Convention
```
<sceneType>_<robotCount>robots.wbt
```
- `<sceneType>` Which conflict scenario (e.g. Crossing, Line, ...)
- `<robotCount>` Number of robots in scenario


## Startup
1. source .venvs/venv_lit/bin/activate
2. cd lit
3. colcon build
4. source install/local_setup.bash
5. ros2 launch conflict-resolution-in-warehouse-robotics conflict_resolution_launch.py

### RViZ2 
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia rviz2

### Teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap __ns:=/turtle0

