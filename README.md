# Conflict Resolution in Warehouse Robotics

## Conflict Detection
- Detection runs in `controllers/turtlebot_controller/turtlebot_controller.py`.
- Each robot uses V1 LiDAR zone checks (center/diagonal/close-hit thresholds) to publish `conflict_v1_active`.
- When conflict is active, the controller switches from nominal `cmd_vel` to `cmd_vel_filtered`; 

## Conflict Resolution
- Resolution runs in `conflict_resolution_in_warehouse_robotics/nodes/resolution.py` when launched (e.g., via `launch/launch.py`).
- The node solves a per-cycle QP that stays close to nominal `cmd_vel` while enforcing LiDAR-based safety constraints.
- It adds deadlock/liveness handling (dominant-neighbor selection, tie-break yielding, outage fallback via prediction/LiDAR proxy) and publishes `cmd_vel_filtered`.

## Runtime Pipeline
1. `controllers/supervisor/supervisor.py` loads scenario, spawns robots/obstacles, and publishes initial poses/goals.
2. Nav2 outputs nominal per-robot `cmd_vel`.
3. When active, `resolution_node` computes safe `cmd_vel_filtered` from LiDAR, odometry, and neighbor state.
4. `turtlebot_controller` detects conflict and arbitrates: use `cmd_vel` in free flow, use `cmd_vel_filtered` (or stop) in conflict.
5. `ScenarioRunLogger` records conflict episodes and run metrics.

## Prerequesites
Before you set up this repositiory be sure to have all the necassary prerequisites installed. 
- [Ubuntu 22.04](https://releases.ubuntu.com/jammy/)
- [Webots Simulator](https://cyberbotics.com/)
- [ROS2 Humble](https://docs.ros.org/en/humble/Installation.html) + [ROS2 Workspace](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html)
- [ROS2 Webots Package](https://docs.ros.org/en/humble/Tutorials/Advanced/Simulators/Webots/Simulation-Webots.html)

## Getting Started
1. Clone this repository as a new package in your ROS2 Workspace (replace `<ROS2_WORKSPACE>` with your actual workspace):
    ```bash
    cd ~/<ROS2_WORKSPACE>/src
    git clone https://gitos.rrze.fau.de/lit25-26/conflict-resolution-in-warehouse-robotics.git
    cd ~
    ```
2. *(Optional, but recommended)* Setup a virtual environment (e.g. `venv_conflict_resolution`):
    ```
    python3 -m venv venv_conflict_resolution
    ```
    For Webots, you also need to set which Python environment to use. To do this, open Webots and click on the `Tools` tab at the top. Then go to `Preferences...` and under `General`, change the `Python command` field to the path of your Python executable file in your virtual environment. For the example above, this would be (replace `<USERNAME>` with your actual username): 
    ```bash
    /home/<USERNAME>/venv_conflict_resolution/bin/python3
    ```
    Finally activate your virtual environment:
    ```bash
    source venv_conflict_resolution/bin/activate
    ```

3. Install all necessary packages
    ```bash
    cd <ROS2_WORKSPACE>/src/conflict-resolution-in-warehouse-robotics
    pip install -r requirements.txt
    ```

4. Be sure that your [ROS2 setup files are sourced](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Configuring-ROS2-Environment.html#source-the-setup-files). Then navigate to your workspace and build the ROS2 packages:
    ```bash
    cd <ROS2_WORKSPACE>
    colcon build
    ```
    Source your workspace:
    ```bash
    source install/local_setup.bash
    ```

5. Now you are able to launch different scenarios with different parameters. The most important variable are all grouped together in [`config/params.yaml`](config/params.yaml). The launch command stays the same for all scenarios:
    ```bash
    ros2 launch conflict-resolution-in-warehouse-robotics launch.py
    ```
    For advanced parameter changes please have a look into the related sections 
    - [Parameters](#parameters) 
    - [Scenarios](#scenarios)
    
## Parameters
You can set the following parameters in the [params.yaml](config/params.yaml) to try out different scenarios and turn other important modules on or off:

| Parameter | Type | Description |
|-----------|------|-------------|
|`scenario_id`|`str`|This parameter defines which scenario to choose. For options look into the related [scenario section](#scenarios).|
|`random_spawn`|`bool`|If `True` robots will deviate their spawn randomly based on parameters `spawn_radius` and `spawn_yaw`.|
|`sim_communication_outage`|`bool`|If `True` the resolution approach doesn't subscribe to other robots topics, to simulate communication outage.|
|`rviz`|`bool`|If `True` RViz is also launching.|
|`n_runs`|`int`| Number of runs to be executed consecutively.|
|`logging`|`True`|If `True` the experiment gets logged.|
|`verbose`|`bool`|If `True` additional logging information will be printed for debugging.|

## Scenarios

The following table provide an overview on the tested scenarios:

| Scenario Key | Environment | # of robots | Obstacles |
|--------------|-------------|-------------|-----------|
|`corridor_1rob_1obs`|Corridor|1|1 (static)|
|`corridor_1rob_1obs_dyn`|Corridor|1|1 (dynamic)|
|`corridor_2rob`|Corridor|2|-|
|`crossing_2rob`|Crossing|2|-|
|`crossing_3rob`|Crossing|3|-|
|`crossing_3rob_1obs_dyn`|Crossing|3|1 (dynamic)|
|`crossing_4rob`|Crossing|4|-|
|`crossing_4rob_1obs`|Crossing|4|1 (static)|
|`t_junction_3rob_1obs`|T-Junction|3|1 (static)|
|`t_junction_5rob`|T-Junction|5|1 (static)|
|`t_junction_6rob`|T-Junction|6|-|
|`t_junction_8rob`|T-Junction|10|-|
|`ẁarehouse_2rob_1obs`|Warehouse|2|1 (static)|
|`ẁarehouse_3rob_1obs`|Warehouse|3|1 (static)|
|`ẁarehouse_3rob_2obs`|Warehouse|3|2 (static)|

You can define your own scenario by adding a scenario dictionary in the [scenarios.yaml](config/scenarios.yaml). Here you set the environment and add robots and and obstacles as you like. For example:

```yaml
new_scenario:
  environment: crossing  # Define environemnt
  map: crossing_map.yaml  # Must fit to env
  robots:
    - id: 0
      spawn: [0.0, 2.0, -1.57]  # [x, y, yaw]
      goal: [0.0, -1.0, -1.57]  # [x, y, yaw]
    - ...  # Add more robots
  obstacles:
    - name: obstacle_1
      type: cuboid  # type of obstacle (cuboid, cylinder or t-shape)
      pose: [-1.0, 0.0, 0.0]  # [x, y, yaw]
      dimensions: [0.3, 0.3, 0.3]  # depends on obstacle type
      dynamic: true  # sets obstacle as dynamic
      
      # Just necassary if dynamic:
      axis: x  # Axis in which obstacle moves 
      speed: 0.75  # m/s        
      bounds: [-1.0, 1.0]  # Bounds in world frame
    - ...  # Add more obstacles
```

## Environments

In total this repository provides four different environments for testing the conflict detection and resolution. They are furtherdescribed in the following table:

| Environment | Map | Description |
|-------------|-----|-------------|
|Corridor|![Corridor Map](config/maps/corridor_map.png) |This environment is a simple corridor with the following properties: <br>&nbsp;- `length` = 6m <br>&nbsp;- `width` = 3m|
|T-Junction|![T-junction Map](config/maps/t_junction_map.png) |This environment provides a T-Junction with the following properties:<br>&nbsp;- `branch_length` = 6m <br>&nbsp;- `width` = 3m|
|Crossing|![Crossing Map](config/maps/crossing_map.png) | This environment provides a Crossing environment with the following properties:<br>&nbsp;- `branch_length` = 4m <br>&nbsp;- `width` = 1.5m|
|Warehouse|![Warehouse Map](config/maps/warehouse_map.png)| This environment is used as demonstrator and provides a similar setup to common warehouses with different sized shelfes and corridor widths and lengths.|
 
## Robot
As robots we use the Turtlebot4 platform with differential drive. For further specifications we refer to:
- [Turtlebot4 Website](https://clearpathrobotics.com/turtlebot-4/)
- [Turtlebot4 User Manual](https://turtlebot.github.io/turtlebot4-user-manual/)
- [Turtlebot4 Harware Specifications](https://github.com/turtlebot/turtlebot4-hardware)






 


