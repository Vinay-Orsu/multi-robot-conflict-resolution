# Conflict Resolution in Warehouse Robotics

## Prerequesites
- [Ubuntu 22.04](https://releases.ubuntu.com/jammy/)
- [Webots Simulator](https://cyberbotics.com/)
- [ROS2 Humble](https://docs.ros.org/en/humble/Installation.html) + [ROS2 Workspace](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html)
- [ROS2 Webots Package](https://docs.ros.org/en/humble/Tutorials/Advanced/Simulators/Webots/Simulation-Webots.html)

## Getting Started
1. Clone this repository as a new package in your ROS2 Workspace (Replace `<ROS2_WORKSPACE>` with your actual workspace):
    ```bash
    cd ~/<ROS2_WORKSPACE>/src
    git clone https://gitos.rrze.fau.de/lit25-26/conflict-resolution-in-warehouse-robotics.git
    cd ~
    ```
2. *(Optional, but recommended)* Setup a virtual environment (e.g. `venv_conflict_resolution`):
    ```
    python -m venv venv_conflict_resolution
    ```
    For Webots, you also need to set which Python environment to use. To do this, open Webots and click on the `Tools` tab at the top. Then go to `Preferences...` and under `General`, change the `Python command` field to the path of your Python executable file in your virtual environment. For the example above, this would be: 
    ```bash
    /home/<USERNAME>/venv_conflict_resolution/bin/python3
    ```
    Replace `<USERNAME>` with your actual username.
    Finally activate your virtual environment:
    ```bash
    source venv_conflict_resolution/bin/activate
    ```

3. Install all necessary packages
    ```bash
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

5. Now you are able to launch different scenarios with different parameters. To change the most important variables they are all grouped together in `config/params.yaml`. The launch command stays the same for all scenarios:
    ```bash
    ros2 launch conflict-resolution-in-warehouse-robotics launch.py
    ```
    For advanced parameter changes please have a look into the related sections 
    - [Parameters](#parameters) 
    - [Scenarios](#scenarios)
    
## Parameters

## Scenarios

## Warehouse Environment
<!-- ![Warehouse Top](config/maps/warehouse_top.png)  -->
![Corridor Map](config/maps/corridor_map.pgm) 

![T-junction Map](config/maps/t-junction_map.pgm) 

![Crossing Map](config/maps/crossing_map.pgm) 

![Warehouse Map](config/maps/warehouse_map.pgm) 


