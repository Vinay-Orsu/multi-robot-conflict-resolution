from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('lit_webots_bringup')

    # ====== File paths ======
    world_path = os.path.join(pkg_share, 'worlds', 'DoubleLane_2Robots (copy).wbt')
    map_yaml = os.path.join(pkg_share, 'config', 'warehouse_map_2.yaml')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params_2.yaml')
    slam_params = os.path.join(pkg_share, 'config', 'slam.yaml')

    # ====== Launch Webots ======
    webots = ExecuteProcess(
    cmd=['webots', world_path],
    output='screen'
    )


    # ====== SLAM Toolbox ======
    #slam_toolbox = Node(
     #   package='slam_toolbox',
      #  executable='async_slam_toolbox_node',
       # name='slam_toolbox',
       # output='screen',
       # parameters=[slam_params, {'use_sim_time': True}]
    #)

    # ====== Nav2 bringup ======
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'True',
            'autostart': 'True',
            'map': map_yaml,
            'params_file': nav2_params,
            'use_composition': 'False'
        }.items()
    )

    # ====== RViz2 with your saved config ======
    custom_rviz_config = os.path.expanduser('~/LiT/ws_common_2/config/my_rviz_config.rviz')
    # If not found, fall back to default
    rviz_config = custom_rviz_config if os.path.exists(custom_rviz_config) else \
        os.path.join(get_package_share_directory('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        webots,
        #slam_toolbox,
        nav2_launch,
        rviz2,
    ])

