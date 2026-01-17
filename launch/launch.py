#!/usr/bin/env python3

import os, sys
import launch
import yaml
import xacro
import tempfile
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, LifecycleNode
from launch_ros.descriptions import ParameterFile
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from ament_index_python.packages import get_package_share_directory, get_packages_with_prefixes

# Package information
PKG = 'conflict-resolution-in-warehouse-robotics'
SHARE = get_package_share_directory(PKG)
sys.path.append(os.path.join(SHARE, 'conflict-resolution-in-warehouse-robotics'))

# Local imports
from utils import get_configurations

CONFIG = get_configurations('params')

def get_robot_launch_description(namespace: str) -> LaunchDescription:
    # SLAM
    slam_params = os.path.join(
        SHARE,
        'config', 
        'slam.yaml'
    )
    slam = Node(
        package='slam_toolbox',
        namespace=namespace,
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        # QUESTION: It doesn't take the paremeters from this file at all
        parameters=[{
            # Time
            'use_sim_time': CONFIG['use_sim_time'],

            # Frames
            'map_frame': 'map',
            'odom_frame': f'{namespace}/odom',       # "turtle0/odom"
            'base_frame': f'{namespace}/base_link',  # "turtle0/base_link"

            # Topics (relative > namespaced)
            'scan_topic': 'scan',   # -> turtle0/scan
            'map_topic': 'map',     # -> turtle0/map

            # Core SLAM behavior
            'mode': 'mapping',
            'resolution': 0.05,

            # TF publishing
            'transform_publish_period': 0.02,  # > 0 => publishes TF
            'publish_to_tf': True,

            # Laser range
            'min_laser_range': 0.2,
            'max_laser_range': 8.0,
        }],
        condition=launch.conditions.IfCondition('true' if CONFIG['slam'] else 'false')
    )

    # Nav2
    map_arg = LaunchConfiguration('map')
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'),
                         'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time': str(CONFIG['use_sim_time']),
            'params_file': os.path.join(SHARE, 'config', 'nav2.yaml'),
            'autostart': 'True',
            'map': map_arg,
        }.items(),
        condition=launch.conditions.IfCondition('true' if CONFIG['nav'] else 'false')
    )

    nodes_to_start = [
        slam,
        nav2
    ]

    return GroupAction(nodes_to_start)


def generate_launch_description():
    # Start Webots
    webots = WebotsLauncher(
        world=PathJoinSubstitution([SHARE, 'worlds', CONFIG['world']]),
        mode=CONFIG['mode'],
        ros2_supervisor=False
    )

    turtlebots = []
    for i in range(CONFIG['n_robots']):
        turtlebots.append(get_robot_launch_description(f'turtle{i}'))

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(SHARE, 'config', 'rviz', 'slam_view.rviz')],
        parameters=[{'use_sim_time': CONFIG['use_sim_time']}],
        condition=launch.conditions.IfCondition('true' if CONFIG['rviz'] else 'false'),
    )


    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(SHARE, 'config', 'warehouse_map.yaml'),
            description='Full path to map yaml file to load (Nav2)'
        ),
        webots,
        # webots._supervisor,
        *turtlebots,
        rviz,
        # Shutdown Webots > shutdown ROS
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        ),
    ])
