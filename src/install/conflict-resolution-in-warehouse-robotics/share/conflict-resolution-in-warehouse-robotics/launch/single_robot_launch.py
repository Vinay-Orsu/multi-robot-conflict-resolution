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
from launch_ros.actions import Node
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


def get_mappings():
    """Return flat (non-namespaced) topic remappings."""
    use_twist_stamped = 'ROS_DISTRO' in os.environ and (os.environ['ROS_DISTRO'] in ['rolling', 'jazzy', 'kilted'])
    if use_twist_stamped:
        return [
            ('diff_drive_controller/cmd_vel', 'cmd_vel'),
            ('diff_drive_controller/odom', 'odom'),
            ('/scan', 'scan'),
            ('/scan/point_cloud', 'scan/point_cloud'),
        ]
    else:
        return [
            ('diff_drive_controller/cmd_vel_unstamped', 'cmd_vel'),
            ('diff_drive_controller/odom', 'odom'),
            ('/scan', 'scan'),
            ('/scan/point_cloud', 'scan/point_cloud'),
        ]


def load_robot_description(robot_name: str) -> str:
    urdf_path = os.path.join(SHARE, 'urdf', 'tb4.urdf')
    with open(urdf_path, 'r') as f:
        txt = f.read()
    return txt.replace('<robot_name>', robot_name)

def load_robot_description_path(robot_name: str) -> str:
    urdf_path = os.path.join(SHARE, 'urdf', 'tb4.urdf')
    with open(urdf_path, 'r') as f:
        txt = f.read().replace('<robot_name>', robot_name)
    fd, out_path = tempfile.mkstemp(prefix=f'{robot_name}_', suffix='.urdf')
    os.write(fd, txt.encode('utf-8')); os.close(fd)
    return out_path


def get_robot_launch_description(robot_name: str) -> LaunchDescription:
    # URDF + ros2_control
    turtlebot_driver = WebotsController(
        robot_name=robot_name,  # This is the DEF name in the Webots world, not a ROS namespace
        parameters=[
            {
                'robot_description': load_robot_description_path(robot_name),
                'use_sim_time': CONFIG['use_sim_time'],
                'set_robot_state_publisher': True
            },
            os.path.join(SHARE, 'config', 'ros2control.yaml')
        ],
        remappings=get_mappings(),
    )

    # Footprint transform (flat frames)
    footprint_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'base_footprint'
        ],
    )

    # LIDAR transform (flat frames)
    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=[
            '--x','0.040000','--y','0.000000','--z','0.098715',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '-1.5708',
            '--frame-id', 'base_link',
            '--child-frame-id', 'rplidar_link'
        ],
    )

    # ROS control spawners (no namespace; single /controller_manager)
    controller_manager = ['--controller-manager', '/controller_manager']
    controller_manager_timeout = ['--controller-manager-timeout', '50']
    controller_manager_prefix = 'python.exe' if os.name == 'nt' else ''

    diffdrive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        prefix=controller_manager_prefix,
        arguments=['diff_drive_controller'] + controller_manager + controller_manager_timeout,
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        prefix=controller_manager_prefix,
        arguments=['joint_state_broadcaster'] + controller_manager + controller_manager_timeout,
    )

    # SLAM (optional) — flat topics
    slam_params = PathJoinSubstitution([
        get_package_share_directory(PKG),
        'config', 'slam.yaml'
    ])
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params],
        remappings=[
            ('/scan', 'scan'),
            ('/map', 'map'),
            ('/map_metadata', 'map_metadata'),
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
        ],
    )

    # If you later enable Nav2, keep it flat by not passing namespace/use_namespace.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'),
                         'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time': str(CONFIG['use_sim_time']),
            'params_file': os.path.join(SHARE, 'config', 'nav2.yaml'),
            'autostart': 'True',
        }.items()
    )

    nodes_to_start = []
    if CONFIG['controller'] == '<extern>':
        nodes_to_start.extend([
            diffdrive_controller_spawner,
            joint_state_broadcaster_spawner,
        ])
    if CONFIG['slam']:
        nodes_to_start.append(slam)
    if CONFIG['nav']:
        nodes_to_start.append(nav2)

    waiting_nodes = WaitForControllerConnection(
        target_driver=turtlebot_driver,
        nodes_to_start=nodes_to_start
    )

    group_action_items = []
    if CONFIG['controller'] == '<extern>':
        group_action_items.extend([
            footprint_publisher,
            lidar_tf,
            turtlebot_driver
        ])
    group_action_items.append(waiting_nodes)

    return GroupAction(group_action_items)


def generate_launch_description():
    # Start Webots
    webots = WebotsLauncher(
        world=PathJoinSubstitution([SHARE, 'worlds', CONFIG['world']]),
        mode=CONFIG['mode'],
        ros2_supervisor=True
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
            'world',
            default_value='supervised_world.wbt',
            description='World file to load'
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='realtime',
            description='Webots startup mode'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Whether to start RViz'
        ),
        webots,
        webots._supervisor,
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
