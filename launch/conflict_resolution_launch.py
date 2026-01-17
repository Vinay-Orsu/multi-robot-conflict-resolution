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
from launch_ros.actions import Node, PushRosNamespace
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


def get_mappings(namespace: str):
    use_twist_stamped = 'ROS_DISTRO' in os.environ and (os.environ['ROS_DISTRO'] in ['rolling', 'jazzy', 'kilted'])
    if use_twist_stamped:
        return [('diff_drive_controller/cmd_vel', f'/{namespace}/cmd_vel'),
                ('diff_drive_controller/odom', f'/{namespace}/odom'),
                ('/scan', f'/{namespace}/scan'),
                ('/scan/point_cloud', f'/{namespace}/scan/point_cloud')]
    else:
        return [('diff_drive_controller/cmd_vel_unstamped', f'/{namespace}/cmd_vel'),
                ('diff_drive_controller/odom', f'/{namespace}/odom'),
                ('/scan', f'/{namespace}/scan'),
                ('/scan/point_cloud', f'/{namespace}/scan/point_cloud')]


def load_robot_description(ns: str) -> str:
    urdf_path = os.path.join(SHARE, 'urdf', 'tb4.urdf')
    with open(urdf_path, 'r') as f:
        txt = f.read()
    return txt.replace('<robot_name>', ns)

def load_robot_description_path(ns: str) -> str:
    urdf_path = os.path.join(SHARE, 'urdf', 'tb4.urdf')
    with open(urdf_path, 'r') as f:
        txt = f.read().replace('<robot_name>', ns)
    fd, out_path = tempfile.mkstemp(prefix=f'{ns}_', suffix='.urdf')
    os.write(fd, txt.encode('utf-8')); os.close(fd)
    return out_path


def get_robot_launch_description(configs: dict, namespace: str) -> LaunchDescription:
    # URDF + ros2_control
    turtlebot_driver = WebotsController(
        robot_name=namespace,
        # namespace=namespace,
        parameters=[
            {'robot_description': load_robot_description_path(namespace),
             'use_sim_time': configs['use_sim_time'],
             'set_robot_state_publisher': True},
            os.path.join(SHARE, 'config', 'ros2control.yaml')
        ],
        remappings=get_mappings(namespace=namespace),
    )

    # Footprint transform
    # footprint_publisher = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     output='screen',
    #     arguments=[
    #         '--x', '0.0', '--y', '0.0', '--z', '0.0',
    #         '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
    #         '--frame-id', f'{namespace}/base_footprint',
    #         '--child-frame-id', f'{namespace}/base_link'
    #     ],
    #     namespace=namespace,
    # )

    # LIDAR transform
    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', f'{namespace}/base_link',
            '--child-frame-id', f'{namespace}/rplidar_link'
        ],
        namespace=namespace,
    )

    # ROS control spawners
    controller_manager = ['--controller-manager', f'/controller_manager']
    controller_manager_timeout = ['--controller-manager-timeout', '50']
    controller_manager_prefix = 'python.exe' if os.name == 'nt' else ''
    diffdrive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        output='screen',
        prefix=controller_manager_prefix,
        arguments=['diff_drive_controller'] + controller_manager + controller_manager_timeout,
    )
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        output='screen',
        prefix=controller_manager_prefix,
        arguments=['joint_state_broadcaster'] + controller_manager + controller_manager_timeout,
    )

    # Navigation (optional)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'),
                         'launch', 'bringup_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': 'True',
            'use_sim_time': configs['use_sim_time'],
            'params_file': os.path.join(SHARE, 'config', 'nav2.yaml'),
            'autostart': 'True',
        }.items()
    )

    # SLAM (optional)
    slam_params = PathJoinSubstitution([
        get_package_share_directory(PKG),
        'config', 'slam.yaml'
    ])
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace=namespace,
        output='screen',
        parameters=[
            slam_params
        ],
        remappings=[
            ('/scan', 'scan'),
            ('/map', 'map'),
            ('/map_metadata', 'map_metadata'),
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
        ],
    )


    # Wait until driver connected before starting spawners & nav/slam
    waiting_nodes = WaitForControllerConnection(
        target_driver=turtlebot_driver,
        nodes_to_start=[
            diffdrive_controller_spawner,
            joint_state_broadcaster_spawner,
            slam,
            # nav2
        ]
    )

    return GroupAction([
        # SetEnvironmentVariable('ROS_NAMESPACE', namespace),
        PushRosNamespace(namespace),
        footprint_publisher,
        lidar_tf,
        turtlebot_driver,
        waiting_nodes,
    ])
    

def generate_launch_description():
    pkg = 'conflict-resolution-in-warehouse-robotics'
    package_dir = get_package_share_directory(pkg)

    world = LaunchConfiguration('world')
    mode = LaunchConfiguration('mode')
    use_nav = LaunchConfiguration('nav', default=False)
    use_slam = LaunchConfiguration('slam', default=False)
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)

    configs = {
        "package_dir": package_dir,
        "world": world,
        "mode": mode,
        "use_nav": use_nav,
        "use_slam": use_slam,
        "use_sim_time": use_sim_time,
    }

    # Start Webots
    webots = WebotsLauncher(
        world=PathJoinSubstitution([package_dir, 'worlds', world]),
        mode=mode,
        ros2_supervisor=True
    )

    turtlebots = []
    for i in range(CONFIG['n_robots']):
        # Robot controller
        turtlebots.append(get_robot_launch_description(configs, f'turtle{i}'))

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

        webots,
        webots._supervisor,

        *turtlebots,

        # Shutdown Webots > shutdown ROS
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        ),
    ])
