import os, sys
import launch
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.substitutions import PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import ReplaceString
from webots_ros2_driver.webots_launcher import WebotsLauncher

# Package information
PKG = 'conflict-resolution-in-warehouse-robotics'
SHARE = get_package_share_directory(PKG)
sys.path.append(os.path.join(SHARE, 'conflict-resolution-in-warehouse-robotics'))

from utils import get_configurations
CONFIG = get_configurations('params')

def get_robot_launch_description(namespace: str) -> LaunchDescription:
    """SLAM + Nav2 for single robot - expects /{ns}/tf topic"""
    

    nav2_params = ReplaceString(
        source_file=os.path.join(SHARE, 'config', 'nav2_namespaced.yaml'),
        replacements={
            "namespace": namespace,
            "MAP_PLACEHOLDER": os.path.join(SHARE, 'maps', f"{CONFIG['environment']}_map.yaml")
        }
    )
    
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': 'True',
            'use_sim_time': str(CONFIG['use_sim_time']),
            'params_file': nav2_params,
            'autostart': 'True',
            'map': os.path.join(SHARE, 'maps', f"{CONFIG['environment']}_map.yaml"),
        }.items(),
        condition=launch.conditions.IfCondition('true' if CONFIG['nav'] else 'false')
    )

    return GroupAction(actions=[nav2])

def generate_launch_description():
    webots = WebotsLauncher(
        world=PathJoinSubstitution([SHARE, 'worlds', CONFIG['world']]),
        mode=CONFIG['mode'],
        ros2_supervisor=False
    )
    
    # PER-ROBOT TF RELAYS (NO CONDITION - ALWAYS RUN FOR n_robots)
    tf_relays = []
    for i in range(CONFIG['n_robots']):
        ns = f"turtle{i}"
        tf_relays.extend([
            Node(
                package='topic_tools',
                executable='relay',
                name=f'{ns}_tf_relay',
                arguments=['/tf', f'/{ns}/tf'],
                output='screen',
            ),
            Node(
                package='topic_tools',
                executable='relay', 
                name=f'{ns}_tf_static_relay',
                arguments=['/tf_static', f'/{ns}/tf_static'],
                output='screen',
            )
        ])
    
    turtlebots = [get_robot_launch_description(f'turtle{i}') for i in range(CONFIG['n_robots'])]

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(SHARE, 'config', 'rviz', 'default.rviz')],
        parameters=[{'use_sim_time': CONFIG['use_sim_time']}],
        condition=launch.conditions.IfCondition('true' if CONFIG['rviz'] else 'false'),
    )

    shutdown_handler = launch.actions.RegisterEventHandler(
        event_handler=launch.event_handlers.OnProcessExit(
            target_action=webots,
            on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
        )
    )

    return LaunchDescription([
        webots,
        *tf_relays,    # TF relays for all robots
        *turtlebots,   # Nav2/SLAM stacks
        rviz,
        shutdown_handler,
    ])

