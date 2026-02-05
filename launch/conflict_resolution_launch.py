#!/usr/bin/env python3
# Launch file with the robot controllers with the warehouse scenario, using Nav2 and the resolution node.
import os, sys
import launch
import yaml
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.substitutions import PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import ReplaceString
from webots_ros2_driver.webots_launcher import WebotsLauncher

# Local import
from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config, get_configurations, load_yaml_config

# Global config
CONFIG = get_params_config()

PKG = 'conflict-resolution-in-warehouse-robotics'
SHARE = get_package_share_directory(PKG)


def get_robot_launch_description(scenario: dict, namespace: str) -> LaunchDescription:
    """Nav2 for single robot; Nav2 consumes global /tf topics (no relays)."""
    map_yaml = os.path.join(SHARE, CONFIG['map_dir'], scenario["map"])
    nav2_params = ReplaceString(
        source_file=os.path.join(SHARE, 'config', 'nav2_namespaced.yaml'),
        replacements={
            "namespace": namespace,
            "MAP_PLACEHOLDER": map_yaml,
        }
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(SHARE, 'launch', 'nav2_bringup_global_tf_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': 'True',
            'use_sim_time': str(CONFIG['use_sim_time']),
            'params_file': nav2_params,
            'autostart': 'True',
            'map': map_yaml,                 
            'use_composition': 'False',
        }.items(),
        condition=launch.conditions.IfCondition('true' if CONFIG['nav'] else 'false')
    )

    return GroupAction(actions=[
        SetRemap(src='tf', dst='/tf'),
        SetRemap(src='tf_static', dst='/tf_static'),
        SetRemap(src='clock', dst='/clock'),
        nav2
    ])


def generate_launch_description():
    webots = WebotsLauncher(
        world=PathJoinSubstitution([SHARE, 'worlds', CONFIG['world']]),
        mode=CONFIG['mode'],
        ros2_supervisor=False
    )

    scenario_id = str(CONFIG.get('scenario_id', '')).strip()
    scenario = load_yaml_config(
        os.path.join(SHARE, CONFIG['scenarios_dir'], 'scenarios.yaml'),
        key=scenario_id
    )
    n_robots = len(scenario.get('robots', []))

    # --- per-robot Nav2 ---
    turtlebots = [get_robot_launch_description(scenario, f'turtle{i}') for i in range(n_robots)]

    # --- Resolution node per robot ---
    robot_names = [f"turtle{i}" for i in range(n_robots)]

    resolution_params = get_configurations('resolution')
    resolution_params['neighbor_names'] = robot_names
    resolution_params['use_sim_time'] = CONFIG['use_sim_time']
    resolution_params['v_max'] = CONFIG['max_linear_vel']
    resolution_params['v_min'] = CONFIG['min_linear_vel']
    resolution_params['w_max'] = CONFIG['max_angular_vel']
    resolution_params['w_min'] = CONFIG['min_angular_vel']

    resolution_nodes = []
    for i, ns in enumerate(robot_names):
        resolution_nodes.append(
            Node(
                package=PKG,
                executable='resolution_node',
                name='resolution_node',
                namespace=ns,
                output='screen',
                parameters=[resolution_params],
                additional_env={
                    'ROBOT_NAMESPACE': ns,
                    'ROBOT_ID': str(i),
                },
            )
        )

    # --- RVIZ per scenario ---
    rviz_cfg = os.path.join(SHARE, CONFIG['rviz_dir'], 'scenarios', '2_robots.rviz')  # TODO make scenario-specific?

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_cfg],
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
        *turtlebots,
        *resolution_nodes,
        rviz,
        shutdown_handler,
    ])