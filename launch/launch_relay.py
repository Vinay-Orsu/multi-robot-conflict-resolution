#!/usr/bin/env python3

import os, sys
import launch
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.substitutions import PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import ReplaceString
from webots_ros2_driver.webots_launcher import WebotsLauncher

# Package information
PKG = 'conflict-resolution-in-warehouse-robotics'
SHARE = get_package_share_directory(PKG)

sys.path.append(os.path.join(SHARE, 'conflict-resolution-in-warehouse-robotics'))

from utils import get_configurations
CONFIG = get_configurations('params')


# ---------------- RViz scenario API (simple) ----------------
def get_rviz_config_for_scenario(scenario_id: str) -> str:
    """
    Returns absolute RViz config path for a given scenario_id.
    Uses config/rviz/scenario_rviz_map.yaml (installed in share).
    Falls back to config/rviz/default.rviz.
    """
    scenario_id = (scenario_id or "").strip()

    mapping_yaml = os.path.join(SHARE, 'config', 'maps', f'{CONFIG["environment"]}_map.yaml')
    scenario_rviz = os.path.join(SHARE, 'config', 'rviz', 'scenarios', f'{CONFIG["scenario_id"]}.rviz')
    default_rviz = os.path.join(SHARE, 'config', 'rviz', 'default.rviz')

    if not os.path.exists(mapping_yaml):
        print(f"[RVIZ][WARN] Mapping file not found: {mapping_yaml}")
        print(f"[RVIZ][WARN] Using default RViz config: {default_rviz}")
        return default_rviz

    try:
        import yaml
        with open(mapping_yaml, 'r') as f:
            m = yaml.safe_load(f) or {}
        if not isinstance(m, dict):
            print(f"[RVIZ][WARN] scenario_rviz_map.yaml is not a dict. Using default.")
            return default_rviz
    except Exception as e:
        print(f"[RVIZ][WARN] Failed to read RViz mapping YAML: {e}")
        return default_rviz

    rel = m.get(scenario_id, None)
    if rel is None:
        rel = m.get("default", None)
    if rel is None:
        return default_rviz

    rel = str(rel).lstrip("/")
    cand1 = os.path.join(SHARE, 'config', 'rviz', rel)
    cand2 = os.path.join(SHARE, 'config', rel)

    if os.path.exists(cand1):
        return cand1
    if os.path.exists(cand2):
        return cand2

    print(f"[RVIZ][WARN] RViz config path in YAML not found for scenario '{scenario_id}': {rel}")
    print(f"[RVIZ][WARN] Tried: {cand1} and {cand2}")
    return default_rviz


def get_robot_launch_description(namespace: str) -> LaunchDescription:
    """SLAM + Nav2 for single robot; Nav2 consumes global /tf topics (no relays)."""

    nav2_params = ReplaceString(
        source_file=os.path.join(SHARE, 'config', 'nav2_namespaced.yaml'),
        replacements={
            "namespace": namespace,
            "MAP_PLACEHOLDER": os.path.join(SHARE, 'config', f"{CONFIG['environment']}_map.yaml")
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
            'map': os.path.join(SHARE, 'config', f"{CONFIG['environment']}_map.yaml"),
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

    # --- per-robot Nav2 ---
    turtlebots = [get_robot_launch_description(f'turtle{i}') for i in range(CONFIG['n_robots'])]

    # --- LivePoint per robot ---
    robot_names = [f"turtle{i}" for i in range(CONFIG['n_robots'])]

    resolution_params = get_configurations('resolution')
    resolution_params['neighbor_names'] = robot_names
    resolution_params['use_sim_time'] = CONFIG['use_sim_time']
    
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
                # Optional: if your LivePointNode still reads env vars, keep these.
                # If you remove env-var usage from the node, you can delete additional_env.
                additional_env={
                    'ROBOT_NAMESPACE': ns,
                    'ROBOT_ID': str(i),
                },
            )
        )

    # --- RVIZ per scenario ---
    scenario_id = str(CONFIG.get('scenario_id', '')).strip()
    rviz_cfg = get_rviz_config_for_scenario(scenario_id)

    print(f"[RVIZ] scenario_id = '{scenario_id}'")
    print(f"[RVIZ] using config  = '{rviz_cfg}'")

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
