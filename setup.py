from setuptools import setup
from glob import glob
import os

package_name = 'conflict-resolution-in-warehouse-robotics'


def collect_files(directory):
    files = []
    for root, _, filenames in os.walk(directory):
        for filename in filenames:
            files.append(os.path.join(root, filename))
    return files


data_files = [
    # Required for ament package discovery
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),

    # Configs
    ('share/' + package_name + '/config', collect_files('config')),
    ('share/' + package_name + '/config/rviz', glob('config/rviz/*.rviz')),
    ('share/' + package_name + '/config/rviz/scenarios', glob('config/rviz/scenarios/*.rviz')),
    ('share/' + package_name + '/config/scenarios', glob('config/scenarios/*.yaml')),

    # Launch files
    ('share/' + package_name + '/launch', glob('launch/*.py')),

    # Worlds
    ('share/' + package_name + '/worlds', glob('worlds/*.wbt')),

    # Environments
    ('share/' + package_name + '/environments', collect_files('environments')),

    # Controllers
    ('share/' + package_name + '/controllers/supervisor', collect_files('controllers/supervisor')),
    ('share/' + package_name + '/controllers/turtlebot_controller', collect_files('controllers/turtlebot_controller')),

    # Conflict resolution package
    ('share/' + package_name + '/conflict-resolution-in-warehouse-robotics', collect_files('conflict-resolution-in-warehouse-robotics')),

    # URDFs
    ('share/' + package_name + '/urdf', collect_files('urdf')),

    # Protos
    ('share/' + package_name + '/protos', collect_files('protos')),
    ('share/' + package_name + '/protos/meshes', collect_files('protos/meshes')),
]


setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Noah Steinkrueger',
    maintainer_email='noah.steinkrueger@utn.de',
    description='Conflict resolution in warehouse robotics (Webots + ROS 2)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'conflict_robot_controller = conflict_resolution_in_warehouse_robotics.conflict_robot_controller:main',
            'conflict_supervisor = conflict_resolution_in_warehouse_robotics.conflict_supervisor:main',
            'turtle_tf_relay = conflict_resolution_in_warehouse_robotics.turtle_tf_relay:main',
            'costmap_clear_on_initialpose = conflict_resolution_in_warehouse_robotics.costmap_clear_on_initialpose:main',
            'resolution_node = conflict_resolution_in_warehouse_robotics.resolution:main',
        ],
    },
)
