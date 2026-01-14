from setuptools import setup
package_name = 'lit_bringup'
setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/slam_nav2_auto.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='SLAM + Nav2 + RViz + auto waypoint patrol',
    license='MIT',
    entry_points={'console_scripts':['auto_patrol = lit_bringup.auto_patrol:main']},
)
