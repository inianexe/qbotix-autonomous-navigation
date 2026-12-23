
from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'irc_rover_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            os.path.join('share', package_name),
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.rviz') + glob('config/*.json'),
        ),
        (
            os.path.join('share', package_name, 'maps'),
            glob('maps/*'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rover2027',
    maintainer_email='rover2027@todo.todo',
    description='IRC rover autonomous navigation configuration',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rover_sim = irc_rover_navigation.rover_sim:main',
            'stationary_capture = irc_rover_navigation.stationary_capture:main',
            'enable_control = irc_rover_navigation.enable_control:main',
            'command_gate = irc_rover_navigation.command_gate:main',
            'perception_cloud = irc_rover_navigation.perception_cloud:main',
            'odom_adapter = irc_rover_navigation.odom_adapter:main',
            'imu_unit_relay = irc_rover_navigation.imu_unit_relay:main',
            'gnss_waypoint_navigator = irc_rover_navigation.gnss_waypoint_navigator:main',
        ],
    },
)
