import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory(
        'irc_rover_final_description'
    )

    urdf_file = os.path.join(
        package_dir,
        'rover_final_assembly_urdf',
        'rover_final_assembly_final.urdf'
    )

    rviz_config = os.path.join(package_dir, 'rover.rviz')
    meshes_dir = os.path.join(
        package_dir, 'rover_final_assembly_urdf', 'meshes'
    )

    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    # Replace old laptop-specific mesh paths with installed mesh paths.
    robot_description = re.sub(
        r'file://[^"]*/meshes/',
        lambda match: 'file://' + meshes_dir + '/',
        robot_description
    )

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
