from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz = LaunchConfiguration('rviz')
    odom_topic = LaunchConfiguration('odom_topic')
    lidar_topic = LaunchConfiguration('lidar_topic')

    return LaunchDescription([

        DeclareLaunchArgument(
            'rviz',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'odom_topic',
            default_value='/Odometry'
        ),

        DeclareLaunchArgument(
            'lidar_topic',
            default_value='/cloud_registered'
        ),

        Node(
            package='fast_lio_sam',
            executable='fast_lio_sam_node',
            name='fast_lio_sam_node',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('fast_lio_sam'),
                    'config',
                    'config_ros2.yaml'
                ])
            ],
            remappings=[
                ('/Odometry', odom_topic),
                ('/cloud_registered', lidar_topic),
            ],
        ),

        Node(
            condition=IfCondition(rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz_sam',
            arguments=[
                '-d',
                PathJoinSubstitution([
                    FindPackageShare('fast_lio_sam'),
                    'config',
                    'sam_rviz.rviz'
                ])
            ],
            output='screen',
        ),
    ])
