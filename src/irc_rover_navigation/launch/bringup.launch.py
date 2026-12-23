"""Single AGX bringup; motor output starts disarmed."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("irc_rover_navigation"))
    args = [
        DeclareLaunchArgument("navigation", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("start_driver", default_value="true"),
        DeclareLaunchArgument(
            "hardware_file", default_value=str(share / "config/hardware.yaml")
        ),
        DeclareLaunchArgument(
            "lidar_config",
            default_value=str(
                Path(get_package_share_directory("livox_ros_driver2"))
                / "config/MID360_config.json"
            ),
        ),
    ]
    common = {
        key: LaunchConfiguration(key) for key in ("hardware_file", "use_sim_time")
    }
    args.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/sensors.launch.py")),
            launch_arguments={
                **common,
                "start_driver": LaunchConfiguration("start_driver"),
                "lidar_config": LaunchConfiguration("lidar_config"),
            }.items(),
        )
    )
    args.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/navigation.launch.py")),
            condition=IfCondition(LaunchConfiguration("navigation")),
            launch_arguments={
                **common,
                "use_rviz": LaunchConfiguration("use_rviz"),
            }.items(),
        )
    )
    # RViz is also usable for mapping without launching Nav2.
    from launch.conditions import UnlessCondition
    from launch.actions import GroupAction

    args.append(
        GroupAction(
            condition=UnlessCondition(LaunchConfiguration("navigation")),
            actions=[
                Node(
                    package="rviz2",
                    executable="rviz2",
                    condition=IfCondition(LaunchConfiguration("use_rviz")),
                    arguments=["-d", str(share / "config/rover_navigation.rviz")],
                    parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
                )
            ],
        )
    )
    return LaunchDescription(args)
