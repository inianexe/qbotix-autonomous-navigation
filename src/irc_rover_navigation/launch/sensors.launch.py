"""Live MID-360, URDF, continuous LIO, sensor-origin occupancy and terrain mapping."""

from pathlib import Path
import numpy as np
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    EmitEvent,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from irc_rover_navigation.launch_utils import deployment
from irc_rover_navigation.geometry import matrix_quaternion


def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    sim = get("use_sim_time").lower() == "true"
    share, xml, hw, t_bi, height, footprint, boxes = deployment(get("hardware_file"))
    common = {"use_sim_time": sim}
    inv = np.linalg.inv(t_bi)
    q = matrix_quaternion(inv[:3, :3])
    static_args = ["--frame-id", "body", "--child-frame-id", "base_link"]
    for key, val in zip(
        ["--x", "--y", "--z", "--qx", "--qy", "--qz", "--qw"], [*inv[:3, 3], *q]
    ):
        static_args += [key, str(float(val))]
    driver = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_driver")),
        parameters=[
            common,
            {
                "xfer_format": 1,
                "multi_topic": 0,
                "data_src": 0,
                "publish_freq": 10.0,
                "output_data_type": 0,
                "frame_id": "livox_frame",
                "user_config_path": get("lidar_config"),
                "cmdline_input_bd_code": "livox0000000001",
            },
        ],
    )
    fast = Node(
        package="fast_lio",
        executable="fastlio_mapping",
        name="laser_mapping",
        output="screen",
        parameters=[str(share / "config/mid360.yaml"), common],
    )
    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                common,
                {"robot_description": ParameterValue(xml, value_type=str)},
            ],
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            parameters=[
                common,
                {"robot_description": ParameterValue(xml, value_type=str)},
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="imu_to_chassis",
            arguments=static_args,
            parameters=[common],
        ),
        driver,
        Node(
            package="irc_rover_navigation",
            executable="imu_unit_relay",
            parameters=[common],
            remappings=[("imu_in", "/livox/imu"), ("imu_out", "/livox/imu_si")],
        ),
        fast,
        Node(
            package="fast_lio_sam",
            executable="fast_lio_sam_node",
            name="fast_lio_sam_node",
            output="screen",
            parameters=[
                str(
                    Path(get_package_share_directory("fast_lio_sam"))
                    / "config/config_ros2.yaml"
                ),
                common,
                {"loop.enable": False},
            ],
        ),
        Node(
            package="irc_rover_navigation",
            executable="odom_adapter",
            parameters=[
                common,
                {
                    "base_to_imu": list(map(float, t_bi.flatten())),
                    "base_height": height,
                },
            ],
        ),
        Node(
            package="irc_rover_navigation",
            executable="perception_cloud",
            parameters=[
                common,
                {
                    "self_boxes": [
                        float(x) for box in boxes for bound in box for x in bound
                    ]
                },
            ],
        ),
        Node(
            package="octomap_server",
            executable="octomap_server_node",
            name="octomap_server",
            output="screen",
            remappings=[("cloud_in", "/perception/cloud_sensor")],
            parameters=[
                common,
                {
                    "resolution": 0.10,
                    "frame_id": "map",
                    "base_frame_id": "terrain_local",
                    "sensor_model.max_range": 15.0,
                    "latch": True,
                    "filter_ground_plane": True,
                    "ground_filter.distance": 0.04,
                    "ground_filter.angle": 0.15,
                    "ground_filter.plane_distance": 0.10,
                    "point_cloud_min_z": -0.25,
                    "point_cloud_max_z": 2.0,
                    "occupancy_min_z": -100.0,
                    "occupancy_max_z": 100.0,
                },
            ],
        ),
    ]
    for package, name, config in [
        ("irc_rover_terrain", "terrain_preprocessor", "terrain_preprocessor.yaml"),
        ("irc_rover_terrain_features", "terrain_features", "terrain_features.yaml"),
        ("irc_rover_traversability", "traversability", "traversability.yaml"),
    ]:
        nodes.append(
            Node(
                package=package,
                executable=name,
                name=name,
                output="screen",
                parameters=[
                    str(Path(get_package_share_directory(package)) / "config" / config),
                    common,
                ],
            )
        )
    for node in list(nodes):
        nodes.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=node,
                    on_exit=[
                        EmitEvent(
                            event=Shutdown(
                                reason="Critical sensor/estimator process exited"
                            )
                        )
                    ],
                )
            )
        )
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory("irc_rover_navigation"))
    lidar = (
        Path(get_package_share_directory("livox_ros_driver2"))
        / "config/MID360_config.json"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "hardware_file", default_value=str(share / "config/hardware.yaml")
            ),
            DeclareLaunchArgument("lidar_config", default_value=str(lidar)),
            DeclareLaunchArgument("start_driver", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=setup),
        ]
    )
