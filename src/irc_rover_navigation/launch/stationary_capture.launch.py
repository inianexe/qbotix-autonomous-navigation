"""Capture a real room with the MID-360 on a table, independently of rover mounts."""

from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    SetEnvironmentVariable,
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
from irc_rover_navigation.geometry import matrix_quaternion, origin, transform
import numpy as np


def setup(context):
    share = Path(get_package_share_directory("irc_rover_navigation"))
    config = share / "config/mid360.yaml"
    internal = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]["mapping"]
    description = (
        Path(get_package_share_directory("irc_rover_final_description"))
        / "rover_final_assembly_urdf/rover_final_assembly_final.urdf"
    )
    sensor_joint = (
        ET.parse(description).getroot().find("joint[@name='livox_frame_joint']")
    )
    housing_to_lidar = origin(sensor_joint.find("origin"))
    imu_to_lidar = transform(
        internal["extrinsic_T"], np.array(internal["extrinsic_R"]).reshape(3, 3)
    )
    imu_above_base = float((housing_to_lidar @ np.linalg.inv(imu_to_lidar))[2, 3])
    q = matrix_quaternion(np.array(internal["extrinsic_R"]).reshape(3, 3))
    args = ["--frame-id", "body", "--child-frame-id", "livox_frame"]
    for key, val in zip(
        ("--x", "--y", "--z", "--qx", "--qy", "--qz", "--qw"),
        [*internal["extrinsic_T"], *q],
    ):
        args += [key, str(float(val))]
    nodes = [
        Node(
            package="livox_ros_driver2",
            executable="livox_ros_driver2_node",
            name="livox_lidar_publisher",
            output="screen",
            parameters=[
                {
                    "xfer_format": 1,
                    "multi_topic": 0,
                    "data_src": 0,
                    "publish_freq": 10.0,
                    "output_data_type": 0,
                    "frame_id": "livox_frame",
                    "user_config_path": LaunchConfiguration("lidar_config"),
                }
            ],
        ),
        Node(
            package="irc_rover_navigation",
            executable="imu_unit_relay",
            remappings=[("imu_in", "/livox/imu"), ("imu_out", "/livox/imu_si")],
        ),
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="laser_mapping",
            parameters=[str(config), {"use_sim_time": False}],
            output="screen",
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="capture_internal_extrinsics",
            arguments=args,
        ),
        Node(
            package="irc_rover_navigation",
            executable="stationary_capture",
            output="screen",
            parameters=[
                {
                    "table_height": ParameterValue(
                        LaunchConfiguration("table_height"), value_type=float
                    ),
                    "imu_origin_above_base": imu_above_base,
                    "ground_z": ParameterValue(
                        LaunchConfiguration("ground_z"), value_type=str
                    ),
                    "cloud_file": ParameterValue(
                        LaunchConfiguration("cloud_file"), value_type=str
                    ),
                }
            ],
        ),
        Node(
            package="octomap_server",
            executable="octomap_server_node",
            name="capture_octomap",
            output="screen",
            remappings=[
                ("cloud_in", "/capture/cloud_sensor"),
                ("projected_map", "/capture/octomap_projection"),
            ],
            parameters=[
                {
                    "frame_id": "camera_init",
                    "base_frame_id": "body",
                    "resolution": 0.10,
                    "filter_ground_plane": False,
                    "point_cloud_min_z": -100.0,
                    "point_cloud_max_z": 100.0,
                    "occupancy_min_z": -100.0,
                    "occupancy_max_z": 100.0,
                    "ground_filter.distance": 0.04,
                    "ground_filter.angle": 0.15,
                    "ground_filter.plane_distance": 0.10,
                    "sensor_model.max_range": 12.0,
                    "latch": True,
                    "use_sim_time": False,
                }
            ],
        ),
    ]
    result = list(nodes)
    for node in nodes:
        result.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=node,
                    on_exit=[
                        EmitEvent(event=Shutdown(reason="Capture process exited"))
                    ],
                )
            )
        )
    result.append(
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(share / "config/stationary_capture.rviz")],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )
    return result


def generate_launch_description():
    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_DOMAIN_ID", "83"),
            DeclareLaunchArgument(
                "lidar_config",
                default_value=str(
                    Path(get_package_share_directory("livox_ros_driver2"))
                    / "config/MID360_config.json"
                ),
            ),
            DeclareLaunchArgument(
                "ground_z",
                default_value="auto",
                description="Floor Z in camera_init, or auto for a visible flat floor below the table",
            ),
            DeclareLaunchArgument(
                "table_height",
                default_value="0.0",
                description="Measured floor-to-device-bottom height in metres; zero means auto",
            ),
            DeclareLaunchArgument(
                "cloud_file",
                default_value="",
                description="Optional new .npz snapshot output path",
            ),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            OpaqueFunction(function=setup),
        ]
    )
