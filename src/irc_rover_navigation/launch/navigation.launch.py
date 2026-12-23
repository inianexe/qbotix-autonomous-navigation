"""Nav2 plus protected manual input and a single calibrated physical output gate.

Start sensors.launch.py first, or use bringup.launch.py. No duplicate TF publishers.
"""

import json
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from irc_rover_navigation.launch_utils import deployment


def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    sim = get("use_sim_time").lower() == "true"
    share, xml, hw, t_bi, height, footprint, boxes = deployment(get("hardware_file"))
    cfg = yaml.safe_load(Path(get("params_file")).read_text())
    for key in ("local_costmap", "global_costmap"):
        cfg[key][key]["ros__parameters"]["footprint"] = json.dumps(footprint)
    for zone in ("FootprintApproach", "FootprintStop"):
        polygon = cfg["collision_monitor"]["ros__parameters"][zone]
        polygon.pop("footprint_topic", None)
        polygon["points"] = json.dumps(footprint)
    # One deployment file drives the controller and final gate limits.
    follow = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    follow["vx_max"] = float(hw["autonomous_max_linear"])
    follow["vx_min"] = -float(hw["autonomous_max_linear"]) / 2
    follow["wz_max"] = float(hw["autonomous_max_angular"])
    smooth = cfg["velocity_smoother"]["ros__parameters"]
    smooth["max_velocity"] = [follow["vx_max"], 0.0, follow["wz_max"]]
    smooth["min_velocity"] = [follow["vx_min"], 0.0, -follow["wz_max"]]
    # Nav2 wrappers may inspect this explicitly on newer ROS releases.
    for node in cfg.values():
        if isinstance(node, dict) and "ros__parameters" in node:
            node["ros__parameters"]["use_sim_time"] = sim
    with tempfile.NamedTemporaryFile(
        mode="w", prefix="qbotix_nav_", suffix=".yaml", delete=False
    ) as stream:
        yaml.safe_dump(cfg, stream, sort_keys=False)
        params = stream.name
    monitor = cfg["collision_monitor"]["ros__parameters"].copy()
    monitor.update(
        {
            "cmd_vel_in_topic": "/manual/cmd_vel",
            "cmd_vel_out_topic": "/manual/checked_cmd_vel",
            "state_topic": "/manual/collision_state",
            "use_sim_time": sim,
        }
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(
                    Path(get_package_share_directory("nav2_bringup"))
                    / "launch/navigation_launch.py"
                )
            ),
            launch_arguments={
                "params_file": params,
                "use_sim_time": str(sim).lower(),
                "use_composition": "False",
                "use_respawn": "False",
                "autostart": "true",
            }.items(),
        ),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="manual_collision_monitor",
            parameters=[monitor],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="manual_lifecycle_manager",
            parameters=[
                {
                    "use_sim_time": sim,
                    "autostart": True,
                    "node_names": ["manual_collision_monitor"],
                }
            ],
        ),
        Node(
            package="irc_rover_navigation",
            executable="command_gate",
            name="command_gate",
            output="screen",
            parameters=[hw, {"use_sim_time": sim}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(share / "config/rover_navigation.rviz")],
            parameters=[{"use_sim_time": sim}],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("irc_rover_navigation"))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "hardware_file", default_value=str(share / "config/hardware.yaml")
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=str(share / "config/nav2_params_rover.yaml"),
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            OpaqueFunction(function=setup),
        ]
    )
