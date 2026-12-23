"""Isolated RViz/Nav2 rehearsal against a saved real map. No driver, agent or gate."""

from pathlib import Path
import re
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from irc_rover_navigation.geometry import model_geometry
from irc_rover_navigation.sim_config import navigation_parameters


def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    share = Path(get_package_share_directory("irc_rover_navigation"))
    if get("cloud") and not Path(get("cloud")).expanduser().is_file():
        raise ValueError("Captured cloud file does not exist")
    desc = (
        Path(get_package_share_directory("irc_rover_final_description"))
        / "rover_final_assembly_urdf"
    )
    map_file = Path(get("map")).expanduser().resolve()
    if not map_file.is_file():
        raise ValueError(f"Save the real occupancy map first: {map_file}")
    meta = yaml.safe_load(map_file.read_text())
    image = Path(meta["image"])
    image = image if image.is_absolute() else map_file.parent / image
    if not image.is_file():
        raise ValueError(f"Map image missing: {image}")
    xml = (desc / "rover_final_assembly_final.urdf").read_text()
    xml = re.sub(r'file://[^"]+/meshes/', "file://" + str(desc / "meshes") + "/", xml)
    _, lo, hi, footprint = model_geometry(xml, desc / "meshes", 0.08)
    cfg = navigation_parameters(
        yaml.safe_load((share / "config/nav2_params_rover.yaml").read_text()), footprint
    )
    with tempfile.NamedTemporaryFile(
        mode="w", prefix="qbotix_sim_", suffix=".yaml", delete=False
    ) as f:
        yaml.safe_dump({"sim": cfg}, f, sort_keys=False)
        params = f.name
    tf = [("/tf", "/sim/tf"), ("/tf_static", "/sim/tf_static")]

    def node(package, executable, name, parameters, remappings=None, **kwargs):
        return Node(
            package=package,
            executable=executable,
            name=name,
            namespace="sim",
            parameters=parameters,
            remappings=tf + (remappings or []),
            output="screen",
            **kwargs,
        )

    nodes = [
        node(
            "robot_state_publisher",
            "robot_state_publisher",
            "robot_state_publisher",
            [
                {
                    "robot_description": ParameterValue(xml, value_type=str),
                    "frame_prefix": "sim/",
                }
            ],
        ),
        node(
            "irc_rover_navigation",
            "rover_sim",
            "rover_sim",
            [
                {
                    "model_xml": ParameterValue(xml, value_type=str),
                    "base_height": float(-lo[2]),
                    "footprint": [float(v) for p in footprint for v in p],
                    "initial_pose": [
                        float(get("x")),
                        float(get("y")),
                        float(get("yaw")),
                    ],
                    "environment_file": get("cloud"),
                }
            ],
        ),
        node(
            "tf2_ros",
            "static_transform_publisher",
            "map_to_odom",
            [],
            arguments=["--frame-id", "sim/map", "--child-frame-id", "sim/odom"],
        ),
        node(
            "tf2_ros",
            "static_transform_publisher",
            "virtual_scan_frame",
            [],
            arguments=[
                "--frame-id",
                "sim/base_link",
                "--child-frame-id",
                "sim/scan_frame",
            ],
        ),
        node(
            "nav2_map_server",
            "map_server",
            "map_server",
            [
                {
                    "yaml_filename": str(map_file),
                    "frame_id": "sim/map",
                    "topic_name": "map",
                    "use_sim_time": False,
                }
            ],
        ),
    ]
    managed = ["map_server"]
    for package, executable, name in [
        ("nav2_controller", "controller_server", "controller_server"),
        ("nav2_planner", "planner_server", "planner_server"),
        ("nav2_smoother", "smoother_server", "smoother_server"),
        ("nav2_behaviors", "behavior_server", "behavior_server"),
        ("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        ("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower"),
        ("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother"),
        ("nav2_collision_monitor", "collision_monitor", "collision_monitor"),
    ]:
        remaps = (
            [("cmd_vel", "/sim/cmd_vel_nav")]
            if name in ("controller_server", "behavior_server", "velocity_smoother")
            else []
        )
        nodes.append(node(package, executable, name, [params], remappings=remaps))
        managed.append(name)
    nodes.append(
        node(
            "nav2_lifecycle_manager",
            "lifecycle_manager",
            "lifecycle_manager",
            [{"autostart": True, "node_names": managed, "use_sim_time": False}],
        )
    )
    nodes.append(
        node(
            "rviz2",
            "rviz2",
            "rviz2",
            [{"use_sim_time": False}],
            arguments=["-d", str(share / "config/simulation.rviz")],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_DOMAIN_ID", "84"),
            DeclareLaunchArgument(
                "map", description="Saved map YAML from stationary real capture"
            ),
            DeclareLaunchArgument(
                "cloud",
                default_value="",
                description="Optional captured environment NPZ",
            ),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            OpaqueFunction(function=setup),
        ]
    )
