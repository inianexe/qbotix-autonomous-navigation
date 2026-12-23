"""Construct launch actions and evaluate parameters without starting processes."""

import importlib.util
from pathlib import Path
import pytest

pytest.importorskip("launch_ros")
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters

ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize("name", ["sensors", "navigation", "bringup"])
def test_launch_construction_and_deployment_parameters(name, monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))

    def share(package):
        if package == "irc_rover_final_description":
            return str(ROOT / "src/ro4(final)/ro4")
        if package == "fast_lio_sam":
            return str(ROOT / "src/fast_lio_sam/fast_lio_sam")
        return str(ROOT / "src" / package)

    import ament_index_python.packages
    import irc_rover_navigation.launch_utils as helpers

    monkeypatch.setattr(
        ament_index_python.packages, "get_package_share_directory", share
    )
    monkeypatch.setattr(helpers, "get_package_share_directory", share)
    spec = importlib.util.spec_from_file_location(
        name, ROOT / f"src/irc_rover_navigation/launch/{name}.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    assert len(description.entities) > 2
    if name == "bringup":
        return
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "hardware_file": str(
                ROOT / "src/irc_rover_navigation/config/hardware.yaml"
            ),
            "lidar_config": str(
                ROOT / "src/livox_ros_driver2/config/MID360_config.json"
            ),
            "start_driver": "true",
            "use_sim_time": "false",
            "use_rviz": "false",
            "params_file": str(
                ROOT / "src/irc_rover_navigation/config/nav2_params_rover.yaml"
            ),
        }
    )
    actions = module.setup(context)
    assert len(actions) > 2
    for action in actions:
        if hasattr(action, "_Node__parameters"):
            evaluated = evaluate_parameters(context, action._Node__parameters)
            assert isinstance(evaluated, (list, tuple))
            for parameters in evaluated:
                if (
                    isinstance(parameters, dict)
                    and parameters.get("base_frame_id") == "terrain_local"
                ):
                    assert parameters["filter_ground_plane"] is True
                    assert parameters["point_cloud_min_z"] < 0
                    assert "filter_ground" not in parameters


def test_default_configuration_is_disarmed_and_feedback_is_base_frame():
    import yaml

    hardware = yaml.safe_load(
        (ROOT / "src/irc_rover_navigation/config/hardware.yaml").read_text()
    )
    assert hardware["drive_calibrated"] is False
    assert hardware["firmware_watchdog_confirmed"] is False
    params = yaml.safe_load(
        (ROOT / "src/irc_rover_navigation/config/nav2_params_rover.yaml").read_text()
    )
    assert params["controller_server"]["ros__parameters"]["odom_topic"] == "/odom"
    assert (
        params["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"]
        == "camera_init"
    )
    assert (
        "static_layer"
        in params["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"]
    )
    assert (
        params["collision_monitor"]["ros__parameters"]["cmd_vel_out_topic"]
        == "/autonomy/cmd_vel"
    )
