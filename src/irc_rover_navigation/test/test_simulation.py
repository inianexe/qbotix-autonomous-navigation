"""Grid, motion and namespace regressions for the virtual rover; no DDS processes."""

import copy
import math
from pathlib import Path
import numpy as np
import pytest
import yaml
from irc_rover_navigation.simulation import (
    GridWorld,
    integrate,
    move_checked,
    estimate_floor,
)
from irc_rover_navigation.sim_config import navigation_parameters

ROOT = Path(__file__).resolve().parents[3]
SMALL = np.array([[-0.1, -0.1], [0.1, -0.1], [0.1, 0.1], [-0.1, 0.1]])


def test_raycast_exact_wall_distance_and_rotated_origin():
    data = np.zeros((10, 10), dtype=int)
    data[:, 8] = 100
    world = GridWorld(data, 0.1)
    assert world.ray(0.25, 0.55, 0.0, 2.0) == pytest.approx(0.55)
    rotated = GridWorld(data, 0.1, (2.0, 3.0, math.pi / 2))
    assert rotated.ray(1.45, 3.25, math.pi / 2, 2.0) == pytest.approx(0.55)


def test_unknown_and_outside_grid_are_opaque():
    data = np.zeros((10, 10), dtype=int)
    data[5, 5] = -1
    world = GridWorld(data, 0.1)
    assert world.ray(0.25, 0.55, 0.0, 2.0) == pytest.approx(0.25)
    assert world.ray(0.25, 0.25, math.pi, 2.0) == pytest.approx(0.25)
    assert math.isinf(world.ray(0.25, 0.25, 0.0, 0.2))


def test_diagonal_corner_cannot_skip_obstacle():
    data = np.zeros((5, 5), dtype=int)
    data[1, 2] = 100
    assert GridWorld(data, 1.0).ray(1.5, 1.5, math.pi / 4, 10.0) == pytest.approx(
        math.sqrt(0.5)
    )


def test_footprint_checks_interior_not_only_corners():
    data = np.zeros((40, 40), dtype=int)
    data[20, 20] = 100
    world = GridWorld(data, 0.1, (-2.0, -2.0, 0.0))
    large = np.array([[-0.7, -0.5], [0.7, -0.5], [0.7, 0.5], [-0.7, 0.5]])
    assert not world.footprint_free((0.0, 0.0, 0.0), large)
    assert world.footprint_free((-1.0, -1.0, 0.2), SMALL)


def test_outside_and_unknown_spawn_are_rejected():
    data = np.zeros((20, 20), dtype=int)
    data[10, 10] = -1
    world = GridWorld(data, 0.1, (-1.0, -1.0, 0.0))
    assert not world.footprint_free((0.0, 0.0, 0.0), SMALL)
    assert not world.footprint_free((0.99, 0.99, 0.0), SMALL)


def test_swept_motion_cannot_tunnel_through_thin_wall():
    data = np.zeros((100, 100), dtype=int)
    data[:, 50] = 100
    world = GridWorld(data, 0.1, (-5.0, -5.0, 0.0))
    pose, clear = move_checked(world, (-2.0, 0.0, 0.0), SMALL, 4.0, 0.0, 1.0)
    assert not clear and pose[0] < -0.1
    assert world.footprint_free(pose, SMALL)


def test_turn_sweep_checks_between_start_and_end():
    data = np.zeros((200, 200), dtype=int)
    data[112, 112] = 100
    world = GridWorld(data, 0.05, (-5.0, -5.0, 0.0))
    rectangle = np.array([[-1.0, -0.1], [1.0, -0.1], [1.0, 0.1], [-1.0, 0.1]])
    assert world.footprint_free((0.0, 0.0, 0.0), rectangle)
    assert world.footprint_free((0.0, 0.0, math.pi / 2), rectangle)
    pose, clear = move_checked(world, (0.0, 0.0, 0.0), rectangle, 0.0, 1.0, math.pi / 2)
    assert not clear and 0 < pose[2] < math.pi / 2


def test_arc_integration_and_complete_turn():
    assert np.allclose(
        integrate((0.0, 0.0, 0.0), 1.0, 1.0, math.pi / 2), (1.0, 1.0, math.pi / 2)
    )
    assert np.allclose(
        integrate((0.0, 0.0, 0.0), 0.0, 1.0, 2 * math.pi), (0.0, 0.0, 0.0), atol=1e-9
    )


@pytest.mark.parametrize("resolution", [0.0, -1.0, math.nan])
def test_invalid_map_resolution_rejected(resolution):
    with pytest.raises(ValueError):
        GridWorld(np.zeros((3, 3)), resolution)


def test_table_capture_floor_does_not_select_tabletop():
    x, y = np.meshgrid(np.linspace(-4, 4, 80), np.linspace(-4, 4, 80))
    floor = np.stack((x.ravel(), y.ravel(), np.full(x.size, -0.8)), axis=1)
    table = np.stack((x.ravel() / 10, y.ravel() / 10, np.zeros(x.size)), axis=1)
    assert estimate_floor(np.concatenate((floor, table))) == pytest.approx(-0.8)
    assert estimate_floor(table) is None


def test_simulation_configuration_does_not_modify_hardware_params():
    base = yaml.safe_load(
        (ROOT / "src/irc_rover_navigation/config/nav2_params_rover.yaml").read_text()
    )
    before = copy.deepcopy(base)
    cfg = navigation_parameters(base, SMALL)
    assert base == before
    assert (
        cfg["collision_monitor"]["ros__parameters"]["cmd_vel_out_topic"]
        == "/sim/cmd_vel"
    )
    assert cfg["bt_navigator"]["ros__parameters"]["odom_topic"] == "/sim/odom"
    for kind in ("local_costmap", "global_costmap"):
        costmap = cfg[kind][kind]["ros__parameters"]
        assert "terrain_layer" not in costmap["plugins"]
        assert costmap["static_layer"]["map_topic"] == "/sim/map"
        assert costmap["obstacle_layer"]["scan"]["clearing"] is False
        assert costmap["footprint"]
    assert "docking_server" not in cfg


def test_namespace_launch_and_no_physical_nodes(monkeypatch, tmp_path):
    pytest.importorskip("launch_ros")
    import importlib.util
    import ament_index_python.packages
    from launch import LaunchContext
    from launch_ros.utilities import evaluate_parameters
    from launch.utilities import (
        perform_substitutions,
        normalize_to_list_of_substitutions,
    )

    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))

    def share(package):
        return (
            str(ROOT / "src/ro4(final)/ro4")
            if package == "irc_rover_final_description"
            else str(ROOT / "src" / package)
        )

    monkeypatch.setattr(
        ament_index_python.packages, "get_package_share_directory", share
    )
    (tmp_path / "room.pgm").write_text("P2\n2 2\n255\n255 255 255 255\n")
    (tmp_path / "room.yaml").write_text(
        "image: room.pgm\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
    )
    spec = importlib.util.spec_from_file_location(
        "virtual_launch", ROOT / "src/irc_rover_navigation/launch/simulation.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "map": str(tmp_path / "room.yaml"),
            "cloud": "",
            "x": "0.",
            "y": "0.",
            "yaw": "0.",
            "use_rviz": "false",
        }
    )
    for action in module.setup(context):
        assert (
            perform_substitutions(
                context,
                normalize_to_list_of_substitutions(action._Node__node_namespace),
            ).strip("/")
            == "sim"
        )
        evaluate_parameters(context, action._Node__parameters)
        package = perform_substitutions(
            context, normalize_to_list_of_substitutions(action.node_package)
        )
        assert package not in (
            "livox_ros_driver2",
            "fast_lio",
            "fast_lio_sam",
            "micro_ros_agent",
        )


def test_capture_without_height_produces_a_flagged_sensor_slice():
    from irc_rover_navigation.simulation import StationaryGrid

    mapper = StationaryGrid()
    mapper.update(np.array([[2.0, 0.0, 0.0]]), np.array([0.0, 0.0]))
    data = mapper.occupancy()
    x, y = mapper.cell([2.0, 0.0])
    assert data[y, x] == 100
    x, y = mapper.cell([1.0, 0.0])
    assert data[y, x] == 0
    x, y = mapper.cell([0.0, 0.0])
    assert data[y, x] == -1
    assert mapper.ground is None


def test_visible_floor_resets_projection_and_does_not_become_obstacle():
    from irc_rover_navigation.simulation import StationaryGrid

    mapper = StationaryGrid()
    mapper.update(np.array([[2.0, 0.0, 0.0]]), np.array([0.0, 0.0]))
    mapper.reset(-0.8)
    mapper.update(np.array([[2.0, 0.0, -0.8]]), np.array([0.0, 0.0]))
    x, y = mapper.cell([2.0, 0.0])
    assert mapper.occupancy()[y, x] == 0


def test_snapshot_without_visible_floor_records_unknown_ground(tmp_path):
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from std_srvs.srv import Trigger
    from irc_rover_navigation.stationary_capture import StationaryCapture

    path = tmp_path / "room.npz"
    node = SimpleNamespace(
        ground=None, cloud_file=str(path), history=[np.array([[2.0, 0.0, 0.0]])]
    )
    response = StationaryCapture.save_cloud(node, None, Trigger.Response())
    assert response.success
    with np.load(path, allow_pickle=False) as data:
        assert not bool(data["ground_observed"])
        assert data["points"].shape == (1, 3)
    assert not StationaryCapture.save_cloud(node, None, Trigger.Response()).success


def test_capture_launch_needs_no_height_or_rover_mount(monkeypatch, tmp_path):
    pytest.importorskip("launch_ros")
    import importlib.util
    import ament_index_python.packages
    from launch import LaunchContext
    from launch_ros.utilities import evaluate_parameters
    from launch.utilities import (
        normalize_to_list_of_substitutions,
        perform_substitutions,
    )

    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))

    def share(package):
        return (
            str(ROOT / "src/ro4(final)/ro4")
            if package == "irc_rover_final_description"
            else str(ROOT / "src" / package)
        )

    monkeypatch.setattr(
        ament_index_python.packages, "get_package_share_directory", share
    )
    spec = importlib.util.spec_from_file_location(
        "capture_launch",
        ROOT / "src/irc_rover_navigation/launch/stationary_capture.launch.py",
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "ground_z": "auto",
            "table_height": "0.0",
            "cloud_file": "",
            "lidar_config": str(
                ROOT / "src/livox_ros_driver2/config/MID360_config.json"
            ),
            "use_rviz": "false",
        }
    )
    for action in module.setup(context):
        if hasattr(action, "_Node__parameters"):
            evaluate_parameters(context, action._Node__parameters)
            package = perform_substitutions(
                context, normalize_to_list_of_substitutions(action.node_package)
            )
            assert package not in (
                "robot_state_publisher",
                "joint_state_publisher",
                "micro_ros_agent",
            )
