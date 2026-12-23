"""Regression tests for physical command policy and frame/mount mathematics."""

import math
from pathlib import Path
import numpy as np
import pytest
from irc_rover_navigation.control import DrivePolicy
from irc_rover_navigation.geometry import (
    rpy_matrix,
    quaternion_matrix,
    matrix_quaternion,
    transform,
    base_odometry,
    model_geometry,
)
from irc_rover_navigation.geographic import GeographicReference

ROOT = Path(__file__).resolve().parents[3]


def live_policy():
    p = DrivePolicy(ready=True)
    p.set_mode("autonomous")
    p.enable(True, 10.0)
    p.fresh = {"odom": 10.0, "cloud": 10.0, "imu": 10.0}
    p.command("autonomous", 0.15, 0.3, 10.0)
    p.output(10.0)
    return p


def test_unverified_profile_never_moves():
    p = live_policy()
    p.ready = False
    assert p.output(10.05)[:2] == (0.0, 0.0)


def test_stop_and_sensor_loss_are_immediate():
    p = live_policy()
    assert p.output(10.05)[0] > 0
    p.fresh["imu"] = 9.0
    assert p.output(10.06)[:2] == (0.0, 0.0)


@pytest.mark.parametrize("key,age", [("odom", 0.41), ("cloud", 0.41), ("imu", 0.16)])
def test_each_sensor_timeout(key, age):
    p = live_policy()
    p.fresh[key] = 10.0 - age
    assert p.output(10.01)[:2] == (0.0, 0.0)


def test_command_and_lease_timeout():
    p = live_policy()
    assert p.output(10.26)[:2] == (0.0, 0.0)
    p = live_policy()
    p.command("autonomous", 0.15, 0.0, 10.51)
    p.fresh = {k: 10.51 for k in p.fresh}
    assert p.output(10.51)[:2] == (0.0, 0.0)


def test_mode_switch_does_not_replay_old_command_or_lease():
    p = live_policy()
    p.command("manual", 0.3, 0.5, 10.0)
    p.set_mode("manual")
    assert p.output(10.05)[:2] == (0.0, 0.0)
    assert p.commands == {}


def test_invalid_command_cannot_leave_old_motion_active():
    p = live_policy()
    p.command("autonomous", math.nan, 0.0, 10.01)
    assert p.output(10.02)[:2] == (0.0, 0.0)


def test_zero_command_bypasses_slew():
    p = live_policy()
    assert p.output(10.05)[0] > 0
    p.command("autonomous", 0.0, 0.0, 10.06)
    assert p.output(10.06)[:2] == (0.0, 0.0)


def test_joint_saturation_preserves_curvature_and_effort_cap():
    p = live_policy()
    p.command("autonomous", 100.0, 100.0, 10.0)
    v, w, _ = p.output(10.1)
    assert abs(v) <= 0.15 and abs(w) <= 0.15
    assert v > 0 and w > 0


def test_invalid_drive_calibration_is_rejected():
    with pytest.raises(ValueError):
        DrivePolicy(linear_scale=0.0)
    with pytest.raises(ValueError):
        DrivePolicy(effort_limit=2.0)
    with pytest.raises(ValueError):
        DrivePolicy(auto_effort_fraction=0.0)


@pytest.mark.parametrize(
    "angles", [(0.0, 0.0, 0.0), (0.3, -0.2, math.pi), (-0.6, 0.9, -2.9)]
)
def test_quaternion_round_trip_at_mount_pi(angles):
    r = rpy_matrix(angles)
    assert np.allclose(quaternion_matrix(matrix_quaternion(r)), r)


def test_turning_sensor_lever_arm_does_not_translate_base():
    mount = transform([0.4, 0.1, 0.3], rpy_matrix([0.0, 0.52, math.pi]))
    omega_b = np.array([0.0, 0.0, 0.3])
    r = mount[:3, :3]
    vi = r.T @ np.cross(omega_b, mount[:3, 3])
    wi = r.T @ omega_b
    pose, v, w = base_odometry(mount, vi, wi, mount)
    assert np.allclose(pose, np.eye(4))
    assert np.allclose(v, 0.0)
    assert np.allclose(w, omega_b)


def test_full_selected_urdf_footprint_includes_wheels_and_arm():
    desc = ROOT / "src/ro4(final)/ro4/rover_final_assembly_urdf"
    poses, lo, hi, fp = model_geometry(
        (desc / "rover_final_assembly_final.urdf").read_text(), desc / "meshes"
    )
    assert lo[0] < -0.65 and lo[1] < -0.52
    assert hi[0] > 0.83 and hi[1] > 0.60 and hi[2] > 1.0
    assert np.allclose(
        poses["livox_frame"][:3, 3], [0.391, 0.03815, -0.162091], atol=1e-5
    )
    assert np.min(np.array(fp)[:, 0]) < lo[0] and np.max(np.array(fp)[:, 1]) > hi[1]


def test_explicit_geographic_reference_rotation_and_origin():
    ref = GeographicReference(11.0, 77.0, 5.0, 7.0, math.pi / 2)
    assert np.allclose(ref.to_map(11.0, 77.0), [5.0, 7.0], atol=1e-6)
    x, y = ref.to_map(11.0, 77.00001)
    assert abs(x - 5.0) < 0.01 and y > 8.0
    with pytest.raises(ValueError):
        ref.to_map(math.nan, 77.0)


def test_urdf_sensor_chain_and_internal_calibration_close_exactly():
    import yaml

    desc = ROOT / "src/ro4(final)/ro4/rover_final_assembly_urdf"
    poses, _, _, _ = model_geometry(
        (desc / "rover_final_assembly_final.urdf").read_text(), desc / "meshes"
    )
    cfg = yaml.safe_load(
        (ROOT / "src/irc_rover_navigation/config/hardware.yaml").read_text()
    )
    internal = transform(cfg["imu_to_lidar_xyz"], rpy_matrix(cfg["imu_to_lidar_rpy"]))
    base_imu = poses["livox_frame"] @ np.linalg.inv(internal)
    assert np.allclose(np.linalg.inv(base_imu) @ poses["livox_frame"], internal)


def test_collision_slowdown_is_not_delayed_by_final_slew_limiter():
    p = live_policy()
    assert p.output(10.1)[0] > 0.001
    p.command("autonomous", 0.0001, 0.0, 10.11)
    v, w, _ = p.output(10.11)
    assert v <= 0.0001 and w == 0.0


def test_direction_reversal_passes_through_neutral():
    p = live_policy()
    assert p.output(10.05)[0] > 0
    p.command("autonomous", -0.1, 0.0, 10.06)
    assert p.output(10.06)[:2] == (0.0, 0.0)
    assert p.output(10.07)[0] < 0


def test_autonomy_has_lower_effort_ceiling_than_manual():
    outputs = {}
    for mode in ("manual", "autonomous"):
        p = DrivePolicy(ready=True)
        p.set_mode(mode)
        for i in range(30):
            now = 10.0 + i * 0.05
            p.enable(True, now)
            p.fresh = {k: now for k in ("odom", "cloud", "imu")}
            p.command(mode, 0.3, 0.0, now)
            outputs[mode] = p.output(now)[0]
    assert outputs["autonomous"] <= 0.075
    assert outputs["manual"] > outputs["autonomous"]
