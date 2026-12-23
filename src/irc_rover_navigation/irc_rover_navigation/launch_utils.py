"""Resolve installed resources and derive deployment geometry from the selected URDF."""

import re
from pathlib import Path
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from .geometry import model_geometry, rpy_matrix, transform


def deployment(hardware_file):
    share = Path(get_package_share_directory("irc_rover_navigation"))
    desc = (
        Path(get_package_share_directory("irc_rover_final_description"))
        / "rover_final_assembly_urdf"
    )
    xml = (desc / "rover_final_assembly_final.urdf").read_text()
    xml = re.sub(r'file://[^"]+/meshes/', "file://" + str(desc / "meshes") + "/", xml)
    hardware = yaml.safe_load(Path(hardware_file).read_text())
    poses, lo, hi, footprint, boxes = model_geometry(
        xml, desc / "meshes", hardware["footprint_padding"], True
    )
    t_il = transform(
        hardware["imu_to_lidar_xyz"], rpy_matrix(hardware["imu_to_lidar_rpy"])
    )
    t_bi = poses["livox_frame"] @ np.linalg.inv(t_il)
    imu_cfg = yaml.safe_load((share / "config/mid360.yaml").read_text())["/**"][
        "ros__parameters"
    ]["mapping"]
    if not imu_cfg.get("gravity_align", False):
        raise ValueError("Navigation requires gravity-aligned FAST-LIO initialization")
    if not np.allclose(t_il[:3, 3], imu_cfg["extrinsic_T"]) or not np.allclose(
        t_il[:3, :3], np.array(imu_cfg["extrinsic_R"]).reshape(3, 3)
    ):
        raise ValueError("hardware.yaml internal extrinsics disagree with mid360.yaml")
    height = -float(lo[2])
    if not 0.1 < height < 2.0:
        raise ValueError("Implausible base height from selected URDF")
    return share, xml, hardware, t_bi, height, footprint, boxes
