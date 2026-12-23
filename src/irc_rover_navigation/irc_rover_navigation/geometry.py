"""ROS-independent rigid-body and URDF geometry used by launch and tests."""

import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def quaternion_matrix(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or norm < 1e-9:
        raise ValueError("Invalid quaternion")
    x, y, z, w = q / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def matrix_quaternion(r):
    # Eigenvector solution remains stable at pi (the URDF mount has yaw pi).
    k = (
        np.array(
            [
                [
                    r[0, 0] - r[1, 1] - r[2, 2],
                    r[0, 1] + r[1, 0],
                    r[0, 2] + r[2, 0],
                    r[2, 1] - r[1, 2],
                ],
                [
                    r[0, 1] + r[1, 0],
                    r[1, 1] - r[0, 0] - r[2, 2],
                    r[1, 2] + r[2, 1],
                    r[0, 2] - r[2, 0],
                ],
                [
                    r[0, 2] + r[2, 0],
                    r[1, 2] + r[2, 1],
                    r[2, 2] - r[0, 0] - r[1, 1],
                    r[1, 0] - r[0, 1],
                ],
                [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)],
            ]
        )
        / 3
    )
    _, vectors = np.linalg.eigh(k)
    q = vectors[:, -1]
    return q if q[3] >= 0 else -q


def transform(xyz=(0, 0, 0), rotation=None):
    t = np.eye(4)
    t[:3, 3] = xyz
    if rotation is not None:
        t[:3, :3] = rotation
    return t


def origin(element):
    if element is None:
        return np.eye(4)
    return transform(
        [float(x) for x in element.get("xyz", "0 0 0").split()],
        rpy_matrix([float(x) for x in element.get("rpy", "0 0 0").split()]),
    )


def urdf_frames(xml):
    tree = ET.fromstring(xml)
    children = {j.find("child").get("link") for j in tree.findall("joint")}
    roots = {l.get("name") for l in tree.findall("link")} - children
    if roots != {"base_link"}:
        raise ValueError("Expected one URDF root: base_link")
    poses = {"base_link": np.eye(4)}
    todo = list(tree.findall("joint"))
    while todo:
        ready = [j for j in todo if j.find("parent").get("link") in poses]
        if not ready:
            raise ValueError("URDF has a cycle or disconnected links")
        for joint in ready:
            poses[joint.find("child").get("link")] = poses[
                joint.find("parent").get("link")
            ] @ origin(joint.find("origin"))
            todo.remove(joint)
    return tree, poses


def stl_bounds(path):
    data = Path(path).read_bytes()
    count = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * count and count:
        records = np.frombuffer(
            data,
            dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
            offset=84,
        )
        points = records["v"].reshape(-1, 3)
    else:
        points = np.array(
            [
                [float(x) for x in line.split()[1:4]]
                for line in data.decode().splitlines()
                if line.strip().startswith("vertex ")
            ]
        )
    if not points.size or not np.isfinite(points).all():
        raise ValueError(f"Invalid mesh: {path}")
    return points.min(axis=0), points.max(axis=0)


def model_geometry(xml, meshes_dir, padding=0.08, include_boxes=False):
    """Conservative zero-state collision AABB; not a swept arm envelope."""
    tree, poses = urdf_frames(xml)
    bounds = []
    for link in tree.findall("link"):
        for collision in link.findall("collision"):
            t = poses[link.get("name")] @ origin(collision.find("origin"))
            geom = collision.find("geometry")
            if geom.find("box") is not None:
                extent = (
                    np.array([float(x) for x in geom.find("box").get("size").split()])
                    / 2
                )
                extent = np.abs(t[:3, :3]) @ extent
                lo, hi = t[:3, 3] - extent, t[:3, 3] + extent
            elif geom.find("cylinder") is not None:
                cyl = geom.find("cylinder")
                axis = t[:3, 2]
                extent = float(cyl.get("radius")) * np.sqrt(
                    np.maximum(0, 1 - axis**2)
                ) + float(cyl.get("length")) / 2 * np.abs(axis)
                lo, hi = t[:3, 3] - extent, t[:3, 3] + extent
            elif geom.find("mesh") is not None:
                mesh = geom.find("mesh")
                a, b = stl_bounds(Path(meshes_dir) / Path(mesh.get("filename")).name)
                scale = np.array([float(x) for x in mesh.get("scale", "1 1 1").split()])
                corners = (
                    np.array(
                        [
                            [x, y, z]
                            for x in (a[0], b[0])
                            for y in (a[1], b[1])
                            for z in (a[2], b[2])
                        ]
                    )
                    * scale
                )
                corners = corners @ t[:3, :3].T + t[:3, 3]
                lo, hi = corners.min(axis=0), corners.max(axis=0)
            else:
                raise ValueError(
                    f"Unsupported collision geometry in {link.get('name')}"
                )
            bounds.append((lo, hi))
    lo = np.min([b[0] for b in bounds], axis=0)
    hi = np.max([b[1] for b in bounds], axis=0)
    if np.max(hi - lo) > 10 or np.min(hi - lo) <= 0:
        raise ValueError("Implausible URDF dimensions; check mesh units")
    footprint = [
        [lo[0] - padding, lo[1] - padding],
        [hi[0] + padding, lo[1] - padding],
        [hi[0] + padding, hi[1] + padding],
        [lo[0] - padding, hi[1] + padding],
    ]
    result = (poses, lo, hi, [[float(x) for x in p] for p in footprint])
    return result + (bounds,) if include_boxes else result


def base_odometry(t_world_imu, v_imu, w_imu, t_base_imu):
    t_imu_base = np.linalg.inv(t_base_imu)
    r = t_base_imu[:3, :3]
    # v_B = R_BI (v_I + omega_I cross r_IB), not merely a rotation.
    v = r @ (np.asarray(v_imu) + np.cross(w_imu, t_imu_base[:3, 3]))
    return t_world_imu @ t_imu_base, v, r @ np.asarray(w_imu)
