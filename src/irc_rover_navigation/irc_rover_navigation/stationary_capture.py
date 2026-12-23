"""Stationary table capture: estimate a flat floor; preserve actual scanner origin."""

from collections import deque
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSProfile,
    DurabilityPolicy,
    ReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from .perception_cloud import apply_tf
from .geometry import quaternion_matrix
from .simulation import estimate_floor, StationaryGrid


class StationaryCapture(Node):
    def __init__(self):
        super().__init__("stationary_capture")
        value = self.declare_parameter("ground_z", "auto").value
        table_height = self.declare_parameter("table_height", 0.0).value
        offset = self.declare_parameter("imu_origin_above_base", -0.00612).value
        if not math.isfinite(table_height) or table_height < 0:
            raise ValueError(
                "table_height must be metres above the floor, or zero for auto"
            )
        self.ground = (
            -(table_height + offset)
            if value == "auto" and table_height > 0
            else (None if value == "auto" else float(value))
        )
        if self.ground is not None and (
            not math.isfinite(self.ground) or not -3.0 < self.ground < -0.1
        ):
            raise ValueError(
                "ground_z must be the floor Z in camera_init, between -3 and -0.1 m"
            )
        self.grid = StationaryGrid()
        self.grid.reset(self.ground)
        self.map_pub = self.create_publisher(
            OccupancyGrid,
            "/projected_map",
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )
        self.cloud_file = self.declare_parameter("cloud_file", "").value
        self.create_service(Trigger, "/capture/save_cloud", self.save_cloud)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(PointCloud2, "/capture/cloud_sensor", 10)
        self.status = self.create_publisher(String, "/capture/status", 1)
        self.history = deque(maxlen=20)
        self.pending = deque(maxlen=3)
        self.started = time.monotonic()
        self.last_stamp = -1
        self.last_attempt = -math.inf
        self.create_subscription(
            PointCloud2, "/cloud_registered", self.receive, qos_profile_sensor_data
        )
        self.create_timer(0.02, self.drain)

    def receive(self, msg):
        self.pending.append((time.monotonic(), msg))

    def drain(self):
        while self.pending:
            received, msg = self.pending[0]
            if self.process(msg) or time.monotonic() - received > 0.3:
                self.pending.popleft()
            else:
                break

    def process(self, msg):
        if msg.header.frame_id != "camera_init":
            return True
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds <= self.last_stamp:
            return True
        try:
            sensor = self.buffer.lookup_transform("livox_frame", "camera_init", stamp)
        except TransformException:
            return False
        points = point_cloud2.read_points_numpy(
            msg, field_names=("x", "y", "z"), skip_nans=True
        ).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        self.last_stamp = stamp.nanoseconds
        self.history.append(points)
        if (
            self.ground is None
            and time.monotonic() - self.started > 2.0
            and time.monotonic() - self.last_attempt > 1.0
        ):
            self.last_attempt = time.monotonic()
            self.ground = estimate_floor(np.concatenate(self.history))
            if self.ground is not None:
                self.grid.reset(self.ground)
                self.get_logger().info(
                    f"Flat-floor estimate: ground_z={self.ground:.3f} m in camera_init. Inspect the map; override ground_z if a platform/step was selected."
                )
        mode = (
            "floor_detected"
            if self.ground is not None
            else "sensor_height_slice: ground and low obstacles unverified"
        )
        q = sensor.transform.rotation
        t = sensor.transform.translation
        scanner_xy = (
            -quaternion_matrix([q.x, q.y, q.z, q.w]).T @ np.array([t.x, t.y, t.z])
        )[:2]
        self.grid.update(points, scanner_xy)
        grid = OccupancyGrid()
        grid.header = msg.header
        grid.info.resolution = self.grid.resolution
        grid.info.width = grid.info.height = self.grid.size
        grid.info.origin.position.x = grid.info.origin.position.y = self.grid.origin
        grid.info.origin.position.z = self.ground if self.ground is not None else 0.0
        grid.info.origin.orientation.w = 1.0
        grid.data = self.grid.occupancy().flatten().tolist()
        self.map_pub.publish(grid)
        self.status.publish(
            String(
                data=json.dumps(
                    {
                        "ground_z": self.ground,
                        "mode": mode,
                        "state": "capturing",
                        "map_type": "stationary 2D preview; not a terrain clearance certificate",
                    }
                )
            )
        )

        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = "livox_frame"
        self.pub.publish(
            point_cloud2.create_cloud_xyz32(
                header, apply_tf(points, sensor).astype(np.float32)
            )
        )
        return True

    def save_cloud(self, request, response):
        if not self.history or not self.cloud_file:
            response.success = False
            response.message = "Wait for scans and set cloud_file in the capture launch"
            return response
        path = Path(self.cloud_file).expanduser()
        if path.suffix != ".npz" or path.exists():
            response.success = False
            response.message = "Use a new .npz cloud_file; refusing overwrite"
            return response
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("xb") as stream:
                np.savez_compressed(
                    stream,
                    points=np.concatenate(self.history).astype(np.float32),
                    ground_z=self.ground if self.ground is not None else 0.0,
                    ground_observed=self.ground is not None,
                )
            response.success = True
            response.message = str(path)
        except OSError as error:
            response.success = False
            response.message = str(error)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = StationaryCapture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
