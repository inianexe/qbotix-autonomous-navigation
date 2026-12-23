"""Timestamped sensor-origin clouds and a moving gravity-aligned terrain ROI."""

from collections import deque
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener, TransformException
from .geometry import quaternion_matrix


def apply_tf(points, tf):
    p, q = tf.transform.translation, tf.transform.rotation
    return points @ quaternion_matrix([q.x, q.y, q.z, q.w]).T + [p.x, p.y, p.z]


class PerceptionCloud(Node):
    def __init__(self):
        super().__init__("perception_cloud")
        boxes = self.declare_parameter("self_boxes", [0.0] * 6).value
        self.boxes = np.array(boxes).reshape(-1, 2, 3)
        self.low = self.declare_parameter("obstacle_min_height", 0.08).value
        self.high = self.declare_parameter("obstacle_max_height", 1.8).value
        self.max_range = self.declare_parameter("max_range", 15.0).value
        self.history_seconds = self.declare_parameter(
            "terrain_history_seconds", 1.5
        ).value
        self.history = deque(maxlen=15)
        self.last_stamp = -1
        self.pending = deque(maxlen=3)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pubs = {
            key: self.create_publisher(PointCloud2, topic, 10)
            for key, topic in [
                ("sensor", "/perception/cloud_sensor"),
                ("obstacles", "/perception/obstacles_sensor"),
                ("local", "/perception/cloud_local"),
            ]
        }
        self.create_subscription(
            PointCloud2, "/cloud_registered", self.callback, qos_profile_sensor_data
        )

        self.create_timer(0.01, self.drain)

    def callback(self, msg):
        self.pending.append((time.monotonic(), msg))

    def drain(self):
        while self.pending:
            received, msg = self.pending[0]
            if self.process(msg) or time.monotonic() - received > 0.3:
                self.pending.popleft()
            else:
                break

    def process(self, msg):
        try:
            stamp = Time.from_msg(msg.header.stamp)
            sensor = self.buffer.lookup_transform(
                "livox_frame", msg.header.frame_id, stamp
            )
            base = self.buffer.lookup_transform("base_link", msg.header.frame_id, stamp)
            local = self.buffer.lookup_transform(
                "terrain_local", msg.header.frame_id, stamp
            )
        except TransformException as error:
            self.get_logger().warning(
                f"Cloud skipped: {error}", throttle_duration_sec=5.0
            )
            return False
        if stamp.nanoseconds <= self.last_stamp:
            return True
        self.last_stamp = stamp.nanoseconds
        points = point_cloud2.read_points_numpy(
            msg, field_names=("x", "y", "z"), skip_nans=True
        ).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        pb = apply_tf(points, base)
        ps = apply_tf(points, sensor)
        keep = np.linalg.norm(ps, axis=1) <= self.max_range
        # URDF collision volumes, not a circular exclusion around the scanner.
        for lo, hi in self.boxes:
            keep &= ~np.all((pb >= lo - 0.01) & (pb <= hi + 0.01), axis=1)
        ps = ps[keep]
        pl = apply_tf(points[keep], local)
        obs = (pl[:, 2] >= self.low) & (pl[:, 2] <= self.high)
        # Retain world coordinates, not coordinates in a previously moving local frame.
        # This bounded window fills sparse ground returns without smearing rover motion.
        self.history.append((stamp.nanoseconds, points[keep]))
        while (
            self.history
            and stamp.nanoseconds - self.history[0][0] > self.history_seconds * 1e9
        ):
            self.history.popleft()
        accumulated = apply_tf(
            np.concatenate([entry[1] for entry in self.history]), local
        )
        roi = (
            (np.abs(accumulated[:, 0]) <= 10.0)
            & (np.abs(accumulated[:, 1]) <= 10.0)
            & (np.abs(accumulated[:, 2]) <= 3.0)
        )
        accumulated = accumulated[roi]
        for key, frame, cloud in [
            ("sensor", "livox_frame", ps),
            ("obstacles", "livox_frame", ps[obs]),
            ("local", "terrain_local", accumulated),
        ]:
            header = Header()
            header.stamp = msg.header.stamp
            header.frame_id = frame
            self.pubs[key].publish(
                point_cloud2.create_cloud_xyz32(header, cloud.astype(np.float32))
            )
        return True


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
