"""RViz rover rehearsal against a frozen real occupancy map; no hardware topics."""

import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan, JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from .simulation import GridWorld, move_checked
from .geometry import urdf_frames


class RoverSim(Node):
    def __init__(self):
        super().__init__("rover_sim")
        if self.get_namespace() != "/sim":
            raise RuntimeError("Simulation must run in /sim namespace")
        if self.get_parameter("use_sim_time").value:
            raise RuntimeError("This wall-clock simulator does not publish /clock")
        self.footprint = np.array(
            self.declare_parameter(
                "footprint", [-0.75, -0.7, 0.95, -0.7, 0.95, 0.7, -0.75, 0.7]
            ).value
        ).reshape(-1, 2)
        self.height = self.declare_parameter("base_height", 0.638).value
        self.pose = tuple(self.declare_parameter("initial_pose", [0.0, 0.0, 0.0]).value)
        self.xml = self.declare_parameter("model_xml", "").value
        tree, frames = urdf_frames(self.xml)
        self.joints = {}
        self.wheels = {}
        for j in tree.findall("joint"):
            if j.get("type") == "fixed":
                continue
            name = j.get("name")
            self.joints[name] = 0.0
            child = j.find("child").get("link")
            if j.get("type") == "continuous" and child.startswith("wheel_"):
                cyl = tree.find(f"link[@name='{child}']/collision/geometry/cylinder")
                axis = np.array([float(v) for v in j.find("axis").get("xyz").split()])
                direction = float((frames[child][:3, :3] @ axis)[1])
                self.wheels[name] = (
                    float(frames[child][1, 3]),
                    float(cyl.get("radius")),
                    1.0 if direction > 0 else -1.0,
                )
        self.world = None
        self.command = (0.0, 0.0)
        self.command_time = -math.inf
        self.last_tick = time.monotonic()
        self.reason = None
        self.max_linear = self.declare_parameter("max_linear", 0.15).value
        self.max_angular = self.declare_parameter("max_angular", 0.30).value
        self.odom = self.create_publisher(Odometry, "odom", 10)
        self.scan = self.create_publisher(LaserScan, "scan", 10)
        self.states = self.create_publisher(JointState, "joint_states", 10)
        self.status = self.create_publisher(String, "status", 1)
        self.tf = TransformBroadcaster(self)
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        cloud_file = self.declare_parameter("environment_file", "").value
        self.environment = self.create_publisher(PointCloud2, "environment", map_qos)
        self.floor_observed = None
        if cloud_file:
            with np.load(Path(cloud_file).expanduser(), allow_pickle=False) as snapshot:
                points = np.asarray(snapshot["points"], dtype=np.float32).copy()
                floor = float(snapshot["ground_z"])
                self.floor_observed = (
                    bool(snapshot["ground_observed"])
                    if "ground_observed" in snapshot
                    else True
                )
            if (
                points.ndim != 2
                or points.shape[1] != 3
                or not np.isfinite(points).all()
                or not math.isfinite(floor)
            ):
                raise ValueError("Invalid captured environment")
            points[:, 2] -= floor
            header = Header()
            header.frame_id = "sim/map"
            header.stamp = self.get_clock().now().to_msg()
            self.environment.publish(point_cloud2.create_cloud_xyz32(header, points))
        self.create_subscription(OccupancyGrid, "map", self.receive_map, map_qos)
        self.create_subscription(Twist, "cmd_vel", self.receive_command, 1)
        self.create_subscription(
            PoseWithCovarianceStamped, "initialpose", self.receive_pose, 1
        )
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.02, self.tick, clock=steady)
        self.create_timer(0.1, self.publish_scan, clock=steady)

    def receive_map(self, msg):
        if msg.header.frame_id != "sim/map":
            return
        p, q = msg.info.origin.position, msg.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.world = GridWorld(
            np.array(msg.data).reshape(msg.info.height, msg.info.width),
            msg.info.resolution,
            (p.x, p.y, yaw),
        )
        self.get_logger().info(
            "Captured map loaded. Unknown space is impassable; use 2D Pose Estimate to choose a clear spawn."
        )

    def receive_command(self, msg):
        values = (
            msg.linear.x,
            msg.angular.z,
            msg.linear.y,
            msg.linear.z,
            msg.angular.x,
            msg.angular.y,
        )
        if not all(math.isfinite(v) for v in values) or any(
            v != 0.0 for v in values[2:]
        ):
            self.command = (0.0, 0.0)
            return
        v, w = values[:2]
        factor = max(1.0, abs(v) / self.max_linear, abs(w) / self.max_angular)
        self.command = (v / factor, w / factor)
        self.command_time = time.monotonic()

    def receive_pose(self, msg):
        if self.world is None or msg.header.frame_id != "sim/map":
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = (
            p.x,
            p.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
        )
        if not all(math.isfinite(v) for v in pose) or not self.world.footprint_free(
            pose, self.footprint
        ):
            self.get_logger().warning(
                "Spawn rejected: the entire padded rover must fit in known free space."
            )
            return
        self.pose = pose
        self.command = (0.0, 0.0)
        self.command_time = -math.inf
        self.get_logger().info(
            "Virtual rover repositioned; cancel any previous Nav2 goal before choosing a new goal."
        )

    def tick(self):
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self.last_tick))
        self.last_tick = now
        v, w = self.command if now - self.command_time < 0.3 else (0.0, 0.0)
        reason = "ready"
        if self.world is None:
            v = w = 0.0
            reason = "waiting for saved map"
        elif not self.world.footprint_free(self.pose, self.footprint):
            v = w = 0.0
            reason = "invalid spawn: select a clear 2D Pose Estimate"
        else:
            self.pose, clear = move_checked(
                self.world, self.pose, self.footprint, v, w, dt
            )
            if not clear:
                v = w = 0.0
                reason = "footprint collision / unknown map boundary"
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = self.pose
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "sim/odom"
        odom.child_frame_id = "sim/base_link"
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = self.height
        odom.pose.pose.orientation.z = math.sin(yaw / 2)
        odom.pose.pose.orientation.w = math.cos(yaw / 2)
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        # This is ideal simulated feedback, explicitly not a noisy LIO estimate.
        self.odom.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = self.height
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)
        joints = JointState()
        joints.header.stamp = stamp
        for name in self.joints:
            rate = 0.0
            if name in self.wheels:
                lateral, radius, sign = self.wheels[name]
                rate = sign * (v - w * lateral) / radius
                self.joints[name] += rate * dt
            joints.name.append(name)
            joints.position.append(self.joints[name])
            joints.velocity.append(rate)
        self.states.publish(joints)
        if reason != self.reason:
            self.get_logger().info(reason)
            self.reason = reason
        self.status.publish(
            String(
                data=json.dumps(
                    {
                        "state": reason,
                        "pose": list(self.pose),
                        "velocity": [v, w],
                        "model": "kinematic / ideal odometry",
                        "captured_floor_observed": self.floor_observed,
                    }
                )
            )
        )

    def publish_scan(self):
        if self.world is None:
            return
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "sim/scan_frame"
        msg.angle_min = -math.pi
        msg.angle_increment = 2 * math.pi / 360
        msg.angle_max = msg.angle_min + 359 * msg.angle_increment
        msg.range_min = 0.05
        msg.range_max = 15.0
        msg.scan_time = 0.1
        x, y, yaw = self.pose
        msg.ranges = [
            max(
                msg.range_min,
                self.world.ray(
                    x, y, yaw + msg.angle_min + i * msg.angle_increment, msg.range_max
                ),
            )
            for i in range(360)
        ]
        self.scan.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RoverSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
