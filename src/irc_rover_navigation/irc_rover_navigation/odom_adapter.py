"""Convert IMU-origin FAST-LIO feedback to the URDF chassis origin."""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from .geometry import quaternion_matrix, matrix_quaternion, transform, base_odometry


class OdomAdapter(Node):
    def __init__(self):
        super().__init__("odom_adapter")
        self.mount = np.array(
            self.declare_parameter("base_to_imu", list(np.eye(4).flatten())).value
        ).reshape(4, 4)
        self.height = self.declare_parameter("base_height", 0.63).value
        self.last_stamp = -1
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(
            Odometry, "/Odometry", self.callback, qos_profile_sensor_data
        )

    def callback(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (
            msg.header.frame_id != "camera_init"
            or msg.child_frame_id != "body"
            or stamp <= self.last_stamp
        ):
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        lin, ang = msg.twist.twist.linear, msg.twist.twist.angular
        try:
            t, v, w = base_odometry(
                transform([p.x, p.y, p.z], quaternion_matrix([q.x, q.y, q.z, q.w])),
                [lin.x, lin.y, lin.z],
                [ang.x, ang.y, ang.z],
                self.mount,
            )
            if (
                not np.isfinite(t).all()
                or not np.isfinite(v).all()
                or not np.isfinite(w).all()
            ):
                return
        except ValueError:
            return
        self.last_stamp = stamp
        out = Odometry()
        out.header = msg.header
        out.child_frame_id = "base_link"
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = (
            map(float, t[:3, 3])
        )
        quat = matrix_quaternion(t[:3, :3])
        (
            out.pose.pose.orientation.x,
            out.pose.pose.orientation.y,
            out.pose.pose.orientation.z,
            out.pose.pose.orientation.w,
        ) = map(float, quat)
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = (
            map(float, v)
        )
        (
            out.twist.twist.angular.x,
            out.twist.twist.angular.y,
            out.twist.twist.angular.z,
        ) = map(float, w)

        # Pose covariance is expressed in world axes; include orientation-to-offset coupling.
        def skew(a):
            return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])

        j = np.eye(6)
        j[:3, 3:] = -skew(t[:3, 3] - np.array([p.x, p.y, p.z]))
        out.pose.covariance = list(
            (j @ np.array(msg.pose.covariance).reshape(6, 6) @ j.T).flatten()
        )
        j = np.zeros((6, 6))
        j[:3, :3] = self.mount[:3, :3]
        j[3:, 3:] = self.mount[:3, :3]
        j[:3, 3:] = -self.mount[:3, :3] @ skew(np.linalg.inv(self.mount)[:3, 3])
        out.twist.covariance = list(
            (j @ np.array(msg.twist.covariance).reshape(6, 6) @ j.T).flatten()
        )
        self.pub.publish(out)
        local = TransformStamped()
        local.header = msg.header
        local.child_frame_id = "terrain_local"
        local.transform.translation.x = float(t[0, 3])
        local.transform.translation.y = float(t[1, 3])
        local.transform.translation.z = float(t[2, 3] - self.height)
        local.transform.rotation.w = 1.0
        self.tf.sendTransform(local)


def main(args=None):
    rclpy.init(args=args)
    node = OdomAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
