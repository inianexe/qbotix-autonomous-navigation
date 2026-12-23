"""GNSS goals require an explicit surveyed map reference and fresh good fixes."""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
from .geographic import GeographicReference


class GnssWaypointNavigator(Node):
    def __init__(self):
        super().__init__("gnss_waypoint_navigator")

        def param(name, value):
            return self.declare_parameter(name, value).value

        if not param("geographic_reference_confirmed", False):
            raise RuntimeError(
                "Set a surveyed geographic reference and geographic_reference_confirmed=true first"
            )
        self.reference = GeographicReference(
            param("origin_latitude", 0.0),
            param("origin_longitude", 0.0),
            param("origin_map_x", 0.0),
            param("origin_map_y", 0.0),
            param("enu_to_map_yaw", 0.0),
        )
        self.max_age = param("max_fix_age", 1.0)
        self.max_variance = param("max_fix_variance", 0.25)
        self.max_distance = param("max_goal_distance", 100.0)
        self.yaw = param("goal_yaw", 0.0)
        self.fix = None
        self.active = None
        self.sequence = 0
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.create_subscription(
            NavSatFix,
            param("gnss_topic", "/fix"),
            self.receive_fix,
            qos_profile_sensor_data,
        )
        self.create_subscription(String, "/gnss_waypoint_goal", self.receive_goal, 10)

    def receive_fix(self, msg):
        self.fix = msg

    def receive_goal(self, msg):
        try:
            lat, lon = map(float, msg.data.strip().split(","))
            x, y = self.reference.to_map(lat, lon)
            if self.fix is None or self.fix.status.status < 0:
                raise ValueError("No valid GNSS fix")
            stamp = self.fix.header.stamp.sec + self.fix.header.stamp.nanosec * 1e-9
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            if not 0.0 <= age <= self.max_age:
                raise ValueError("Stale GNSS fix")
            cov = self.fix.position_covariance
            if (
                self.fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN
                or any(
                    not math.isfinite(v) or v < 0 or v > self.max_variance
                    for v in (cov[0], cov[4])
                )
            ):
                raise ValueError("GNSS covariance is unknown or too large")
            cx, cy = self.reference.to_map(self.fix.latitude, self.fix.longitude)
            if math.hypot(x - cx, y - cy) > self.max_distance:
                raise ValueError("Goal exceeds configured distance limit")
            if not self.client.server_is_ready():
                raise ValueError("Nav2 is not ready")
        except (ValueError, TypeError) as error:
            self.get_logger().error(str(error))
            return
        self.sequence += 1
        sequence = self.sequence
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        # Explicit heading constraint; identity quaternion never meant free heading.
        goal.pose.pose.orientation.z = math.sin(self.yaw / 2)
        goal.pose.pose.orientation.w = math.cos(self.yaw / 2)

        def send(_=None):
            if sequence != self.sequence:
                return
            future = self.client.send_goal_async(goal)
            future.add_done_callback(lambda f: self.accepted(f, sequence))

        if self.active is not None:
            self.active.cancel_goal_async().add_done_callback(send)
            self.active = None
        else:
            send()

    def accepted(self, future, sequence):
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().error(f"Goal send failed: {error}")
            return
        if not handle.accepted:
            return
        if sequence != self.sequence:
            handle.cancel_goal_async()
            return
        self.active = handle

        def done(result):
            if sequence == self.sequence:
                self.active = None
                self.get_logger().info(
                    f"Navigation result status: {result.result().status}"
                )

        handle.get_result_async().add_done_callback(done)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GnssWaypointNavigator()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
