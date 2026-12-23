"""Only this node may publish physical /cmd_vel; all inputs are SI velocities."""

import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from .control import DrivePolicy


class CommandGate(Node):
    def __init__(self):
        super().__init__("command_gate")

        def param(name, default):
            return self.declare_parameter(name, default).value

        ready = all(
            [
                param("geometry_confirmed", False),
                param("drive_calibrated", False),
                param("firmware_watchdog_confirmed", False),
                param("terrain_calibrated", False),
            ]
        )
        ready = ready and not self.get_parameter("use_sim_time").value
        self.policy = DrivePolicy(
            ready=ready,
            linear_scale=param("linear_mps_per_unit", 1.0),
            angular_scale=param("angular_rps_per_unit", 1.0),
            effort_limit=param("max_normalized_output", 0.15),
            auto_effort_fraction=param("autonomous_effort_fraction", 0.5),
            auto_limits=(
                param("autonomous_max_linear", 0.15),
                param("autonomous_max_angular", 0.30),
            ),
            manual_limits=(
                param("manual_max_linear", 0.30),
                param("manual_max_angular", 0.50),
            ),
        )
        self.pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.status = self.create_publisher(String, "/control/status", 1)
        self.stamps = {}
        self.stop_latched = False
        self.last_lease = -math.inf
        self.last_reason = None
        for topic, source in [
            ("/autonomy/cmd_vel", "autonomous"),
            ("/manual/checked_cmd_vel", "manual"),
        ]:
            self.create_subscription(
                Twist, topic, lambda msg, s=source: self.command(msg, s), 1
            )
        self.create_subscription(
            String, "/control/mode", lambda m: self.policy.set_mode(m.data), 1
        )
        self.create_subscription(
            Bool,
            "/control/enable",
            self.enable,
            1,
        )
        for cls, topic, key in [
            (Odometry, "/odom", "odom"),
            (PointCloud2, "/perception/cloud_sensor", "cloud"),
            (Imu, "/livox/imu", "imu"),
        ]:
            self.create_subscription(
                cls,
                topic,
                lambda msg, k=key: self.observe(msg, k),
                qos_profile_sensor_data,
            )
        self.create_service(Trigger, "/control/disarm", self.disarm)
        self.create_service(Trigger, "/control/reset_stop", self.reset_stop)
        self.create_timer(
            0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def observe(self, msg, key):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if not -0.1 <= age <= 0.4 or stamp <= self.stamps.get(key, -math.inf):
            return
        if key == "cloud" and msg.width * msg.height == 0:
            return
        if key == "imu":
            a, w = msg.linear_acceleration, msg.angular_velocity
            if (
                not all(math.isfinite(x) for x in (a.x, a.y, a.z, w.x, w.y, w.z))
                or not 0.1 < math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z) < 5.0
            ):
                return
        if key == "odom":
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            v = msg.twist.twist.linear
            w = msg.twist.twist.angular
            values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z]
            if (
                not all(math.isfinite(x) for x in values)
                or abs(sum(x * x for x in values[3:7]) - 1) > 0.01
            ):
                return
            if (
                msg.header.frame_id != "camera_init"
                or msg.child_frame_id != "base_link"
            ):
                return
        self.stamps[key] = stamp
        self.policy.fresh[key] = time.monotonic()

    def command(self, msg, source):
        if any(
            v != 0.0 for v in (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)
        ):
            self.policy.commands.pop(source, None)
            return
        self.policy.command(source, msg.linear.x, msg.angular.z, time.monotonic())

    def enable(self, msg):
        if msg.data:
            self.last_lease = time.monotonic()
        if not self.stop_latched or not msg.data:
            self.policy.enable(msg.data, time.monotonic())

    def reset_stop(self, request, response):
        if time.monotonic() - self.last_lease <= 0.5:
            response.success = False
            response.message = "Stop the operator lease first"
        else:
            self.stop_latched = False
            self.policy.set_mode("disarmed")
            response.success = True
            response.message = "Stop cleared; start a new operator lease to arm"
        return response

    def disarm(self, request, response):
        self.stop_latched = True
        self.policy.enable(False, time.monotonic())
        self.pub.publish(Twist())
        response.success = True
        response.message = "Disarmed"
        return response

    def tick(self):
        v, w, reason = self.policy.output(time.monotonic())
        if self.stop_latched:
            v = w = 0.0
            reason = "stop latched"
        # DDS graph checks detect competing controllers, not only competing input nodes.
        publishers = self.count_publishers("/cmd_vel")
        if publishers == 0:
            v = w = 0.0
            reason = "waiting for publisher discovery"
        elif publishers > 1:
            v = w = 0.0
            reason = "competing /cmd_vel publishers"
            self.stop_latched = True
            self.policy.enable(False, time.monotonic())
        out = Twist()
        out.linear.x = v
        out.angular.z = w
        self.pub.publish(out)
        if reason != self.last_reason:
            self.get_logger().info(reason)
            self.last_reason = reason
        status = String()
        status.data = json.dumps(
            {"mode": self.policy.mode, "reason": reason, "normalized_output": [v, w]}
        )
        self.status.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = CommandGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
