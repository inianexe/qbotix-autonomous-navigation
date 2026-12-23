#!/usr/bin/env python3
"""
IMU Unit Relay Node
===================
Converts Livox MID-360 IMU messages from acceleration in 'g' to m/s².

The Livox MID-360 driver publishes linear_acceleration in units of g (9.80665 m/s²).
FAST-LIO expects linear_acceleration in SI units (m/s²).

This node:
  - Subscribes to /livox/imu  (sensor_msgs/Imu, acceleration in g)
  - Publishes to  /livox/imu_si (sensor_msgs/Imu, acceleration in m/s²)
  - Angular velocity is preserved as-is (already in rad/s)
  - All header fields, orientation, and covariances are preserved

Note: Verify that the Livox driver on this deployment truly outputs g before
      enabling this relay. Confirm by checking raw values: at rest, |a| ≈ 1g ≈ 9.8.
      If raw values are already ~9.8 at rest, the driver already outputs m/s²
      and this relay should NOT be used.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


G_TO_MS2 = 9.80665


class ImuUnitRelay(Node):
    def __init__(self):
        super().__init__("livox_imu_relay")

        self.sub = self.create_subscription(
            Imu, "imu_in", self._imu_callback, qos_profile_sensor_data
        )
        self.pub = self.create_publisher(Imu, "imu_out", 10)

        self.get_logger().info(
            "IMU unit relay started: imu_in → imu_out (linear_acceleration ×9.80665)"
        )

    def _imu_callback(self, msg: Imu):
        out = Imu()
        out.header = msg.header

        # Orientation preserved as-is
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance

        # Angular velocity preserved as-is (already rad/s)
        out.angular_velocity = msg.angular_velocity
        out.angular_velocity_covariance = msg.angular_velocity_covariance

        # Linear acceleration: g → m/s²
        out.linear_acceleration.x = msg.linear_acceleration.x * G_TO_MS2
        out.linear_acceleration.y = msg.linear_acceleration.y * G_TO_MS2
        out.linear_acceleration.z = msg.linear_acceleration.z * G_TO_MS2
        out.linear_acceleration_covariance = [
            v * G_TO_MS2**2 for v in msg.linear_acceleration_covariance
        ]
        if msg.linear_acceleration_covariance[0] < 0:
            out.linear_acceleration_covariance[0] = -1.0

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuUnitRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
