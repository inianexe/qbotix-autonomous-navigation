"""Foreground operator lease; --stdin-lease detects a broken SSH connection."""

import argparse
import os
import select
import sys
import time
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Bool, String


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["manual", "autonomous"])
    parser.add_argument("--stdin-lease", action="store_true")
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = Node("operator_enable")
    mode = node.create_publisher(String, "/control/mode", 1)
    enable = node.create_publisher(Bool, "/control/enable", 1)
    lease_time = -float("inf")
    sent_mode = False
    pending = b""

    def heartbeat():
        nonlocal lease_time, sent_mode, pending
        healthy = True
        if parsed.stdin_lease:
            if select.select([sys.stdin], [], [], 0)[0]:
                chunk = os.read(sys.stdin.fileno(), 4096)
                if not chunk:
                    enable.publish(Bool(data=False))
                    rclpy.shutdown()
                    return
                pending = (pending + chunk)[-4096:]
                while b"\n" in pending:
                    line, pending = pending.split(b"\n", 1)
                    if line == b"enable":
                        lease_time = time.monotonic()
            healthy = time.monotonic() - lease_time < 0.3
        if healthy and not sent_mode and mode.get_subscription_count() > 0:
            mode.publish(String(data=parsed.mode))
            sent_mode = True
        enable.publish(Bool(data=healthy and sent_mode))

    timer = node.create_timer(
        0.05, heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME)
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        timer.cancel()
        enable.publish(Bool(data=False))
        mode.publish(String(data="disarmed"))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
