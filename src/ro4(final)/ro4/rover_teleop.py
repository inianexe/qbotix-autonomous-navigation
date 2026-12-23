#!/usr/bin/env python3
"""
Interactive Keyboard Teleoperation & Kinematics Driver for RO4 Mars Rover.
Controls:
  Drive (Skid Steering):
    [W] / [X] : Increase / Decrease Forward/Reverse Speed
    [A] / [D] : Turn Left / Turn Right (Differential steering)
    [S] / [Space] : Stop Driving
  Suspension Articulation:
    [1] / [2] : Articulate Left Rocker Joint (+ / -)
    [3] / [4] : Articulate Right Rocker Joint (+ / -)
    [5] / [6] : Articulate Left Bogie Joint (+ / -)
    [7] / [8] : Articulate Right Bogie Joint (+ / -)
  Robotic Arm Articulation:
    [J] / [L] : Arm Base Turntable Yaw (+ / -)
    [I] / [K] : Arm Shoulder Pitch (+ / -)
    [U] / [O] : Arm Elbow Pitch (+ / -)
    [N] / [M] : Arm Wrist Pitch (+ / -)
    [G] / [H] : Gripper (+ / -)
  General:
    [R]       : Reset All Suspension & Arm Joints to Neutral
    [Q]       : Quit Teleoperation
"""

import sys
import select
import termios
import tty
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
import tf2_ros

BANNER = """
====================================================================
           IRC MARS ROVER - KEYBOARD TELEOPERATION
====================================================================
  DRIVE (Skid-Steering):
    [W] : Accelerate Forward      [X] : Reverse
    [A] : Steer Left              [D] : Steer Right
    [S] or [Space] : Emergency Stop

  INVERSE ROCKER-BOGIE SUSPENSION:
    [1] / [2] : Left Rocker (+/-)    [3] / [4] : Right Rocker (+/-)
    [5] / [6] : Left Bogie (+/-)     [7] / [8] : Right Bogie (+/-)

  ROBOTIC ARM (Mounted at Front):
    [J] / [L] : Turntable Yaw        [I] / [K] : Shoulder Pitch
    [U] / [O] : Elbow Pitch          [N] / [M] : Wrist Pitch
    [G] / [H] : Gripper Open/Close

  SYSTEM:
    [R] : Reset all joints to neutral
    [Q] : Quit
====================================================================
"""

class RoverTeleopNode(Node):
    def __init__(self):
        super().__init__('rover_teleop')
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Rover kinematic dimensions (in meters)
        self.wheel_radius = 0.155  # 31 cm diameter wheels
        self.track_width = 0.88    # 88 cm wheelbase track width

        # Velocities
        self.linear_v = 0.0
        self.angular_w = 0.0

        # Odometry / Rover World Pose
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # Continuous wheel positions (radians)
        self.wheel_positions = {
            'wheel_left_front_joint': 0.0,
            'wheel_right_front_joint': 0.0,
            'wheel_left_middle_joint': 0.0,
            'wheel_right_middle_joint': 0.0,
            'wheel_left_rear_joint': 0.0,
            'wheel_right_rear_joint': 0.0,
        }

        # Suspension & Arm joints
        self.articulated_joints = {
            'suspension_rocker_left_joint': 0.0,
            'suspension_rocker_right_joint': 0.0,
            'suspension_bogie_left_joint': 0.0,
            'suspension_bogie_right_joint': 0.0,
            'arm_base_joint': 0.0,
            'arm_shoulder_joint': 0.0,
            'arm_elbow_joint': 0.0,
            'arm_wrist_joint': 0.0,
            'arm_gripper_joint': 0.0,
        }

        self.last_time = time.time()
        # 50 Hz control loop
        self.timer = self.create_timer(0.02, self.update_and_publish)

    def update_and_publish(self):
        now = time.time()
        dt = now - self.last_time
        self.last_time = now

        # 1. Update Rover Pose in World (Odometry integration)
        self.yaw += self.angular_w * dt
        # Rover forward direction is -X in base_link frame
        self.x -= self.linear_v * math.cos(self.yaw) * dt
        self.y -= self.linear_v * math.sin(self.yaw) * dt

        # 2. Differential / Skid-steering wheel angular velocities
        v_left = self.linear_v - (self.angular_w * self.track_width / 2.0)
        v_right = self.linear_v + (self.angular_w * self.track_width / 2.0)

        # Wheels rotate about +Y axis: negative angular velocity rolls forward towards -X
        w_left = -v_left / self.wheel_radius
        w_right = -v_right / self.wheel_radius

        # Spin continuous wheel joints
        self.wheel_positions['wheel_left_front_joint'] += w_left * dt
        self.wheel_positions['wheel_left_middle_joint'] += w_left * dt
        self.wheel_positions['wheel_left_rear_joint'] += w_left * dt

        self.wheel_positions['wheel_right_front_joint'] += w_right * dt
        self.wheel_positions['wheel_right_middle_joint'] += w_right * dt
        self.wheel_positions['wheel_right_rear_joint'] += w_right * dt

        # 3. Publish JointState message
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.wheel_positions.keys()) + list(self.articulated_joints.keys())
        js.position = list(self.wheel_positions.values()) + list(self.articulated_joints.values())
        self.joint_pub.publish(js)

        # 4. Broadcast TF: odom -> base_link
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        # Euler to Quaternion (yaw around Z)
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.02)
    key = sys.stdin.read(1) if rlist else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main(args=None):
    rclpy.init(args=args)
    node = RoverTeleopNode()
    settings = termios.tcgetattr(sys.stdin)

    print(BANNER)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            key = get_key(settings)
            if not key:
                continue

            k = key.lower()
            # Quit
            if k == 'q':
                print("\nExiting Teleoperation...")
                break

            # Drive controls
            elif k == 'w':
                node.linear_v = min(node.linear_v + 0.15, 1.5)
            elif k == 'x':
                node.linear_v = max(node.linear_v - 0.15, -1.5)
            elif k == 'a':
                node.angular_w = min(node.angular_w + 0.25, 2.0)
            elif k == 'd':
                node.angular_w = max(node.angular_w - 0.25, -2.0)
            elif k == 's' or key == ' ':
                node.linear_v = 0.0
                node.angular_w = 0.0

            # Suspension controls
            elif k == '1':
                node.articulated_joints['suspension_rocker_left_joint'] = min(node.articulated_joints['suspension_rocker_left_joint'] + 0.05, 0.52)
            elif k == '2':
                node.articulated_joints['suspension_rocker_left_joint'] = max(node.articulated_joints['suspension_rocker_left_joint'] - 0.05, -0.52)
            elif k == '3':
                node.articulated_joints['suspension_rocker_right_joint'] = min(node.articulated_joints['suspension_rocker_right_joint'] + 0.05, 0.52)
            elif k == '4':
                node.articulated_joints['suspension_rocker_right_joint'] = max(node.articulated_joints['suspension_rocker_right_joint'] - 0.05, -0.52)
            elif k == '5':
                node.articulated_joints['suspension_bogie_left_joint'] = min(node.articulated_joints['suspension_bogie_left_joint'] + 0.05, 0.52)
            elif k == '6':
                node.articulated_joints['suspension_bogie_left_joint'] = max(node.articulated_joints['suspension_bogie_left_joint'] - 0.05, -0.52)
            elif k == '7':
                node.articulated_joints['suspension_bogie_right_joint'] = min(node.articulated_joints['suspension_bogie_right_joint'] + 0.05, 0.52)
            elif k == '8':
                node.articulated_joints['suspension_bogie_right_joint'] = max(node.articulated_joints['suspension_bogie_right_joint'] - 0.05, -0.52)

            # Arm controls
            elif k == 'j':
                node.articulated_joints['arm_base_joint'] = min(node.articulated_joints['arm_base_joint'] + 0.1, 3.14)
            elif k == 'l':
                node.articulated_joints['arm_base_joint'] = max(node.articulated_joints['arm_base_joint'] - 0.1, -3.14)
            elif k == 'i':
                node.articulated_joints['arm_shoulder_joint'] = min(node.articulated_joints['arm_shoulder_joint'] + 0.08, 1.57)
            elif k == 'k':
                node.articulated_joints['arm_shoulder_joint'] = max(node.articulated_joints['arm_shoulder_joint'] - 0.08, -1.57)
            elif k == 'u':
                node.articulated_joints['arm_elbow_joint'] = min(node.articulated_joints['arm_elbow_joint'] + 0.1, 2.35)
            elif k == 'o':
                node.articulated_joints['arm_elbow_joint'] = max(node.articulated_joints['arm_elbow_joint'] - 0.1, -2.35)
            elif k == 'n':
                node.articulated_joints['arm_wrist_joint'] = min(node.articulated_joints['arm_wrist_joint'] + 0.1, 3.14)
            elif k == 'm':
                node.articulated_joints['arm_wrist_joint'] = max(node.articulated_joints['arm_wrist_joint'] - 0.1, -3.14)
            elif k == 'g':
                node.articulated_joints['arm_gripper_joint'] = min(node.articulated_joints['arm_gripper_joint'] + 0.1, 1.0)
            elif k == 'h':
                node.articulated_joints['arm_gripper_joint'] = max(node.articulated_joints['arm_gripper_joint'] - 0.1, 0.0)

            # Reset
            elif k == 'r':
                for jn in node.articulated_joints:
                    node.articulated_joints[jn] = 0.0
                node.linear_v = 0.0
                node.angular_w = 0.0
                print("\n[RESET] All joints & velocities reset to neutral.")

            status = f"\r[Speed: {node.linear_v:+.2f} m/s | Turn: {node.angular_w:+.2f} rad/s | Pose: X={node.x:.2f}, Y={node.y:.2f}, Yaw={math.degrees(node.yaw):.1f}°]  "
            sys.stdout.write(status)
            sys.stdout.flush()

    except Exception as e:
        print(e)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

