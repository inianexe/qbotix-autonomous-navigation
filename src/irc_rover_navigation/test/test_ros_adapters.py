"""Message-level tests without DDS, hardware access or real command publication."""

from types import SimpleNamespace
import time
import numpy as np
import pytest

pytest.importorskip("rclpy")
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from irc_rover_navigation.odom_adapter import OdomAdapter
from irc_rover_navigation.command_gate import CommandGate
from irc_rover_navigation.imu_unit_relay import ImuUnitRelay
from irc_rover_navigation.control import DrivePolicy
from irc_rover_navigation.geometry import transform


class Sink:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)

    def sendTransform(self, msg):
        self.messages.append(msg)


def test_odometry_origin_velocity_covariance_and_timestamp():
    msg = Odometry()
    msg.header.frame_id = "camera_init"
    msg.child_frame_id = "body"
    msg.header.stamp.sec = 10
    msg.pose.pose.orientation.w = 1.0
    msg.pose.pose.position.x = 0.4
    msg.twist.twist.linear.y = 0.12
    msg.twist.twist.angular.z = 0.3
    msg.pose.covariance = list(np.eye(6).flatten())
    msg.twist.covariance = list(np.eye(6).flatten())
    node = SimpleNamespace(
        mount=transform([0.4, 0.0, 0.0]),
        height=0.63,
        last_stamp=-1,
        pub=Sink(),
        tf=Sink(),
    )
    OdomAdapter.callback(node, msg)
    out = node.pub.messages[0]
    assert out.child_frame_id == "base_link"
    assert abs(out.pose.pose.position.x) < 1e-10
    assert abs(out.twist.twist.linear.y) < 1e-10
    assert out.header.stamp.sec == 10
    assert node.tf.messages[0].header.stamp.sec == 10
    assert np.linalg.eigvalsh(np.array(out.twist.covariance).reshape(6, 6)).min() > 0
    OdomAdapter.callback(node, msg)
    assert len(node.pub.messages) == 1


def test_imu_relay_covariance_and_invalid_sentinel():
    node = SimpleNamespace(pub=Sink())
    msg = Imu()
    msg.linear_acceleration.z = 1.0
    msg.linear_acceleration_covariance = [
        0.01,
        0.0,
        0.0,
        0.0,
        0.01,
        0.0,
        0.0,
        0.0,
        0.01,
    ]
    ImuUnitRelay._imu_callback(node, msg)
    out = node.pub.messages[-1]
    assert out.linear_acceleration.z == pytest.approx(9.80665)
    assert out.linear_acceleration_covariance[0] == pytest.approx(0.01 * 9.80665**2)
    msg.linear_acceleration_covariance[0] = -1.0
    ImuUnitRelay._imu_callback(node, msg)
    assert node.pub.messages[-1].linear_acceleration_covariance[0] == -1.0


def test_disarm_is_latched_despite_continued_operator_heartbeat():
    node = SimpleNamespace(
        policy=DrivePolicy(ready=True), pub=Sink(), stop_latched=False, last_lease=0.0
    )
    result = CommandGate.disarm(node, None, Trigger.Response())
    assert result.success and node.stop_latched
    CommandGate.enable(node, Bool(data=True))
    assert node.policy.mode == "disarmed"
    assert not CommandGate.reset_stop(node, None, Trigger.Response()).success
    node.last_lease = time.monotonic() - 1.0
    assert CommandGate.reset_stop(node, None, Trigger.Response()).success
    assert not node.stop_latched and node.policy.mode == "disarmed"


def test_competing_publisher_causes_latched_zero():
    node = SimpleNamespace(
        policy=DrivePolicy(ready=True),
        pub=Sink(),
        status=Sink(),
        stop_latched=False,
        count_publishers=lambda topic: 2,
        last_reason=None,
        get_logger=lambda: SimpleNamespace(info=lambda text: None),
    )
    CommandGate.tick(node)
    assert node.stop_latched
    assert node.pub.messages[-1].linear.x == 0.0
    assert node.pub.messages[-1].angular.z == 0.0


def test_unsupported_motion_axes_invalidate_command():
    node = SimpleNamespace(policy=DrivePolicy(ready=True))
    node.policy.command("manual", 0.1, 0.0, time.monotonic())
    msg = Twist()
    msg.linear.y = 0.1
    CommandGate.command(node, msg, "manual")
    assert "manual" not in node.policy.commands


def test_perception_history_uses_world_coordinates_not_old_local_frame():
    from collections import deque
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from geometry_msgs.msg import TransformStamped
    from irc_rover_navigation.perception_cloud import PerceptionCloud

    def lookup(target, source, stamp):
        tf = TransformStamped()
        tf.transform.rotation.w = 1.0
        if target == "terrain_local":
            tf.transform.translation.x = -float(stamp.nanoseconds) * 1e-9
        return tf

    node = SimpleNamespace(
        buffer=SimpleNamespace(lookup_transform=lookup),
        boxes=[],
        low=0.08,
        high=1.8,
        max_range=15.0,
        history_seconds=1.5,
        history=deque(maxlen=15),
        last_stamp=-1,
        pubs={key: Sink() for key in ("sensor", "obstacles", "local")},
    )
    for stamp, x in [(1, 2.0), (2, 3.0)]:
        header = Header()
        header.frame_id = "camera_init"
        header.stamp.sec = stamp
        cloud = point_cloud2.create_cloud_xyz32(header, [(x, 0.0, 0.2)])
        PerceptionCloud.process(node, cloud)
    latest = node.pubs["local"].messages[-1]
    points = point_cloud2.read_points_numpy(latest, field_names=("x", "y", "z"))
    assert np.allclose(sorted(points[:, 0]), [0.0, 1.0])
    assert latest.header.stamp.sec == 2


def test_cloud_queue_waits_for_tf_without_blocking_callbacks():
    from collections import deque
    from irc_rover_navigation.perception_cloud import PerceptionCloud

    queue = deque([(time.monotonic(), object())], maxlen=3)
    node = SimpleNamespace(pending=queue, process=lambda msg: False)
    PerceptionCloud.drain(node)
    assert len(queue) == 1
    node.process = lambda msg: True
    PerceptionCloud.drain(node)
    assert not queue
