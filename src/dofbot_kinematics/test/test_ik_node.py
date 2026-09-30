"""ik_node callbacks, called directly (no spinning, no other nodes)."""
import math

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PointStamped  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

from dofbot_kinematics import fk  # noqa: E402
from dofbot_kinematics.ik_node import IkNode  # noqa: E402


@pytest.fixture
def node():
    rclpy.init()
    n = IkNode()
    n.sent = []
    n.pub.publish = n.sent.append
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _goal(x, y, z, frame="base_link"):
    g = PointStamped()
    g.header.frame_id = frame
    g.point.x, g.point.y, g.point.z = x, y, z
    return g


def test_goal_publishes_solution_that_reaches_it(node):
    node.on_state(JointState(name=["joint%d" % i for i in range(1, 6)] + ["gripper"], position=[0.0] * 6))
    node.on_goal(_goal(0.05, 0.2, 0.02))
    (msg,) = node.sent
    assert msg.name == ["joint1", "joint2", "joint3", "joint4", "joint5"]
    assert fk(msg.position)[:3, 3] == pytest.approx([0.05, 0.2, 0.02], abs=1e-6)


def test_unreachable_and_wrong_frame_publish_nothing(node):
    node.on_goal(_goal(0.0, 0.6, 0.0))
    node.on_goal(_goal(0.05, 0.2, 0.02, frame="camera_link"))
    assert node.sent == []
    assert math.isnan(node.p["pitch"])
