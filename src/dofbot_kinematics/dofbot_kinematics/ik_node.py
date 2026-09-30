"""Laptop-side IK as a ROS node (plan Phase 4). Solves only; it never moves the arm.

  sub /ik_goal       geometry_msgs/PointStamped  tool-point target in base_link (metres)
  sub /joint_states  sensor_msgs/JointState      current pose, used as the seed for ranking
  pub /ik_solution   sensor_msgs/JointState      best solution, joint1..joint5 radians

A topic pair, not a service: no standard .srv carries pose -> joints (MoveIt's GetPositionIK
lives in moveit_msgs, which the image doesn't have) and we don't want custom msgs. The answer
goes to /ik_solution, never /joint_commands, so a person or an app decides whether to send it.

Parameters: pitch (rad; NaN = search, starting at prefer_pitch), prefer_pitch, roll, tool_offset.
"""
import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .kinematics import JOINT_NAMES, ik, ik_any_pitch


class IkNode(Node):
    def __init__(self):
        super().__init__("ik_node")
        self.p = {k: self.declare_parameter(k, v).value for k, v in {
            "pitch": float("nan"), "prefer_pitch": -math.pi / 2, "roll": 0.0, "tool_offset": 0.0}.items()}
        self.seed = None
        self.pub = self.create_publisher(JointState, "/ik_solution", 10)
        self.create_subscription(JointState, "/joint_states", self.on_state, 10)
        self.create_subscription(PointStamped, "/ik_goal", self.on_goal, 10)

    def on_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            self.seed = [pos[n] for n in JOINT_NAMES]

    def on_goal(self, msg):
        if msg.header.frame_id not in ("", "base_link"):
            self.get_logger().warn(f"goal in {msg.header.frame_id!r}: transform it to base_link first")
            return
        pt, p = msg.point, self.p
        if math.isnan(p["pitch"]):
            pitch, sols = ik_any_pitch(pt.x, pt.y, pt.z, p["roll"], prefer=p["prefer_pitch"],
                                       seed=self.seed, tool_offset=p["tool_offset"])
        else:
            pitch = p["pitch"]
            sols = ik(pt.x, pt.y, pt.z, pitch, p["roll"], seed=self.seed, tool_offset=p["tool_offset"])
        if not sols:
            self.get_logger().warn(f"unreachable: ({pt.x:.3f}, {pt.y:.3f}, {pt.z:.3f}) pitch {p['pitch']}")
            return
        out = JointState(name=list(JOINT_NAMES), position=[float(v) for v in sols[0]])
        out.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(out)
        self.get_logger().info(f"({pt.x:.3f}, {pt.y:.3f}, {pt.z:.3f}) pitch {math.degrees(pitch):.0f} deg -> "
                               f"{[round(math.degrees(v), 1) for v in sols[0]]} deg, {len(sols)} solution(s)")


def main():
    rclpy.init()
    node = IkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
