"""IK preview in RViz: drag a target, a see-through "ghost" arm shows how the IK would reach it.

  interactive marker  "target"                drag the sphere / arrows (RViz Interact tool, key i)
  sub /clicked_point  geometry_msgs/PointStamped  RViz Publish Point tool (key p): jump the target there
  sub /joint_states   sensor_msgs/JointState      real (or slider) arm: the first seed
  pub /ghost/joint_states  sensor_msgs/JointState  the solution, drawn by a ghost/ robot_state_publisher
  pub /ghost/status   visualization_msgs/MarkerArray  green halo + label if reachable, red if not

Never publishes /joint_commands: it can't move the real arm.
Roll is tried as given and half a turn round (a two-finger grasp is the same either way), else
everything behind the base reads unreachable: reaching back flips the wrist past joint5's limit.
Each solve is seeded with the previous ghost solution, so dragging stays on one branch (elbow up
stays elbow up) instead of flipping to whichever solution happens to be closest to home.
Parameters: pitch (deg; NaN = search from prefer_pitch), prefer_pitch (deg, -90 = straight down),
roll (deg), tool_offset (m).
"""
import math

import rclpy
from geometry_msgs.msg import Point, PointStamped, Pose
from interactive_markers import InteractiveMarkerServer
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import (InteractiveMarker, InteractiveMarkerControl,
                                    InteractiveMarkerFeedback, Marker, MarkerArray)

from .kinematics import JOINT_NAMES, ik, ik_any_pitch

GREEN = (0.2, 0.9, 0.3)
RED = (1.0, 0.25, 0.2)


def _control(name, mode, axis=None, marker=None):
    c = InteractiveMarkerControl(name=name, interaction_mode=mode, always_visible=True)
    if axis:                          # orientation whose x axis is `axis` (quaternion w, x, y, z)
        c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z = map(float, axis)
    if marker:
        c.markers.append(marker)
    return c


class GhostArm(Node):
    def __init__(self):
        super().__init__("ghost_arm")
        self.p = {k: self.declare_parameter(k, v).value for k, v in {
            "pitch": float("nan"), "prefer_pitch": -90.0, "roll": 0.0, "tool_offset": 0.0}.items()}
        self.seed = None              # previous ghost solution, else the real arm
        self.real = None
        self.target = (0.0, 0.20, 0.10)   # in front of the arm (+y), 10 cm up
        self.joint_pub = self.create_publisher(JointState, "/ghost/joint_states", 10)
        self.status_pub = self.create_publisher(MarkerArray, "/ghost/status", 10)
        self.create_subscription(JointState, "/joint_states", self.on_real, 10)
        self.create_subscription(PointStamped, "/clicked_point", self.on_click, 10)
        self.server = InteractiveMarkerServer(self, "ghost_target")
        self.server.insert(self.make_target(), feedback_callback=self.on_drag)
        self.server.applyChanges()
        self.create_timer(0.2, self.solve)   # also republish so late-starting RViz sees the ghost
        self.get_logger().info("ghost arm up: drag the target with the Interact tool (i), "
                               "or click with Publish Point (p)")

    def make_target(self):
        m = InteractiveMarker(name="target", description="IK target", scale=0.08)
        m.header.frame_id = "base_link"
        m.pose.position = Point(x=self.target[0], y=self.target[1], z=self.target[2])
        m.pose.orientation.w = 1.0
        ball = Marker(type=Marker.SPHERE)
        ball.scale.x = ball.scale.y = ball.scale.z = 0.02
        ball.color.r = ball.color.g = ball.color.b = 0.9
        ball.color.a = 1.0
        m.controls.append(_control("drag", InteractiveMarkerControl.MOVE_3D, marker=ball))
        r = math.sqrt(0.5)
        for name, q in (("x", (1, 0, 0, 0)), ("y", (r, 0, 0, r)), ("z", (r, 0, r, 0))):
            m.controls.append(_control("move_" + name, InteractiveMarkerControl.MOVE_AXIS, axis=q))
        return m

    def on_real(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            self.real = [pos[n] for n in JOINT_NAMES]

    def on_drag(self, fb):
        if fb.event_type == InteractiveMarkerFeedback.POSE_UPDATE:
            self.target = (fb.pose.position.x, fb.pose.position.y, fb.pose.position.z)
            self.solve()

    def on_click(self, msg):
        if msg.header.frame_id not in ("", "base_link"):
            return self.get_logger().warn(f"clicked in {msg.header.frame_id!r}; set RViz Fixed Frame to base_link")
        self.target = (msg.point.x, msg.point.y, msg.point.z)
        pose = Pose(position=Point(x=msg.point.x, y=msg.point.y, z=msg.point.z))
        pose.orientation.w = 1.0
        self.server.setPose("target", pose)
        self.server.applyChanges()
        self.solve()

    def solve(self):
        x, y, z = self.target
        p = self.p = {k: self.get_parameter(k).value for k in self.p}
        seed = self.seed or self.real
        pitch, sols = None, []
        for roll in (math.radians(p["roll"]), math.radians(p["roll"]) + math.pi):
            if math.isnan(p["pitch"]):
                pitch, sols = ik_any_pitch(x, y, z, roll, prefer=math.radians(p["prefer_pitch"]),
                                           seed=seed, tool_offset=p["tool_offset"])
            else:
                pitch = math.radians(p["pitch"])
                sols = ik(x, y, z, pitch, roll, seed=seed, tool_offset=p["tool_offset"])
            if sols:
                break
        if sols:
            self.seed = [float(v) for v in sols[0]]
            label = f"pitch {math.degrees(pitch):.0f} deg | {len(sols)} solution{'s' * (len(sols) > 1)}"
        else:
            label = "unreachable"
        if self.seed:                 # unreachable: the ghost stays at its last good pose
            js = JointState(name=list(JOINT_NAMES), position=self.seed)
            js.header.stamp = self.get_clock().now().to_msg()
            self.joint_pub.publish(js)
        self.publish_status(bool(sols), label)

    def publish_status(self, ok, label):
        x, y, z = self.target
        r, g, b = GREEN if ok else RED
        halo = Marker(ns="ghost", id=0, type=Marker.SPHERE, action=Marker.ADD)
        halo.header.frame_id = "base_link"
        halo.pose.position = Point(x=x, y=y, z=z)
        halo.pose.orientation.w = 1.0
        halo.scale.x = halo.scale.y = halo.scale.z = 0.035
        halo.color.r, halo.color.g, halo.color.b, halo.color.a = r, g, b, 0.45
        text = Marker(ns="ghost", id=1, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text=label)
        text.header.frame_id = "base_link"
        text.pose.position = Point(x=x, y=y, z=z + 0.04)
        text.pose.orientation.w = 1.0
        text.scale.z = 0.015
        text.color.r, text.color.g, text.color.b, text.color.a = r, g, b, 1.0
        self.status_pub.publish(MarkerArray(markers=[halo, text]))


def main():
    rclpy.init()
    node = GhostArm()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
