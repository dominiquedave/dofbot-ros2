"""Publish the reachable workspace for RViz (computed once, latched).

  pub /workspace/slice  visualization_msgs/MarkerArray, transient local: the vertical plane straight in
                        front of/behind the arm (joint1 at 90 servo deg), plus the colour legend
  pub /workspace/cloud  visualization_msgs/MarkerArray, transient local: that plane swept through joint1

Two topics, not two namespaces of one: the markers are published once (latched), and RViz drops a
namespace's markers while it is unticked and doesn't get them back on re-tick. A display re-ticked
re-subscribes, and transient local hands it the stored message again.

Colour = how close to straight down the gripper can point there (see workspace.py).
Parameters: res (m, default 0.01), yaw_step_deg (default 10).
"""
import math
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .workspace import best_pitch_map, colour, sweep


def _points_marker(ns, pts, size, alpha):
    m = Marker(ns=ns, id=0, type=Marker.CUBE_LIST, action=Marker.ADD)
    m.header.frame_id = "base_link"
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = size
    for x, y, z, d in pts:
        m.points.append(Point(x=float(x), y=float(y), z=float(z)))
        r, g, b = colour(d)
        m.colors.append(ColorRGBA(r=r, g=g, b=b, a=alpha))
    return m


def _text(i, text, z, rgb):
    m = Marker(ns="legend", id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text=text)
    m.header.frame_id = "base_link"
    m.pose.position = Point(x=0.0, y=-0.42, z=z)
    m.pose.orientation.w = 1.0
    m.scale.z = 0.018
    m.color.r, m.color.g, m.color.b = rgb
    m.color.a = 1.0
    return m


class WorkspaceCloud(Node):
    def __init__(self):
        super().__init__("workspace_cloud")
        res = self.declare_parameter("res", 0.01).value
        yaw_step = self.declare_parameter("yaw_step_deg", 10.0).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.slice_pub = self.create_publisher(MarkerArray, "/workspace/slice", latched)
        self.cloud_pub = self.create_publisher(MarkerArray, "/workspace/cloud", latched)
        t = time.perf_counter()
        s_vals, z_vals, off, _ = best_pitch_map(res=res)
        slice_pts = [(0.0, s, z, off[i, j]) for i, s in enumerate(s_vals) for j, z in enumerate(z_vals)
                     if not math.isnan(off[i, j])]
        cloud = sweep(s_vals, z_vals, off, yaw_step_deg=yaw_step)
        down = sum(1 for p in slice_pts if p[3] <= 5)
        legend = [_text(0, "gripper can point:", 0.50, (0.9, 0.9, 0.9)),
                  _text(1, "straight down", 0.475, colour(0)),
                  _text(2, "tilted 45 deg", 0.45, colour(45)),
                  _text(3, "only level", 0.425, colour(90)),
                  _text(4, "only upward", 0.40, colour(120))]
        self.slice_pub.publish(MarkerArray(markers=[_points_marker("side slice", slice_pts, res * 0.9, 0.9)] + legend))
        self.cloud_pub.publish(MarkerArray(markers=[_points_marker("3d cloud", cloud, res * 0.6, 0.35)]))
        self.get_logger().info(f"workspace: {len(slice_pts)} reachable cells in the side slice "
                               f"({down} allow straight down), {len(cloud)} cloud points, "
                               f"{time.perf_counter() - t:.1f} s")


def main():
    rclpy.init()
    node = WorkspaceCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
