"""Keep a colour target centred by turning the base (pan) and wrist (tilt). Curriculum unit 6:
the ROS1 dofbot_arm_tracker, rebuilt on /joint_commands so the Pi's safety filter owns the servos.

  sub /color/detection   vision_msgs/Detection2D   from dofbot_perception color_detector
  sub /joint_states      sensor_msgs/JointState    readback from dofbot_hw
  pub /joint_commands    sensor_msgs/JointState    pan + tilt target, rate_hz, radians

It streams the current target even while the object is out of view: a running follower is
intended control, so the Pi's watchdog stays quiet. It never calls /arm_enable. If the driver is
disarmed (start-up, or a Wi-Fi silence > 2 s), a person re-arms it: `tools/jog.py arm`.
Pause with `ros2 param set /color_follower enabled false`.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from vision_msgs.msg import Detection2D

from .follow import FollowConfig, Follower


def deg(rad):
    return math.degrees(rad) + 90.0      # URDF rad -> servo deg (dofbot_hw convention)


def rad(deg_):
    return math.radians(deg_ - 90.0)


class ColorFollower(Node):
    def __init__(self):
        super().__init__("color_follower")
        d = FollowConfig()
        g = lambda name, default: self.declare_parameter(name, default).value
        self.pan_joint, self.tilt_joint = g("pan_joint", "joint1"), g("tilt_joint", "joint4")
        self.stale_s = g("stale_s", 0.5)
        g("enabled", True)
        self.cfg = FollowConfig(
            width=g("width", d.width), height=g("height", d.height), deg_per_px=g("deg_per_px", d.deg_per_px),
            gain=g("gain", d.gain), deadzone_px=g("deadzone_px", d.deadzone_px),
            max_step_deg=g("max_step_deg", d.max_step_deg), smoothing_alpha=g("smoothing_alpha", d.smoothing_alpha),
            pan_sign=g("pan_sign", d.pan_sign), tilt_sign=g("tilt_sign", d.tilt_sign),
            pan_limits=tuple(g("pan_limits", list(d.pan_limits))),
            tilt_limits=tuple(g("tilt_limits", list(d.tilt_limits))),
            resync_deg=g("resync_deg", d.resync_deg))
        self.follower = Follower(self.cfg)
        self.measured = {}
        self.last_det = None       # (time, x, y)
        self.pub = self.create_publisher(JointState, "/joint_commands", 10)
        self.create_subscription(Detection2D, "/color/detection", self.on_detection, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states",
                                 lambda m: self.measured.update(zip(m.name, m.position)), 10)
        self.create_timer(1.0 / g("rate_hz", 5.0), self.tick)
        self.get_logger().info(f"color_follower up: pan {self.pan_joint} (sign {self.cfg.pan_sign:+.0f}), "
                               f"tilt {self.tilt_joint} (sign {self.cfg.tilt_sign:+.0f}). "
                               "Needs an armed driver: tools/jog.py arm")

    def on_detection(self, msg):
        self.last_det = (time.monotonic(), msg.bbox.center.position.x, msg.bbox.center.position.y)

    def tick(self):
        if not self.get_parameter("enabled").value:
            self.follower.lost()
            self.follower.target = None     # resume from wherever the arm is
            return
        if self.pan_joint not in self.measured or self.tilt_joint not in self.measured:
            return
        measured = (deg(self.measured[self.pan_joint]), deg(self.measured[self.tilt_joint]))
        if self.last_det and time.monotonic() - self.last_det[0] < self.stale_s:
            target = self.follower.update(self.last_det[1], self.last_det[2], measured)
        else:
            self.follower.lost()
            target = self.follower.target
            if target is None or max(abs(target[0] - measured[0]), abs(target[1] - measured[1])) > self.cfg.resync_deg:
                target = self.follower.target = measured     # hold where the arm really is
        self.pub.publish(JointState(name=[self.pan_joint, self.tilt_joint], position=[rad(target[0]), rad(target[1])]))


def main():
    rclpy.init()
    node = ColorFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
