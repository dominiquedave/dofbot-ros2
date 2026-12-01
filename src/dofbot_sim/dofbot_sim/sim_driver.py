"""Simulated stand-in for the Pi's arm_driver: same topics, same safety rules, Gazebo instead of I2C.

  sub /joint_commands  sensor_msgs/JointState  names from {joint1..joint5, gripper}, radians
  sub /estop           std_msgs/Bool           true latches a stop-and-hold, false clears it
  srv /arm_enable      std_srvs/Trigger        re-arm after start-up or a silence > rearm_after_s
  pub /joint_states    sensor_msgs/JointState  simulated readback, radians (URDF convention)

So every laptop tool (goto.py, jog.py, tip.py, grasp.py, the colour follower) runs unchanged against
the sim. The SafetyFilter is the real one from dofbot_hw, so a command the sim accepts is a command
the real arm would accept too.

Servo model: like the Yahboom board, each accepted "go to angle over N ms" is a linear ramp from the
joint's current setpoint, and a new command replaces the old ramp mid-flight. The ramp is streamed at
100 Hz to ros2_control's position controller. (A trajectory controller was tried first: each command
restarted a curve ending at zero velocity, so a 10 Hz stream never caught up.)

Gripper: the servo-6 angle is ramped the same way, mapped to a finger gap (gripper.py) and sent to two
force-limited sliding fingers; the readback comes back from where the fingers really are. So a finger
blocked by the cube stops while the target runs on, as on the real arm, and the real GripGuard (same
code and parameters as the Pi) catches the stall and holds just past contact.
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

from dofbot_hw.safety import GripGuard, SafetyConfig, SafetyFilter
from dofbot_hw.servo_bus import JOINT_NAMES, NAME_TO_ID, SERVO_IDS, deg_to_rad, rad_to_deg

from .gripper import FINGER_JOINTS, deg_from_gap, gap_from_deg

ESTOP_HOLD_MS = 200
GRIPPER = 6


class SimDriver(Node):
    def __init__(self):
        super().__init__("arm_driver")   # same node name as the real driver: tools and logs read the same
        d = SafetyConfig()
        lower = self.declare_parameter("lower_deg", [d.limits[i][0] for i in SERVO_IDS]).value
        upper = self.declare_parameter("upper_deg", [d.limits[i][1] for i in SERVO_IDS]).value
        cfg = SafetyConfig(
            limits={sid: (lower[i], upper[i]) for i, sid in enumerate(SERVO_IDS)},
            max_step_deg=self.declare_parameter("max_step_deg", d.max_step_deg).value,
            max_speed_deg_s=self.declare_parameter("max_speed_deg_s", d.max_speed_deg_s).value,
            min_move_ms=self.declare_parameter("min_move_ms", d.min_move_ms).value,
            max_rate_hz=self.declare_parameter("max_rate_hz", d.max_rate_hz).value,
            watchdog_s=self.declare_parameter("watchdog_s", d.watchdog_s).value,
            rearm_after_s=self.declare_parameter("rearm_after_s", d.rearm_after_s).value,
        )
        self.safety = SafetyFilter(cfg)
        self.grip = GripGuard(stall_deg=self.declare_parameter("grip_stall_deg", 4.0).value,
                              hold_margin_deg=self.declare_parameter("grip_hold_margin_deg", 2.0).value)
        self.measured = {}
        self.fingers = {}
        self.last_target = {}
        self.ramps = {}         # servo_id -> (start_deg, target_deg, t0, duration_s)
        self.setpoint = {}      # servo_id -> deg, what the "servo" is currently aiming at

        self.cmd_pub = self.create_publisher(Float64MultiArray, "/arm_controller/commands", 10)
        self.grip_pub = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        self.state_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.create_subscription(JointState, "/sim/joint_states", self.on_sim_state, 10)
        self.create_subscription(JointState, "/joint_commands", self.on_command, qos_profile_sensor_data)
        self.create_subscription(Bool, "/estop", self.on_estop, 10)
        self.create_service(Trigger, "/arm_enable", self.on_arm_enable)
        self.create_timer(0.1, self.publish_state)
        self.create_timer(0.01, self.step_servos)
        self.create_timer(0.05, self.check_watchdog)
        self.create_timer(0.2, self.check_grip)   # the real driver reads the gripper at ~5 Hz
        self.get_logger().info(f"SIM arm_driver up: watchdog {cfg.watchdog_s*1000:.0f} ms, "
                               f"max step {cfg.max_step_deg} deg, {cfg.max_speed_deg_s} deg/s; "
                               "disarmed until /arm_enable")

    # ---- simulated hardware ------------------------------------------------
    def on_sim_state(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in NAME_TO_ID:
                self.measured[NAME_TO_ID[name]] = rad_to_deg(pos)
            elif name in FINGER_JOINTS:
                self.fingers[name] = pos
        if len(self.fingers) == len(FINGER_JOINTS):
            self.measured[GRIPPER] = deg_from_gap(sum(self.fingers.values()))

    def send(self, moves):
        now = time.monotonic()
        for sid, (deg, ms) in moves.items():
            start = self.setpoint.get(sid, self.measured.get(sid, deg))
            self.ramps[sid] = (start, deg, now, ms / 1000.0)

    def step_servos(self):
        if not all(sid in self.measured for sid in SERVO_IDS):
            return   # Gazebo not up yet
        now = time.monotonic()
        for sid in SERVO_IDS:
            if sid not in self.setpoint:
                self.setpoint[sid] = self.measured[sid]   # start by holding wherever Gazebo has the joint
            if sid in self.ramps:
                start, target, t0, dur = self.ramps[sid]
                f = min(1.0, (now - t0) / dur)
                self.setpoint[sid] = start + f * (target - start)
                if f >= 1.0:
                    del self.ramps[sid]
        self.cmd_pub.publish(Float64MultiArray(data=[deg_to_rad(self.setpoint[s]) for s in SERVO_IDS if s != GRIPPER]))
        half = gap_from_deg(self.setpoint[GRIPPER]) / 2
        self.grip_pub.publish(Float64MultiArray(data=[half, half]))

    def check_grip(self):
        if GRIPPER not in self.measured:
            return
        hold = self.grip.on_read(self.measured[GRIPPER], time.monotonic())
        if hold is not None:
            self.send({GRIPPER: (hold, 200)})
            self.last_target[GRIPPER] = hold
            self.get_logger().warn(f"gripper stalled at {self.measured[GRIPPER]:.1f} deg: holding at {hold:.1f} "
                                   "and capping closing commands until it opens")

    # ---- ROS side (mirrors arm_driver) --------------------------------------
    def on_command(self, msg: JointState):
        if len(msg.name) != len(msg.position) or not msg.name:
            return self.reject("name/position length mismatch or empty")
        unknown = [n for n in msg.name if n not in NAME_TO_ID]
        if unknown:
            return self.reject(f"unknown joints {unknown}")
        targets = {NAME_TO_ID[n]: rad_to_deg(p) for n, p in zip(msg.name, msg.position)}
        if GRIPPER in targets:
            targets[GRIPPER] = self.grip.filter_command(targets[GRIPPER], time.monotonic())
        moves, reason = self.safety.check(targets, time.monotonic(), self.measured, self.last_target)
        if moves is None:
            return self.reject(reason)
        self.last_target.update({sid: deg for sid, (deg, _) in moves.items()})
        self.send(moves)

    def reject(self, reason):
        self.get_logger().warn(f"command rejected: {reason}", throttle_duration_sec=1.0)

    def on_estop(self, msg: Bool):
        if msg.data and not self.safety.estopped:
            self.safety.estopped = True
            self.send({sid: (deg, ESTOP_HOLD_MS) for sid, deg in self.measured.items()})
            self.last_target.update(self.measured)
            self.get_logger().error("E-STOP latched: holding current position, commands ignored")
        elif not msg.data and self.safety.estopped:
            self.safety.estopped = False
            self.get_logger().warn("E-stop cleared: commands accepted again")

    def on_arm_enable(self, request, response):
        response.success, response.message = self.safety.rearm(time.monotonic())
        (self.get_logger().info if response.success else self.get_logger().warn)(f"/arm_enable: {response.message}")
        return response

    def check_watchdog(self):
        now = time.monotonic()
        if self.safety.disarm_expired(now):
            self.get_logger().warn(f"no commands for {self.safety.cfg.rearm_after_s} s: "
                                   "DISARMED, commands ignored until /arm_enable")
        if self.safety.watchdog_expired(now):
            self.get_logger().info("watchdog: command stream stopped, holding")

    def publish_state(self):
        known = sorted(self.measured.items())
        if len(known) < len(SERVO_IDS):
            return   # Gazebo not up yet: publish nothing rather than a partial arm
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [JOINT_NAMES[sid] for sid, _ in known]
        msg.position = [deg_to_rad(deg) for _, deg in known]
        self.state_pub.publish(msg)


def main():
    rclpy.init()
    node = SimDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
