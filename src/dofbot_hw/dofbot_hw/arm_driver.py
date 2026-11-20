"""Pi-side DOFBOT hardware node (plan Phase 2).

  sub /joint_commands  sensor_msgs/JointState  names from {joint1..joint5, gripper}, radians
  sub /estop           std_msgs/Bool           true latches a stop-and-hold, false clears it
  srv /arm_enable      std_srvs/Trigger        re-arm after start-up or a silence > rearm_after_s
  pub /joint_states    sensor_msgs/JointState  servo readback, radians (URDF convention)

One hardware thread owns the I2C bus: it sends the newest accepted command, and
otherwise reads one servo per pass (30 ms each), so every joint refreshes at ~5 Hz.
dry_run (the default) reads the real arm but logs writes instead of sending them.
"""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .safety import GripGuard, SafetyConfig, SafetyFilter
from .servo_bus import JOINT_NAMES, NAME_TO_ID, SERVO_IDS, ServoBus, deg_to_rad, rad_to_deg

ESTOP_HOLD_MS = 200
# A servo whose reads fail this many times in a row is "lost": commands are refused and it is left out
# of /joint_states until it answers again. 2026-11-17 servos 3-6 dropped off the bus (intermittent
# cable) and the driver kept publishing their last good angles for minutes, so IK planned from fiction.
LOST_AFTER_READS = 3
GRIPPER = 6


class ArmDriver(Node):
    def __init__(self):
        super().__init__("arm_driver")
        d = SafetyConfig()
        self.dry_run = self.declare_parameter("dry_run", True).value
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
        publish_hz = self.declare_parameter("publish_hz", 10.0).value
        # Joint calibration: true joint angle = servo reading + offset (servo order 1..6). Applied at this
        # boundary only, so /joint_states and /joint_commands are in true angles and limits stay in servo deg.
        offs = self.declare_parameter("joint_offset_deg", [0.0] * 6).value
        self.offset = {sid: float(offs[i]) for i, sid in enumerate(SERVO_IDS)}
        self.safety = SafetyFilter(cfg)
        self.grip = GripGuard(stall_deg=self.declare_parameter("grip_stall_deg", 4.0).value,
                              hold_margin_deg=self.declare_parameter("grip_hold_margin_deg", 2.0).value)

        self.bus = ServoBus()
        self.lock = threading.Lock()
        self.measured = {}      # servo_id -> deg, latest good readback
        self.last_target = {}   # servo_id -> deg, last accepted
        self.pending = None     # moves waiting for the hardware thread
        self.read_errors = 0
        self.fails = {sid: 0 for sid in SERVO_IDS}   # consecutive failed reads per servo
        self.lost = set()

        self.state_pub = self.create_publisher(JointState, "/joint_states", 10)
        # Best effort, depth 1: a command that missed its moment is dropped, never replayed.
        # With the default (reliable, depth 10) a Wi-Fi outage queued commands and delivered
        # them in a burst on reconnect, so the arm acted on targets from seconds earlier.
        self.create_subscription(JointState, "/joint_commands", self.on_command, qos_profile_sensor_data)
        self.create_subscription(Bool, "/estop", self.on_estop, 10)
        self.create_service(Trigger, "/arm_enable", self.on_arm_enable)
        self.create_timer(1.0 / publish_hz, self.publish_state)
        self.create_timer(0.05, self.check_watchdog)

        self.running = True
        self.hw = threading.Thread(target=self.hardware_loop, daemon=True)
        self.hw.start()
        mode = "DRY RUN (servo writes are logged, not sent)" if self.dry_run else "LIVE (servos will move)"
        self.get_logger().info(f"arm_driver up: {mode}; watchdog {cfg.watchdog_s*1000:.0f} ms, "
                               f"re-arm after {cfg.rearm_after_s} s silence, "
                               f"max step {cfg.max_step_deg} deg, {cfg.max_speed_deg_s} deg/s; "
                               f"disarmed until /arm_enable")

    # ---- ROS side --------------------------------------------------------
    def on_command(self, msg: JointState):
        if len(msg.name) != len(msg.position) or not msg.name:
            return self.reject("name/position length mismatch or empty")
        unknown = [n for n in msg.name if n not in NAME_TO_ID]
        if unknown:
            return self.reject(f"unknown joints {unknown}")
        targets = {NAME_TO_ID[n]: rad_to_deg(p) - self.offset[NAME_TO_ID[n]] for n, p in zip(msg.name, msg.position)}
        with self.lock:
            if self.lost:
                return self.reject(f"servos {sorted(self.lost)} not responding (bus/cable?): refusing to move")
            if GRIPPER in targets:
                targets[GRIPPER] = self.grip.filter_command(targets[GRIPPER], time.monotonic())
            moves, reason = self.safety.check(targets, time.monotonic(), self.measured, self.last_target)
            if moves is None:
                return self.reject(reason)
            self.pending = {**(self.pending or {}), **moves}
            self.last_target.update({sid: deg for sid, (deg, _) in moves.items()})

    def reject(self, reason):
        self.get_logger().warn(f"command rejected: {reason}", throttle_duration_sec=1.0)

    def on_estop(self, msg: Bool):
        with self.lock:
            if msg.data and not self.safety.estopped:
                self.safety.estopped = True
                self.pending = {sid: (deg, ESTOP_HOLD_MS) for sid, deg in self.measured.items()}
                self.last_target.update(self.measured)   # forget pre-stop targets
                self.get_logger().error("E-STOP latched: holding current position, commands ignored")
            elif not msg.data and self.safety.estopped:
                self.safety.estopped = False
                self.get_logger().warn("E-stop cleared: commands accepted again")

    def on_arm_enable(self, request, response):
        with self.lock:
            response.success, response.message = self.safety.rearm(time.monotonic())
        log = self.get_logger().info if response.success else self.get_logger().warn
        log(f"/arm_enable: {response.message}")
        return response

    def check_watchdog(self):
        with self.lock:
            now = time.monotonic()
            expired = self.safety.watchdog_expired(now)
            disarmed = self.safety.disarm_expired(now)
        if disarmed:
            self.get_logger().warn(f"no commands for {self.safety.cfg.rearm_after_s} s: "
                                   "DISARMED, commands ignored until /arm_enable")
        if expired:
            # Plan section 6.1: stop sending new targets. Each accepted move is bounded by
            # max_step_deg, so the arm finishes at most one small step and holds there.
            self.get_logger().info("watchdog: command stream stopped, holding")

    def publish_state(self):
        with self.lock:
            known = sorted((sid, deg) for sid, deg in self.measured.items() if sid not in self.lost)
        if not known:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [JOINT_NAMES[sid] for sid, _ in known]
        msg.position = [deg_to_rad(deg + self.offset[sid]) for sid, deg in known]
        self.state_pub.publish(msg)

    # ---- hardware thread (sole owner of I2C) -----------------------------
    def hardware_loop(self):
        i = 0
        while self.running:
            with self.lock:
                moves, self.pending = self.pending, None
            if moves and len(moves) >= 2 and not self.dry_run:
                with self.lock:
                    # Servos not in this command keep their last accepted target, but only if it is within one
                    # safety step of where the servo really is; otherwise hold it where it is (measured). A stale
                    # target must never be re-sent past the safety filter (e.g. one from before an e-stop).
                    full = {}
                    for sid in SERVO_IDS:
                        if sid in moves:
                            full[sid] = moves[sid][0]
                            continue
                        lt, me = self.last_target.get(sid), self.measured.get(sid)
                        ok = lt is not None and me is not None and abs(lt - me) <= self.safety.cfg.max_step_deg
                        full[sid] = lt if ok else me
                if None not in full.values():
                    try:
                        self.bus.write6(full, max(ms for _, ms in moves.values()))
                    except OSError as e:
                        self.get_logger().error(f"I2C write6 failed: {e}")
                    continue
            if moves:
                for sid, (deg, ms) in sorted(moves.items()):
                    if self.dry_run:
                        self.get_logger().info(f"[dry run] servo {sid} -> {deg:.1f} deg over {ms} ms")
                    else:
                        try:
                            self.bus.write(sid, deg, ms)
                        except OSError as e:
                            self.get_logger().error(f"I2C write servo {sid} failed: {e}")
                continue
            sid = SERVO_IDS[i % len(SERVO_IDS)]
            i += 1
            try:
                deg = self.bus.read(sid)
            except OSError as e:
                deg = None
                self.read_errors += 1
                self.get_logger().warn(f"I2C read servo {sid} failed: {e}", throttle_duration_sec=2.0)
            with self.lock:
                self.fails[sid] = 0 if deg is not None else self.fails[sid] + 1
                newly_lost = deg is None and self.fails[sid] == LOST_AFTER_READS
                back = deg is not None and sid in self.lost
                if newly_lost:
                    self.lost.add(sid)
                    self.pending = None
                if back:
                    self.lost.discard(sid)
            if newly_lost:
                self.get_logger().error(f"servo {sid} stopped answering ({LOST_AFTER_READS} failed reads): "
                                        "dropped from /joint_states, all commands refused until it is back")
            if back:
                self.get_logger().warn(f"servo {sid} answering again")
            if deg is not None:
                with self.lock:
                    self.measured[sid] = deg
                    hold = self.grip.on_read(deg, time.monotonic()) if sid == GRIPPER else None
                    if hold is not None:
                        self.pending = {**(self.pending or {}), GRIPPER: (hold, 200)}
                        self.last_target[GRIPPER] = hold
                if hold is not None:
                    self.get_logger().warn(f"gripper stalled at {deg:.1f} deg: holding at {hold:.1f} "
                                           "and capping closing commands until it opens")

    def destroy_node(self):
        self.running = False
        self.hw.join(timeout=1.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = ArmDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
