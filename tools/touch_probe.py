"""Use the table as a ruler: touch it at several poses and log what FK says the fingertip height is.

    ./ros-laptop.sh "cd tools && python3 touch_probe.py X Y PITCH [X Y PITCH ...]"   (mm, mm, deg)
For each point: go to 40 mm above it (true FK) with the gripper closed to a point, then descend in STEP_MM
command steps. Before contact the readback trails the command by a steady sag; when the table stops the
tip that gap grows. Once it has grown by CONTACT_MM the probe stops, records the readback servos and FK
height of the deepest pre-contact reading, and backs off. Every touch is appended to shots/touch_log.jsonl.
At the moment of contact the true tip height is 0, so FK z there IS the FK error at that pose.
"""
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../src/dofbot_kinematics"))
from dofbot_kinematics.kinematics import fk, ik  # noqa: E402
from sweep import arm, RATE_HZ  # noqa: E402

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper")
GRIP_CLOSED = math.radians(175 - 90)
STEP_MM, START_MM, FLOOR_MM = 1.5, 30.0, -45.0
CONTACT_MM = 2.0          # growth of (readback - command) that counts as contact (was 4: pushing hard
                          # enough to strain several servos is the suspected trigger of the bus dropouts)
SETTLE_S = 0.45           # wait after each step: the board interpolates, joints refresh at ~5 Hz
STALE_S = 1.5            # a joint not reported for this long is not trusted (driver drops lost servos)
LOG = os.path.join(HERE, "../calibration/shots/touch_log.jsonl")


class Probe(Node):
    def __init__(self):
        super().__init__("touch_probe")
        self.state = {}
        self.seen = {}
        self.create_subscription(JointState, "/joint_states", self.on_state, 10)
        self.pub = self.create_publisher(JointState, "/joint_commands", 10)
        self.cmd = None

    def on_state(self, m):
        now = time.monotonic()
        self.state.update(zip(m.name, m.position))
        self.seen.update((n, now) for n in m.name)

    def spin_for(self, s):
        """Keep re-sending the current command (watchdog) while waiting."""
        end = time.monotonic() + s
        while time.monotonic() < end:
            if self.cmd:
                self.pub.publish(JointState(name=list(JOINTS), position=self.cmd))
            rclpy.spin_once(self, timeout_sec=1.0 / RATE_HZ)

    def readback(self):
        stale = [j for j in JOINTS if time.monotonic() - self.seen.get(j, -1e9) > STALE_S]
        if stale:
            raise RuntimeError(f"no fresh readback for {stale}: servo bus/cable? stopping")
        return [self.state[j] for j in JOINTS]

    def move_to(self, target, deg_s=10.0):
        start = self.cmd or self.readback()
        span = max(abs(t - s) for t, s in zip(target, start))
        n = max(1, math.ceil(math.degrees(span) / (deg_s / RATE_HZ)))
        for i in range(1, n + 1):
            self.cmd = [s + i / n * (t - s) for s, t in zip(start, target)]
            self.spin_for(1.0 / RATE_HZ)


def solve(x, y, z, pitch, seed):
    sols = ik(x / 1000, y / 1000, z / 1000, math.radians(pitch), 0.0, seed=seed)
    return list(sols[0]) + [GRIP_CLOSED] if sols else None


def fk_z(q):
    return fk(q[:5])[2, 3] * 1000


def touch(node, x, y, pitch):
    seed = node.readback()[:5]
    above = solve(x, y, START_MM, pitch, seed)
    if above is None or solve(x, y, FLOOR_MM, pitch, seed) is None:
        print(f"({x}, {y}) pitch {pitch}: not reachable from {START_MM} down to {FLOOR_MM} mm, skipped")
        return None
    node.move_to(above)
    node.spin_for(1.0)
    gaps, z = [], START_MM
    best = None
    while z > FLOOR_MM:
        z -= STEP_MM
        q = solve(x, y, z, pitch, node.cmd[:5])
        if q is None:
            break
        node.move_to(q, deg_s=6.0)
        node.spin_for(SETTLE_S)
        rb = node.readback()
        gap = fk_z(rb) - z                  # readback height minus commanded height
        gaps.append(gap)
        base = min(gaps[:4]) if len(gaps) >= 4 else None
        if base is not None and gap - base > CONTACT_MM:
            break
        best = (rb, z, gap)
    else:
        print(f"({x}, {y}) pitch {pitch}: reached the {FLOOR_MM} mm floor without contact")
    node.move_to(solve(x, y, z + 25, pitch, node.cmd[:5]) or above, deg_s=10.0)   # back off at once
    if best is None:
        return None
    rb, zc, gap = best
    rec = dict(x=x, y=y, pitch=pitch, cmd_z_mm=round(zc, 1), fk_z_contact_mm=round(fk_z(rb), 1),
               sag_mm=round(gaps[0], 1), servos_deg=[round(math.degrees(a) + 90, 1) for a in rb])
    print(f"({x}, {y}) pitch {pitch}: contact; FK says the tip is at z {rec['fk_z_contact_mm']:+.1f} mm "
          f"(true 0); servos {rec['servos_deg']}")
    with open(LOG, "a") as f:
        f.write(json.dumps(rec) + "\n")
    return rec


def main():
    nums = [float(a) for a in sys.argv[1:]]
    if not nums or len(nums) % 3:
        sys.exit("usage: touch_probe.py X Y PITCH [X Y PITCH ...]")
    rclpy.init()
    node = Probe()
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if all(j in node.state for j in JOINTS) and node.pub.get_subscription_count():
            break
    else:
        sys.exit("no /joint_states or no arm_driver subscriber")
    arm(node)
    for i in range(0, len(nums), 3):
        touch(node, *nums[i:i + 3])
    rclpy.shutdown()


if __name__ == "__main__":
    main()
