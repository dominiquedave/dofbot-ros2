"""Move the whole DOFBOT to a pose given in servo degrees, as a slow 10 Hz command stream (laptop side).

    ./ros-laptop.sh "python3 tools/goto.py 90 135 5 5 90 30"        # Yahboom's look-down pose
    ./ros-laptop.sh "python3 tools/goto.py 90 135 5 5 90 30 15"     # ... at 15 deg/s (default 10)

Servo order is base, shoulder, elbow, wrist pitch, wrist roll, gripper. Every joint moves together and
arrives at the same time; each command is a small step, so if the stream dies the arm stops within one.
The Pi still clamps to its limits (elbow/wrist can't go below 5 deg).
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from sweep import arm, RATE_HZ

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper")


def main():
    args = [float(a) for a in sys.argv[1:]]
    if len(args) not in (6, 7):
        sys.exit("usage: goto.py s1 s2 s3 s4 s5 s6 [deg_per_s]")
    target = [math.radians(d - 90) for d in args[:6]]
    speed = abs(args[6]) if len(args) == 7 else 10.0
    rclpy.init()
    node = Node("goto")
    state = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda m: state.update(zip(m.name, m.position)), 10)
    pub = node.create_publisher(JointState, "/joint_commands", 10)
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.1)
        if all(j in state for j in JOINTS) and pub.get_subscription_count():
            break
    else:
        sys.exit("no /joint_states or no arm_driver subscriber: is run-arm.sh running?")

    start = [state[j] for j in JOINTS]
    span = max(abs(t - s) for t, s in zip(target, start))
    n = max(1, math.ceil(math.degrees(span) / (speed / RATE_HZ)))
    print("from", [round(math.degrees(s) + 90) for s in start], "to", [round(a) for a in args[:6]],
          f"({n} commands)")
    arm(node)
    t0 = time.monotonic()
    for i in range(1, n + 1):
        f = i / n
        pub.publish(JointState(name=list(JOINTS),
                               position=[s + f * (t - s) for s, t in zip(start, target)]))
        rclpy.spin_once(node, timeout_sec=0)
        time.sleep(max(0.0, t0 + i / RATE_HZ - time.monotonic()))
    print("goto done")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
