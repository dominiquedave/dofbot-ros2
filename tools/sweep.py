"""Stream a slow move of one joint as a 10 Hz command stream (tests the Pi's watchdog).

    ./ros-laptop.sh "python3 tools/sweep.py joint1 30 10"   # base +30 deg at 10 deg/s

Each command is a 1 deg step, so if the stream dies (network drop, Ctrl-C, crash)
the arm stops within one step. That's what plan Phase 2's "done when" checks.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

RATE_HZ = 10.0


def main():
    if len(sys.argv) != 4:
        sys.exit("usage: sweep.py <joint> <total_deg> <deg_per_s>")
    joint, total, speed = sys.argv[1], float(sys.argv[2]), abs(float(sys.argv[3]))
    rclpy.init()
    node = Node("sweep")
    state = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda m: state.update(zip(m.name, m.position)), 10)
    pub = node.create_publisher(JointState, "/joint_commands", 10)
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.1)
        if joint in state and pub.get_subscription_count():
            break
    else:
        sys.exit("no /joint_states or no arm_driver subscriber: is run-arm.sh running?")

    start = state[joint]
    step = math.radians(speed / RATE_HZ) * (1 if total >= 0 else -1)
    n = int(abs(total) / (speed / RATE_HZ))
    print(f"{joint}: sweeping {total:+.0f} deg at {speed} deg/s ({n} commands)")
    t0 = time.monotonic()
    for i in range(1, n + 1):
        pub.publish(JointState(name=[joint], position=[start + i * step]))
        rclpy.spin_once(node, timeout_sec=0)
        time.sleep(max(0.0, t0 + i / RATE_HZ - time.monotonic()))
    print("sweep done")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
