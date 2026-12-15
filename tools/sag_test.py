"""Measure how far the real shoulder servo sags under the arm's weight (laptop side, PID-lab bridge).

    ./ros-laptop.sh "python3 tools/sag_test.py"                 # elbow + wrist straight (arm stretched out)
    ./ros-laptop.sh "python3 tools/sag_test.py --elbow 30"      # ... with the elbow folded (servo 3 at 30)

The arm faces forward (base 90), elbow/wrist fixed, gripper left where it is. The shoulder steps forward
from home (servo 90 = straight up) through --angles (servo degrees; lower = leaning forward). At each one
it waits --settle s, averages the servo readback for 1 s, and reports sag = measured - commanded (+ = drooped further forward)
(in joint degrees from vertical). Then it goes home. Moves stream at 10 deg/s like goto.py.
"""
import argparse
import csv
import math
import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from sweep import arm, RATE_HZ

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper")
HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--angles", default="90,75,60,45,30,15", help="shoulder servo degrees, comma-separated")
    ap.add_argument("--elbow", type=float, default=90.0)
    ap.add_argument("--wrist", type=float, default=90.0)
    ap.add_argument("--settle", type=float, default=2.0)
    ap.add_argument("--trace", type=float, default=0.0, help="print the sag every TRACE s while settling")
    ap.add_argument("--speed", type=float, default=10.0, help="deg/s")
    a = ap.parse_args()
    angles = [float(x) for x in a.angles.split(",")]
    if min(angles) < 15:
        raise SystemExit("refusing shoulder below servo 15 (75 deg forward): keep the tip off the table")

    rclpy.init()
    node = Node("sag_test")
    state = {}
    node.create_subscription(JointState, "/joint_states", lambda m: state.update(zip(m.name, m.position)), 10)
    pub = node.create_publisher(JointState, "/joint_commands", 10)
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.1)
        if all(j in state for j in JOINTS) and pub.get_subscription_count():
            break
    else:
        raise SystemExit("no /joint_states or no arm_driver subscriber: is run-arm.sh running?")
    gripper = math.degrees(state["gripper"]) + 90

    def go(servos):
        target = [math.radians(d - 90) for d in servos]
        start = [state[j] for j in JOINTS]
        n = max(1, math.ceil(math.degrees(max(abs(t - s) for t, s in zip(target, start))) / (a.speed / RATE_HZ)))
        t0 = time.monotonic()
        for i in range(1, n + 1):
            f = i / n
            pub.publish(JointState(name=list(JOINTS), position=[s + f * (t - s) for s, t in zip(start, target)]))
            rclpy.spin_once(node, timeout_sec=0)
            time.sleep(max(0.0, t0 + i / RATE_HZ - time.monotonic()))

    def hold(servos, seconds, trace=0.0):
        """Keep re-sending the pose at 10 Hz while waiting: the driver disarms after ~2 s of silence."""
        pos, xs = [math.radians(d - 90) for d in servos], []
        t0 = time.monotonic()
        i = 0
        while time.monotonic() - t0 < seconds:
            pub.publish(JointState(name=list(JOINTS), position=pos))
            i += 1
            while time.monotonic() < t0 + i / RATE_HZ:
                rclpy.spin_once(node, timeout_sec=0.02)
            xs.append(math.degrees(state["joint2"]) + 90)
            if trace and i % round(trace * RATE_HZ) == 0:
                print(f"    t {i / RATE_HZ:5.1f} s  sag {servos[1] - xs[-1]:+5.2f} deg", flush=True)
        return sum(xs) / len(xs)

    arm(node)
    rows = []
    print(f"elbow {a.elbow:g}, wrist {a.wrist:g}  |  angles from vertical, + = forward")
    try:
        for s2 in angles:
            pose = [90, s2, a.elbow, a.wrist, 90, gripper]
            go(pose)
            hold(pose, a.settle, a.trace)
            meas = hold(pose, 1.0)
            asked, got = 90 - s2, 90 - meas          # joint degrees from vertical, forward positive
            rows.append((a.elbow, a.wrist, s2, round(meas, 2), round(got - asked, 2)))
            print(f"  asked {asked:5.1f} deg  measured {got:6.2f} deg  sag {got - asked:+5.2f} deg")
    finally:
        print("going home")
        go([90, 90, 90, 90, 90, gripper])
        rclpy.shutdown()
    path = os.path.join(HERE, "sag_runs.csv")
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "elbow", "wrist", "shoulder_cmd", "shoulder_meas", "sag_deg"])
        for r in rows:
            w.writerow([time.strftime("%Y-%m-%d %H:%M"), *r])


if __name__ == "__main__":
    main()
