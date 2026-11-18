"""Move the DOFBOT fingertip in straight base_link millimetres, via our IK (laptop side).

    ./ros-laptop.sh "cd tools && python3 tip.py where"            # fingertip x y z (mm), pitch, servos
    ./ros-laptop.sh "cd tools && python3 tip.py 0 0 -10"          # 10 mm straight down
    ./ros-laptop.sh "cd tools && python3 tip.py at 200 0 60"      # absolute x y z (mm)
    ./ros-laptop.sh "cd tools && python3 tip.py at 200 0 60 -60"  # ... with the approach pitch in deg
    ./ros-laptop.sh "cd tools && python3 tip.py 0 0 30 grip=135"  # lift 30 mm holding the gripper at 135
Keeps the current approach pitch (or the closest one that reaches) and the gripper as it is. Moves at
MAX_DEG_S along a joint-space line, so long moves curve a little; use small steps near the table.
The Pi still clamps and rejects big steps. Prints the new fingertip position when done.
"""
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../src/dofbot_kinematics"))
from dofbot_kinematics.kinematics import fk, ik, ik_any_pitch, target_from_joints  # noqa: E402
from sweep import arm, RATE_HZ  # noqa: E402

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper")
MAX_DEG_S = 8.0
MAX_MOVE_MM = 150.0
LAST = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".tip_last.json")   # last commanded target


def describe(q):
    x, y, z, pitch, roll = target_from_joints(q[:5])
    return (f"tip x {x * 1000:.1f}  y {y * 1000:.1f}  z {z * 1000:.1f} mm, pitch {math.degrees(pitch):.1f} deg; "
            f"servos {[round(math.degrees(a) + 90, 1) for a in q]}")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("grip=")]
    grip = [float(a[5:]) for a in sys.argv[1:] if a.startswith("grip=")]   # grip=135 holds the gripper there
    rclpy.init()
    node = Node("tip")
    state, seen = {}, {}

    def on_state(m):
        state.update(zip(m.name, m.position))
        seen.update((n, time.monotonic()) for n in m.name)
    node.create_subscription(JointState, "/joint_states", on_state, 10)
    pub = node.create_publisher(JointState, "/joint_commands", 10)
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if all(j in state for j in JOINTS) and pub.get_subscription_count():
            break
    else:
        sys.exit("no /joint_states or no arm_driver subscriber: is run-arm.sh running?")
    for _ in range(15):                       # make sure every joint is reporting NOW, not just once
        rclpy.spin_once(node, timeout_sec=0.1)
    stale = [j for j in JOINTS if time.monotonic() - seen.get(j, -1e9) > 1.5]
    if stale:
        sys.exit(f"no fresh readback for {stale}: a servo stopped answering (bus/cable?); not moving")
    start = [state[j] for j in JOINTS]
    if not args or args[0] == "where":
        print(describe(start))
        return

    x0, y0, z0, pitch0, roll0 = target_from_joints(start[:5])
    if args[0] == "at":
        x, y, z = (float(a) / 1000 for a in args[1:4])
        pitch = math.radians(float(args[4])) if len(args) > 4 else pitch0
    else:
        # Step from the last COMMANDED target, not the readback: at full reach the arm sags 10-20 mm,
        # so stepping from the readback ratchets the tip down into the table (2026-11-17).
        try:
            bx, by, bz, bp = json.load(open(LAST))
            if math.dist((bx, by, bz), (x0, y0, z0)) > 0.035:
                raise ValueError("arm is far from the last commanded target")
            x0, y0, z0, pitch0 = bx, by, bz, bp
        except (OSError, ValueError):
            print("no recent commanded target: stepping from the readback (sag not compensated)")
        dx, dy, dz = (float(a) / 1000 for a in args[:3])
        x, y, z, pitch = x0 + dx, y0 + dy, z0 + dz, pitch0
    dist = math.dist((x, y, z), (x0, y0, z0)) * 1000
    if dist > MAX_MOVE_MM:
        sys.exit(f"refusing a {dist:.0f} mm move (> {MAX_MOVE_MM:.0f}); go in steps")
    sols = ik(x, y, z, pitch, roll0, seed=start[:5])
    if not sols:
        pitch, sols = ik_any_pitch(x, y, z, roll0, prefer=pitch, seed=start[:5])
        if not sols:
            sys.exit("unreachable")
        print(f"pitch {math.degrees(pitch0):.1f} can't reach; using {math.degrees(pitch):.1f}")
    target = list(sols[0]) + [math.radians(grip[0] - 90) if grip else start[5]]

    span = max(abs(t - s) for t, s in zip(target, start))
    n = max(1, math.ceil(math.degrees(span) / (MAX_DEG_S / RATE_HZ)))
    arm(node)
    t0 = time.monotonic()
    for i in range(1, n + 1):
        f = i / n
        pub.publish(JointState(name=list(JOINTS), position=[s + f * (t - s) for s, t in zip(start, target)]))
        rclpy.spin_once(node, timeout_sec=0)
        time.sleep(max(0.0, t0 + i / RATE_HZ - time.monotonic()))
    time.sleep(0.5)
    json.dump([x, y, z, pitch], open(LAST, "w"))
    print("commanded:", describe(target))
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    print("readback: ", describe([state[j] for j in JOINTS]), "(the difference is sag/deadband)")


if __name__ == "__main__":
    main()
