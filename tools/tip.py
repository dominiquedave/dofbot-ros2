"""Move the DOFBOT fingertip in straight base_link millimetres, via our IK (laptop side).

    ./ros-laptop.sh "cd tools && python3 tip.py where"            # fingertip x y z (mm), pitch, servos
    ./ros-laptop.sh "cd tools && python3 tip.py 0 0 -10"          # 10 mm straight down
    ./ros-laptop.sh "cd tools && python3 tip.py at 200 0 60"      # absolute x y z (mm)
    ./ros-laptop.sh "cd tools && python3 tip.py at 200 0 60 -60"  # ... with the approach pitch in deg
    ./ros-laptop.sh "cd tools && python3 tip.py 0 0 30 grip=135"  # lift 30 mm holding the gripper at 135
Keeps the current approach pitch (or the closest one that reaches) and the gripper as it is. The fingertip
moves along a straight line (IK every 4 mm, aborting on an IK branch jump), then re-aims from the readback
up to CORRECT_ITERS times to cancel the servos' visible shortfall.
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
CORRECT_ITERS = 1       # readback re-aim passes after a move (0 = off); more oscillate on backlash
MAX_CORRECT_M = 0.035   # never aim more than this past the target
STEP_M = 0.004          # straight-line waypoint spacing
MAX_JUMP = math.radians(10)   # joint change between waypoints that means an IK branch jump
MAX_LAG = math.radians(12)   # readback this far behind the command for LAG_S = blocked; stop
LAG_S = 1.0                  # (readbacks refresh ~0.6 s while streaming, so a moving joint looks 5-8 deg behind)
FLOOR_M = -0.015        # no waypoint below this (table = 0; corrections may aim a little under)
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
    if not ik(x, y, z, pitch, roll0, seed=start[:5]):
        p2, sols = ik_any_pitch(x, y, z, roll0, prefer=pitch, seed=start[:5])
        if not sols:
            sys.exit("unreachable")
        print(f"pitch {math.degrees(pitch):.1f} can't reach; using {math.degrees(p2):.1f}")
        pitch = p2
    g = math.radians(grip[0] - 90) if grip else start[5]

    def plan(q_from, goal, goal_pitch):
        """Straight fingertip line from where q_from puts it to goal, IK every STEP_M, seeded by the previous
        waypoint. A joint-space move between two IK branches once swung the tip down through a cube
        (2026-11-18), so a branch jump or a waypoint below FLOOR_M aborts instead."""
        fx, fy, fz, fp, _ = target_from_joints(q_from[:5])
        n = max(1, math.ceil(math.dist((fx, fy, fz), goal) / STEP_M))
        q, out = list(q_from[:5]), []
        for i in range(1, n + 1):
            f = i / n
            pt = [a + f * (b - a) for a, b in zip((fx, fy, fz), goal)]
            pr = fp + f * (goal_pitch - fp)
            if pt[2] < FLOOR_M:
                sys.exit(f"path goes below the floor at z {pt[2] * 1000:.0f} mm; not moving")
            sols = ik(*pt, pr, roll0, seed=q) or ik_any_pitch(*pt, roll0, prefer=pr, seed=q)[1]
            if not sols:
                sys.exit(f"no IK along the path at {[round(v * 1000) for v in pt]} mm; not moving")
            jump = max(abs(a - b) for a, b in zip(sols[0], q))
            if jump > MAX_JUMP:
                sys.exit(f"IK branch jump of {math.degrees(jump):.0f} deg along the path; not moving")
            q = list(sols[0])
            out.append(q + [g])
        return out

    def stream(frm, waypoints):
        arm(node)
        lag_t = [None]
        for to in waypoints:
            span = max(abs(t - s) for t, s in zip(to, frm))
            n = max(1, math.ceil(math.degrees(span) / (MAX_DEG_S / RATE_HZ)))
            t0 = time.monotonic()
            for i in range(1, n + 1):
                cmd = [s + i / n * (t - s) for s, t in zip(frm, to)]
                pub.publish(JointState(name=list(JOINTS), position=cmd))
                rclpy.spin_once(node, timeout_sec=0)
                time.sleep(max(0.0, t0 + i / RATE_HZ - time.monotonic()))
                # Blocked or lost joint: readback lagging the command by > MAX_LAG (arm pressing on something,
                # or a servo dropped off the bus) -> hold where it actually is and stop.
                lag = max(abs(c - state[j]) for c, j in zip(cmd[:5], JOINTS[:5]))
                stale = [j for j in JOINTS if time.monotonic() - seen.get(j, -1e9) > 1.5]
                lag_t[0] = lag_t[0] or time.monotonic() if lag > MAX_LAG else None
                if (lag_t[0] and time.monotonic() - lag_t[0] > LAG_S) or stale:
                    hold = [state[j] for j in JOINTS]
                    for _ in range(3):
                        pub.publish(JointState(name=list(JOINTS), position=hold))
                        time.sleep(0.1)
                    sys.exit(f"STOPPED: {'servos not reporting ' + str(stale) if stale else f'a joint lags its command by {math.degrees(lag):.0f} deg (blocked?)'}; holding at {describe(hold)}")
            frm = to
        end = time.monotonic() + 0.8                 # let the servos settle and fresh readbacks arrive
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        return [state[j] for j in JOINTS]

    path = plan(start, (x, y, z), pitch)
    target = path[-1]
    rb = stream(start, path)
    json.dump([x, y, z, pitch], open(LAST, "w"))
    print("commanded:", describe(target))
    print("readback: ", describe(rb))
    # Re-aim from the readback: the servos stop short (sag/deadband, 10-20 mm at reach), so aim past the
    # target by the measured shortfall. Fixes what the readback can see; unseen backlash remains (~8 mm).
    aim = [x, y, z]
    for k in range(CORRECT_ITERS):
        got = fk(rb[:5])[:3, 3]
        err = [t - g for t, g in zip((x, y, z), got)]
        if math.dist(err, (0, 0, 0)) < 0.004:
            break
        aim = [a + e for a, e in zip(aim, err)]
        if math.dist(aim, (x, y, z)) > MAX_CORRECT_M:
            print("correction too large; stopping where it is")
            break
        if not ik_any_pitch(*aim, roll0, prefer=pitch, seed=rb[:5])[1]:
            print("corrected aim unreachable; stopping where it is")
            break
        prev = target
        path = plan(prev, aim, target_from_joints(prev[:5])[3])   # keep the approach angle in use
        target = path[-1]
        rb = stream(prev, path)
        print(f"corrected {k + 1}:", describe(rb))


if __name__ == "__main__":
    main()
