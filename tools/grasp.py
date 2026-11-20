"""Gentle top-down grasp from where the arm hovers now (unit 8).

    ./ros-laptop.sh "cd tools && python3 grasp.py [GRASP_Z_MM] [LIFT_MM]"     (defaults 12, 30)
1. Lower the open gripper straight down (same x, y, approach angle) in 2 mm steps to GRASP_Z_MM, stopping
   early if the readback stops following (touched the table or the cube): light contact, then back off 2 mm.
2. Close in 3 deg steps from a pre-close angle; contact = the gripper readback lagging its command by
   CONTACT_DEG. Hold at contact + HOLD_DEG, never further (no stall, no rattle; the driver's GripGuard is
   the backstop).
3. Lift LIFT_MM, holding the grip, and report whether the gripper is still blocked (= holding something).
"""
import math
import sys

import rclpy

from touch_probe import Probe, solve, fk_z, JOINTS, arm  # noqa: F401
from dofbot_kinematics.kinematics import ik_any_pitch, target_from_joints

STEP_MM = 2.0
CONTACT_MM = 6.0                  # backstop only: free-air sag drifts ~3-4 mm over a 40 mm descent
PRECLOSE_DEG = 120.0
GRIP_STEP_DEG = 3.0
CONTACT_DEG = 4.0
HOLD_DEG = 2.0
GRIP_MAX_DEG = 178.0


def ik_at(x, y, z, pitch, seed, grip):
    p, sols = ik_any_pitch(x / 1000, y / 1000, z / 1000, 0.0, prefer=pitch, seed=seed)
    return (list(sols[0]) + [grip]) if sols else None


def main():
    grasp_z = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
    lift = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
    rclpy.init()
    node = Probe()
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if all(j in node.state for j in JOINTS) and node.pub.get_subscription_count():
            break
    else:
        sys.exit("no /joint_states or no arm_driver")
    arm(node)
    rb = node.readback()
    x, y, z, pitch, _ = target_from_joints(rb[:5])
    x, y, z = x * 1000, y * 1000, z * 1000
    node.cmd = rb
    grip = math.radians(30 - 90)                      # open the jaws before descending
    node.move_to(node.cmd[:5] + [grip], deg_s=40.0)
    node.spin_for(0.8)
    print(f"start: tip {x:.0f}, {y:.0f}, {z:.0f} mm, pitch {math.degrees(pitch):.0f}")

    # 1. descend
    gaps, zc = [], z
    while zc - STEP_MM >= grasp_z:
        zc -= STEP_MM
        q = ik_at(x, y, zc, pitch, node.cmd[:5], grip)
        if q is None:
            sys.exit(f"no IK at z {zc:.0f}")
        node.move_to(q, deg_s=6.0)
        node.spin_for(0.35)
        gaps.append(fk_z(node.readback()) - zc)
        # contact = two readings in a row well above the early (free-air) sag gap
        if len(gaps) >= 6 and min(gaps[-2:]) - min(gaps[:4]) > CONTACT_MM:
            zc += STEP_MM
            node.move_to(ik_at(x, y, zc, pitch, node.cmd[:5], grip), deg_s=6.0)
            print(f"touched something at commanded z {zc - STEP_MM:.0f}; backed off to {zc:.0f}")
            break
    node.spin_for(0.5)
    print(f"grasp height: commanded z {zc:.0f} mm, readback z {fk_z(node.readback()):.0f} mm")

    # 2. close until the jaws meet the object
    g = max(math.degrees(grip) + 90, PRECLOSE_DEG)
    node.move_to(node.cmd[:5] + [math.radians(g - 90)], deg_s=40.0)
    node.spin_for(1.2)                                # let the jaws finish moving before judging lag
    held, lagged = None, 0
    while g < GRIP_MAX_DEG:
        g = min(g + GRIP_STEP_DEG, GRIP_MAX_DEG)
        node.move_to(node.cmd[:5] + [math.radians(g - 90)], deg_s=20.0)
        node.spin_for(0.6)
        got = math.degrees(node.readback()[5]) + 90
        lagged = lagged + 1 if g - got > CONTACT_DEG else 0
        if lagged >= 2:
            held = got + HOLD_DEG
            node.move_to(node.cmd[:5] + [math.radians(held - 90)], deg_s=20.0)
            print(f"jaws met the object at {got:.1f} deg; holding at {held:.1f}")
            break
    if held is None:
        print(f"closed to {g:.0f} deg without meeting anything: missed")
    node.spin_for(0.5)

    # 3. lift
    gq = node.cmd[5]
    q = ik_at(x, y, zc + lift, pitch, node.cmd[:5], gq)
    node.move_to(q, deg_s=6.0)
    node.spin_for(0.8)
    got = math.degrees(node.readback()[5]) + 90
    cmd = math.degrees(gq) + 90
    print(f"lifted {lift:.0f} mm; gripper {got:.1f} vs command {cmd:.1f} -> "
          f"{'still blocked: holding it' if held and cmd - got > 1.0 else 'not blocked: probably empty'}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
