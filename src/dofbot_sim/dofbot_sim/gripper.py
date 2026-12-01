"""Simulated DOFBOT gripper: two sliding finger pads on link5, driven from the servo-6 angle.

The real gripper is a servo linkage; the sim replaces it with two prismatic fingers that open along
link5 x (the tool frame's sideways axis; z = approach, fingertips at the link5 origin). What matters
for grasping code is the servo angle <-> finger gap relation and that a blocked finger stops while its
target runs ahead, which is how the real readback shows contact (and how GripGuard spots a stall).

ANGLE_TO_GAP is an estimate pinned on two observations: the gripper parks closed near 180 deg, and a
30 mm cube was touched at ~135-140 deg (135 held it loosely, 160 stalled at 145.5; 2026-11-17).
The fully-open gap at 30 deg is a guess (~55 mm). Measure the real gap with a ruler at 30/90/135/180
and replace the table to make the sim exact.
"""
import numpy as np

# (servo deg, gap between pads in m). Higher deg = more closed.
ANGLE_TO_GAP = ((30.0, 0.055), (90.0, 0.042), (138.0, 0.030), (180.0, 0.0))
_DEG = np.array([a for a, _ in ANGLE_TO_GAP])
_GAP = np.array([g for _, g in ANGLE_TO_GAP])

FINGER_JOINTS = ("finger_left_joint", "finger_right_joint")
PAD_THICK, PAD_WIDE, PAD_LONG = 0.005, 0.016, 0.030   # along x (closing), y, z (approach)
SQUEEZE_N = 5.0          # per-finger force limit: a hobby servo through the linkage, roughly
MU = 1.5


def gap_from_deg(deg):
    return float(np.interp(deg, _DEG, _GAP))


def deg_from_gap(gap):
    return float(np.interp(gap, _GAP[::-1], _DEG[::-1]))   # interp needs increasing x


def finger_urdf():
    """Finger links + prismatic joints (each joint value = half the gap) + contact surface params."""
    out = []
    for name, sign in (("left", 1), ("right", -1)):
        link, joint = f"finger_{name}", f"finger_{name}_joint"
        box = f'<box size="{PAD_THICK} {PAD_WIDE} {PAD_LONG}"/>'
        origin = f'<origin xyz="{sign * PAD_THICK / 2} 0 {-PAD_LONG / 2}" rpy="0 0 0"/>'
        i = 1e-6
        out.append(
            f'<link name="{link}">'
            f'<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="0.01"/>'
            f'<inertia ixx="{i}" ixy="0" ixz="0" iyy="{i}" iyz="0" izz="{i}"/></inertial>'
            f'<visual>{origin}<geometry>{box}</geometry>'
            '<material name="pad"><color rgba="0.15 0.15 0.15 1"/></material></visual>'
            f'<collision>{origin}<geometry>{box}</geometry></collision></link>'
            f'<joint name="{joint}" type="prismatic"><parent link="link5"/><child link="{link}"/>'
            f'<origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="{sign} 0 0"/>'
            # Lower limit 2 mm past closed: a DART joint whose setpoint sits exactly on its limit stuck there
            # (left finger wouldn't reopen after a full close, 2026-12-01). Pads don't collide with each other.
            f'<limit lower="-0.002" upper="{_GAP.max() / 2 + 0.002}" effort="{SQUEEZE_N}" velocity="0.1"/>'
            '<dynamics damping="0.5" friction="0.0"/></joint>'
            f'<gazebo reference="{link}"><mu1>{MU}</mu1><mu2>{MU}</mu2><kp>1e5</kp><kd>10</kd>'
            '<minDepth>0.0005</minDepth></gazebo>')
    return "".join(out)
