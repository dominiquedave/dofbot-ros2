"""Closed-form FK/IK for the Yahboom DOFBOT (5 revolute joints + gripper). numpy only, no ROS.

Replaces the vendor's closed aarch64 `libdofbot_kinemarics.so` (KDL LMA with z forced to 0.01 and
roll derived from reach). Geometry is dofbot_description/urdf/dofbot.urdf; the tests rebuild the
chain from that XML, so a typo in the numbers below fails CI instead of the arm.

Angles are URDF radians: rad = (servo_deg - 90) * pi/180. All zeros = every servo at 90 = arm
straight up. Positions are metres in base_link.

Chain, with the base yaw (joint1) factored out, is a planar 3-link arm in a vertical plane:
  shoulder (joint2) at height H_SHOULDER, two links of L2/L3 to the wrist-pitch joint (joint4),
  then a rigid LINK_A (+ a tiny LINK_B CAD offset) to the tool point on the joint5 (roll) axis.
joint2..4 all bend the same plane, joint5 spins the gripper about its own approach axis.

Tool point: the link5 frame origin. In the URDF that frame sits 0.18385 m past joint4 and the
link5 mesh (roll servo + gripper) is drawn 0.11 m behind it, so the frame lands on the fingertips:
the mesh ends 1 mm past it, centred between the two fingers (<0.5 mm off-axis). It is also exactly
the frame TF shows as link5, which makes the FK checkable with `ros2 run tf2_ros tf2_echo`.
Pass tool_offset < 0 (e.g. -0.015) to aim deeper, at the middle of the finger pads.

Tool frame axes: z = approach (points out of the fingertips), x = joint2 axis when joint5 = 0.
"""
import math

import numpy as np

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5")

# From the URDF joint origins (see the module docstring for which is which).
H_BASE = 0.064            # joint1 origin z (base_link -> link1)
H_SHOULDER_UP = 0.0435    # joint2 origin z (link1 -> link2)
H_SHOULDER = H_BASE + H_SHOULDER_UP
L2 = 0.08285              # joint3 origin x (link2 -> link3)
L3 = 0.08285              # joint4 origin x (link3 -> link4)
LINK_A = 0.18385          # joint5 origin x: joint4 -> tool, along the forearm
LINK_B = 0.00215          # joint5 origin y: in-plane sideways offset (CAD residue)
LINK_C = 0.000605         # joint5 origin z: out-of-plane offset along the joint2 axis
TOOL_OFFSET = 0.0         # extra distance along the approach axis past link5's origin
HOME_Z = H_SHOULDER + L2 + L3 + LINK_A   # 0.4574, confirmed by TF on the real arm

# Servo limits from dofbot_hw.safety (5..175 deg, joint5 5..265 deg) converted to URDF radians.
# They are inside the URDF limits (+-90 deg, joint5 -90..180), so a solution here is one the Pi
# will execute without clamping. Kept as a copy: dofbot_hw is a Pi package.
JOINT_LIMITS = tuple((math.radians(lo - 90.0), math.radians(hi - 90.0)) for lo, hi in
                     ((5, 175), (5, 175), (5, 175), (5, 175), (5, 265)))
URDF_LIMITS = ((-1.5708, 1.5708),) * 4 + ((-1.5708, 3.1416),)

_EPS = 1e-9


def wrap(a):
    """Angle to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def servo_deg_to_rad(deg):
    return [math.radians(d - 90.0) for d in deg]


def rad_to_servo_deg(rad):
    return [math.degrees(r) + 90.0 for r in rad]


def _rot_z(q):
    c, s = math.cos(q), math.sin(q)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def _rot_y(q):
    c, s = math.cos(q), math.sin(q)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.0]])


def _trans(x, y, z):
    t = np.eye(4)
    t[:3, 3] = (x, y, z)
    return t


def fk(joints, tool_offset=TOOL_OFFSET):
    """joints (rad, joint1..joint5; a 6th gripper value is ignored) -> 4x4 tool pose in base_link.

    Straight transcription of the URDF chain, so it stays readable next to the XML.
    """
    q1, q2, q3, q4, q5 = (float(v) for v in joints[:5])
    return (_trans(0, 0, H_BASE) @ _rot_z(q1)
            @ _trans(0, 0, H_SHOULDER_UP) @ _rot_y(math.pi / 2) @ _rot_z(q2)
            @ _trans(-L2, 0, 0) @ _rot_z(q3)
            @ _trans(-L3, 0, 0) @ _rot_z(q4)
            @ _trans(-LINK_A, -LINK_B, -LINK_C) @ _rot_y(-math.pi / 2) @ _rot_z(q5)
            @ _trans(0, 0, tool_offset))


# The planar picture. After yaw q1, let y' = (-sin q1, cos q1, 0) (horizontal, in the arm plane)
# and x' = (cos q1, sin q1, 0) (the joint2 axis, normal to the plane). A point is described by
# s (along y'), h (height above the shoulder) and a constant -LINK_C along x'. Every link at
# absolute angle phi (sum of joint2..4 so far) points along (-sin phi, cos phi) in (s, h):
# phi = 0 is straight up and positive angles lean toward -y'. That sign is why the "front" of
# the arm (servo 1 at 90 deg reaching +y) needs negative joint2..4.

def _tool_in_plane(q2, q3, q4, tool_offset):
    th = q2 + q3 + q4
    reach = LINK_A + tool_offset
    s = -L2 * math.sin(q2) - L3 * math.sin(q2 + q3) - reach * math.sin(th) - LINK_B * math.cos(th)
    h = L2 * math.cos(q2) + L3 * math.cos(q2 + q3) + reach * math.cos(th) - LINK_B * math.sin(th)
    return s, h


def target_from_joints(joints, tool_offset=TOOL_OFFSET):
    """joints -> (x, y, z, pitch, roll), the exact parameters ik() takes. Inverse of ik()."""
    q1, q2, q3, q4, q5 = (float(v) for v in joints[:5])
    x, y, z = fk(joints, tool_offset)[:3, 3]
    s, _ = _tool_in_plane(q2, q3, q4, tool_offset)
    out = 1.0 if s >= 0 else -1.0
    th = q2 + q3 + q4
    pitch = math.atan2(math.cos(th), -out * math.sin(th))
    roll = wrap(q5 if out > 0 else q5 - math.pi)
    return float(x), float(y), float(z), pitch, roll


def _in_limits(q, limits, tol=1e-9):
    return all(lo - tol <= v <= hi + tol for v, (lo, hi) in zip(q, limits))


def _distance(q, seed):
    return sum(wrap(a - b) ** 2 for a, b in zip(q, seed))


def ik(x, y, z, pitch, roll=0.0, seed=None, limits=JOINT_LIMITS, tool_offset=TOOL_OFFSET):
    """Tool position + approach -> every joint solution within limits, best first.

    pitch: elevation of the approach axis (tool z) above horizontal, measured in the arm's
      vertical plane with "horizontal" pointing away from the base axis. -pi/2 = pointing straight
      down (top grasp), 0 = level and reaching outward, +pi/2 = straight up (home pose).
      Values past +-pi/2 tilt the fingers back toward the base.
    roll: rotation of the gripper about the approach axis. 0 means the tool x axis is
      outward x up, i.e. the jaws open sideways across the arm plane. Defined against the
      plane, not joint5, so both base branches below give the same physical grasp.
    seed: current joints; solutions are sorted by joint-space distance to it (default: home).

    A 5-DOF arm can't choose yaw independently: the approach always lies in the vertical plane
    through the base axis (to within LINK_C = 0.6 mm), so position + pitch + roll is the whole
    reachable pose. Because of that 0.6 mm the two branches' planes are not exactly opposite:
    their approach axes differ in yaw by 2*asin(LINK_C / r) (0.7 deg at r = 10 cm, large only
    within a few mm of the base axis). Filter on solution[0] if that matters to you.

    Up to four candidates: base facing the target or turned away (reaching back over the top),
    each with elbow up/down. Returns [] if the point is out of reach or every candidate breaks
    a joint limit; an empty list is the only failure signal (no exception), so callers can try
    another pitch. See ik_any_pitch() when pitch doesn't matter.
    """
    seed = [0.0] * 5 if seed is None else [float(v) for v in seed[:5]]
    r2 = x * x + y * y
    if r2 < LINK_C * LINK_C:
        return []          # inside the 0.6 mm cylinder the plane offset makes unreachable
    s_abs = math.sqrt(r2 - LINK_C * LINK_C)
    h = z - H_SHOULDER
    reach = LINK_A + tool_offset
    sols = []
    for out in (1.0, -1.0):
        s = out * s_abs
        q1 = wrap(math.atan2(y, x) - math.atan2(s, -LINK_C))
        th = math.atan2(-out * math.cos(pitch), math.sin(pitch))
        # Wrist (joint4) = tool - forearm, then a textbook 2-link problem for joint2/3.
        ws = s + reach * math.sin(th) + LINK_B * math.cos(th)
        wh = h - reach * math.cos(th) + LINK_B * math.sin(th)
        X, Y = wh, -ws           # rotate so angles are the usual atan2 ones (0 = up)
        c3 = (X * X + Y * Y - L2 * L2 - L3 * L3) / (2 * L2 * L3)
        if abs(c3) > 1.0 + 1e-12:
            continue
        c3 = max(-1.0, min(1.0, c3))
        base3 = math.acos(c3)
        q5_world = wrap(roll if out > 0 else roll + math.pi)
        for q3 in ((base3, -base3) if base3 > 1e-9 else (0.0,)):
            q2 = wrap(math.atan2(Y, X) - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3)))
            q4 = wrap(th - q2 - q3)
            # joint5 spans 260 deg, so at most one of these 2*pi aliases fits.
            for q5 in (q5_world, q5_world + 2 * math.pi, q5_world - 2 * math.pi):
                q = [q1, q2, q3, q4, q5]
                if _in_limits(q, limits):
                    sols.append(np.array(q))
    sols.sort(key=lambda q: _distance(q, seed))
    return sols


def ik_any_pitch(x, y, z, roll=0.0, prefer=-math.pi / 2, step=math.radians(1.0), seed=None,
                 limits=JOINT_LIMITS, tool_offset=TOOL_OFFSET):
    """Search pitch outward from `prefer` until ik() succeeds -> (pitch, solutions).

    The vendor IK hides this choice (fixed z, roll from reach). Here the caller states a
    preference, top-down by default, and gets the closest pitch that works. With 0.184 m from
    the wrist-pitch joint to the fingertips, straight down can't reach table height (z ~ 0)
    inside the servo limits, so table picks come back tilted, steeper for nearer blocks, which
    is the vendor's "angle from reach" heuristic falling out of the geometry.
    Returns (None, []) if no pitch in [-pi, pi) reaches.
    """
    n = int(math.ceil(math.pi / step))
    for k in range(n + 1):
        for p in ((prefer,) if k == 0 else (prefer - k * step, prefer + k * step)):
            sols = ik(x, y, z, wrap(p), roll, seed, limits, tool_offset)
            if sols:
                return wrap(p), sols
    return None, []
