"""The arm's reachable workspace, scored by how steeply the gripper can point down there. No ROS.

The arm is symmetric about the base axis: joint1 only rotates the vertical plane that joints 2-4
work in. So the work is one 2D map over that plane, (s, z) with s = signed distance from the base
axis (s < 0 = reaching back over the top), and the 3D cloud is that map swept through joint1's
range. (LINK_C, the 0.6 mm out-of-plane CAD offset, is ignored for display.)

Score per cell: the approach pitch closest to straight down (-90 deg) that has an IK solution
inside the servo limits. 0 deg off vertical = a top-down grasp works; 90 = only level; more = the
gripper has to point upward. Cells with no solution at any pitch are unreachable (NaN).

Roll is tried at 0 and 180 deg: a two-finger gripper turned half a turn is the same grasp. With
roll 0 only, every point behind the base came out unreachable: reaching back over the top flips
the wrist, so roll 0 needs joint5 at 180 deg, just past its 175 deg limit.
"""
import math

import numpy as np

from .kinematics import JOINT_LIMITS, ik_any_pitch


def best_pitch_map(res=0.01, s_max=0.36, z_min=0.0, z_max=0.47, pitch_step_deg=2.0):
    """-> (s values, z values, deg_off_vertical[s, z] with NaN = unreachable, pitch_deg[s, z])."""
    s_vals = np.arange(-s_max, s_max + 1e-9, res)
    z_vals = np.arange(z_min, z_max + 1e-9, res)
    off = np.full((len(s_vals), len(z_vals)), np.nan)
    pitch = np.full_like(off, np.nan)
    for i, s in enumerate(s_vals):
        for j, z in enumerate(z_vals):
            # the plane facing +y (joint1 = 0): s > 0 is in front, s < 0 behind the base
            best = None
            for roll in (0.0, math.pi):
                p, sols = ik_any_pitch(0.0, s, z, roll, prefer=-math.pi / 2, step=math.radians(pitch_step_deg))
                if sols and (best is None or abs(p + math.pi / 2) < abs(best + math.pi / 2)):
                    best = p
            if best is not None:
                p = best
                pitch[i, j] = math.degrees(p)
                off[i, j] = abs(math.degrees(p) + 90.0)
    return s_vals, z_vals, off, pitch


def colour(deg_off_vertical):
    """green (straight down works) -> yellow (45) -> orange (level) -> red (must point up)."""
    t = deg_off_vertical
    if t <= 45:
        return (0.2 + 0.8 * t / 45, 0.85, 0.25)
    if t <= 90:
        return (1.0, 0.85 - 0.35 * (t - 45) / 45, 0.2)
    return (1.0, 0.25, 0.2)


def sweep(s_vals, z_vals, off, yaw_limits=JOINT_LIMITS[0], yaw_step_deg=10.0):
    """2D map -> 3D points [(x, y, z, deg_off)] for joint1 across its limits."""
    pts = []
    yaws = np.arange(yaw_limits[0], yaw_limits[1] + 1e-9, math.radians(yaw_step_deg))
    cells = [(s, z, off[i, j]) for i, s in enumerate(s_vals) for j, z in enumerate(z_vals)
             if not math.isnan(off[i, j])]
    for q1 in yaws:
        c, sn = math.cos(q1), math.sin(q1)
        for s, z, d in cells:          # the plane at joint1 = 0 points along +y; rotate it by q1
            pts.append((-sn * s, c * s, z, d))
    return pts
