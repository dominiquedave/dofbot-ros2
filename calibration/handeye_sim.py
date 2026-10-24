#!/usr/bin/env python3
"""Simulated eye-in-hand calibration: can we recover T_tool_cam from (joint angles, marker pose) pairs?

    python3 calibration/handeye_sim.py
No ROS, no arm. Picks a made-up "true" camera mount, puts the 100 mm marker on the table where the camera
sees it at the start pose, then for random poses around that start: projects the marker corners through
the calibrated K/D, adds pixel noise, runs the same solvePnP as marker_z.py, adds servo readback noise to
the joint angles, and feeds the pairs to cv2.calibrateHandEye. Reports how far the answer is from the truth
as a function of pose spread, pixel noise and joint noise. Run from the workspace root (imports FK).
"""
import sys
import cv2
import numpy as np

sys.path.insert(0, "src/dofbot_kinematics")
from dofbot_kinematics.kinematics import fk, servo_deg_to_rad   # noqa: E402

sys.path.insert(0, "calibration")
from marker_z import EDGE_M, load_cal                              # noqa: E402

W, H, MARGIN = 640, 480, 40
LO = np.array([5, 5, 5, 5, 5.0])
HI = np.array([175, 175, 175, 175, 265.0])
START = np.array([90, 125, 5, 5, 90.0])   # roughly where the arm was by hand on 2026-10-23
h = EDGE_M / 2
OBJ = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])   # same corner order as marker_z.measure

METHODS = {"Tsai": cv2.CALIB_HAND_EYE_TSAI, "Park": cv2.CALIB_HAND_EYE_PARK,
           "Horaud": cv2.CALIB_HAND_EYE_HORAUD, "Daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS}


def T(R=np.eye(3), t=(0, 0, 0)):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = R, t
    return out


def rot(axis, deg):
    return cv2.Rodrigues(np.asarray(axis, float) * np.radians(deg) / np.linalg.norm(axis))[0]


# Guess at the real mount: optical axis ~parallel to the approach axis (tilt 44 vs 42.5 deg measured),
# 6 cm behind the fingertips and 4 cm "above" the gripper (tool -y), tipped down 5 deg, image rolled 3 deg.
X_TRUE = T(rot([1, 0, 0], 5) @ rot([0, 0, 1], 3), (0.0, -0.04, -0.06))


def cam_in_base(servo, X):
    return fk(servo_deg_to_rad(servo)) @ X


def place_marker(X):
    """Marker flat on the table (z = 0, facing up) where the start pose's optical axis meets it."""
    C = cam_in_base(START, X)
    o, d = C[:3, 3], C[:3, 2]
    p = o + d * (-o[2] / d[2])
    return T(np.eye(3), p)          # ArUco z points out of the paper, toward the viewer: here, straight up


def clear_of_table(servo, X, min_z=0.04):
    """Fingertips and camera at least min_z above the table; the gripper isn't modelled beyond that."""
    return fk(servo_deg_to_rad(servo))[2, 3] > min_z and cam_in_base(servo, X)[2, 3] > min_z


def view(servo, X, M, K, D):
    """Pixel corners of marker M seen from servo pose, or None if it isn't fully in the image."""
    Tcm = np.linalg.inv(cam_in_base(servo, X)) @ M
    pc = (Tcm[:3, :3] @ OBJ.T).T + Tcm[:3, 3]
    if (pc[:, 2] < 0.05).any() or Tcm[2, 2] > -0.2:        # behind the camera / seen edge-on or from behind
        return None
    px = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), K, D)[0].reshape(4, 2)
    if (px < MARGIN).any() or (px[:, 0] > W - MARGIN).any() or (px[:, 1] > H - MARGIN).any():
        return None
    return px


def sample_poses(n, spread, X, M, K, D, rng, roll_spread=None):
    """n random poses within +-spread deg of START (joint5 +-roll_spread) that keep the marker in view."""
    """spread=None samples the whole joint range: the "orbit the marker" strategy."""
    roll_spread = (spread or 0) * 3 if roll_spread is None else roll_spread
    s = np.array([spread or 0] * 4 + [roll_spread])
    out = []
    for _ in range(20000):
        q = rng.uniform(LO, HI) if spread is None else np.clip(START + rng.uniform(-s, s), LO, HI)
        if clear_of_table(q, X) and view(q, X, M, K, D) is not None:
            out.append(q)
            if len(out) == n:
                break
    return out


def solve(poses, X, M, K, D, rng, px_noise, joint_noise, method):
    Rg, tg, Rt, tt = [], [], [], []
    for q in poses:
        px = view(q, X, M, K, D) + rng.normal(0, px_noise, (4, 2))
        _, rv, tv = cv2.solvePnP(OBJ, px, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        G = fk(servo_deg_to_rad(q + rng.normal(0, joint_noise, 5)))   # what the servos *report*
        Rg.append(G[:3, :3]); tg.append(G[:3, 3])
        Rt.append(cv2.Rodrigues(rv)[0]); tt.append(tv.flatten())
    R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=method)
    return T(R, t.flatten())


def error(Xest, X):
    dR = Xest[:3, :3].T @ X[:3, :3]
    return np.degrees(np.linalg.norm(cv2.Rodrigues(dR)[0])), 1000 * np.linalg.norm(Xest[:3, 3] - X[:3, 3])


def trial_stats(spread, px_noise, joint_noise, method, K, D, n=10, trials=100, roll_spread=None):
    rng = np.random.default_rng(0)
    M = place_marker(X_TRUE)
    errs = []
    for _ in range(trials):
        poses = sample_poses(n, spread, X_TRUE, M, K, D, rng, roll_spread)
        if len(poses) < n:
            return None
        errs.append(error(solve(poses, X_TRUE, M, K, D, rng, px_noise, joint_noise, method), X_TRUE))
    e = np.array(errs)
    return np.median(e, axis=0), np.percentile(e, 90, axis=0)


def row(label, r):
    if r is None:
        print(f"  {label:34s} couldn't find enough poses with the marker in view")
    else:
        (mr, mt), (pr, pt) = r
        print(f"  {label:34s} rot {mr:5.2f} deg (90%: {pr:5.2f})   pos {mt:5.1f} mm (90%: {pt:5.1f})")


def main():
    K, D = load_cal()
    M = place_marker(X_TRUE)
    C = cam_in_base(START, X_TRUE)
    print(f"start pose {START.tolist()}: camera {np.round(C[:3, 3] * 100, 1)} cm, "
          f"marker at {np.round(M[:3, 3] * 100, 1)} cm, range {np.linalg.norm(M[:3, 3] - C[:3, 3]) * 100:.1f} cm")
    print("\n1) sanity: no noise at all (should be ~0)")
    row("Tsai, spread 10 deg", trial_stats(10, 0, 0, METHODS["Tsai"], K, D, trials=10))
    print("\n2) realistic: 0.3 px corner noise, 0.5 deg servo readback noise, 10 poses")
    for name, m in METHODS.items():
        row(f"{name}, spread 10 deg", trial_stats(10, 0.3, 0.5, m, K, D))
    print("\n3) pose spread (Park, same noise): small motions = weak geometry")
    for s in (3, 6, 10, 15):
        row(f"spread {s} deg (roll {3 * s})", trial_stats(s, 0.3, 0.5, METHODS["Park"], K, D))
    row("spread 10 deg, NO wrist roll", trial_stats(10, 0.3, 0.5, METHODS["Park"], K, D, roll_spread=0))
    print("\n4) which noise hurts? (Park, spread 10)")
    row("pixels only (0.3 px)", trial_stats(10, 0.3, 0, METHODS["Park"], K, D))
    row("joints only (0.5 deg)", trial_stats(10, 0, 0.5, METHODS["Park"], K, D))
    row("joints 1.0 deg", trial_stats(10, 0.3, 1.0, METHODS["Park"], K, D))
    print("\n5) more poses (Park, spread 10, realistic noise)")
    for n in (5, 10, 20):
        row(f"{n} poses", trial_stats(10, 0.3, 0.5, METHODS["Park"], K, D, n=n))


if __name__ == "__main__":
    main()
