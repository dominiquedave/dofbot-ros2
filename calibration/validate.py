#!/usr/bin/env python3
"""Held-out check: how well does the SAVED calibration explain shots it never saw?

    python3 calibration/validate.py [PREFIX]   # every shots/PREFIX*.png (default v)
For each held-out shot, solvePnP fits only the board pose (intrinsics stay fixed), then the
reprojection error is reported. Close to the calibration RMS = the calibration generalises.
"""
import glob
import os
import sys

import cv2
import numpy as np
import yaml

PATTERN, SQUARE = (9, 6), 0.024
HERE = os.path.dirname(os.path.abspath(__file__))
FLAGS = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY


def rms(obj, c, r, t, K, D):
    p, _ = cv2.projectPoints(obj, r, t, K, D)
    return np.sqrt(np.mean(np.sum((p - c) ** 2, axis=2)))


def main():
    cal = yaml.safe_load(open(f"{HERE}/dofbot_camera.yaml"))
    K = np.array(cal["camera_matrix"]["data"]).reshape(3, 3)
    D = np.array(cal["distortion_coefficients"]["data"])
    obj = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2) * SQUARE
    errs = []
    prefix = sys.argv[1] if len(sys.argv) > 1 else "v"
    for path in sorted(glob.glob(f"{HERE}/shots/{prefix}[0-9]*.png")):
        name = os.path.basename(path)[:-4]
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        ok, c = cv2.findChessboardCornersSB(gray, PATTERN, FLAGS)
        if not ok:                            # small/far boards: classic detector + sub-pixel refine
            ok, c = cv2.findChessboardCorners(gray, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH)
            if ok:
                c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1),
                                     (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
        if not ok:
            print(f"  {name}: no board")
            continue
        _, r, t = cv2.solvePnP(obj, c, K, D)
        e = rms(obj, c, r, t, K, D)
        _, r0, t0 = cv2.solvePnP(obj, c, K, None)   # same shot, distortion ignored
        e0 = rms(obj, c, r0, t0, K, None)
        errs.append(e)
        area = cv2.contourArea(cv2.convexHull(c.reshape(-1, 2))) / gray.size
        print(f"  {name}: {e:.3f} px   ({e0:.2f} px if distortion were ignored)   "
              f"board {np.linalg.norm(t) * 100:.0f} cm away, {area * 100:.0f}% of image")
    if errs:
        print(f"held-out RMS over {len(errs)} shots: {np.sqrt(np.mean(np.square(errs))):.3f} px")


if __name__ == "__main__":
    main()
