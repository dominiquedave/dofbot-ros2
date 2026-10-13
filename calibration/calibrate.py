#!/usr/bin/env python3
"""Calibrate the DOFBOT camera from the checkerboard shots in calibration/shots/c*.png.

    python3 calibration/calibrate.py [--save]
Prints fx, fy, cx, cy, distortion, overall and per-shot reprojection error (pixels).
--save writes calibration/dofbot_camera.yaml in ROS camera_info format.
"""
import glob
import os
import sys
import cv2
import numpy as np

PATTERN, SQUARE = (9, 6), 0.024             # inner corners, metres (printed and ruler-checked)
HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    obj = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2) * SQUARE
    objs, imgs, names, size = [], [], [], None
    for path in sorted(glob.glob(f"{HERE}/shots/c[0-9]*.png")):
        if path.endswith("_det.png"):
            continue
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        size = gray.shape[::-1]
        ok, c = cv2.findChessboardCornersSB(gray, PATTERN, cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if not ok:
            print("skip (no board):", os.path.basename(path))
            continue
        objs.append(obj); imgs.append(c); names.append(os.path.basename(path)[:-4])
    # k3 fixed at 0: it fitted no better (0.664 vs 0.665 px) and just chased noise
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(objs, imgs, size, None, None, flags=cv2.CALIB_FIX_K3)
    print(f"{len(names)} shots, image {size[0]}x{size[1]}")
    print(f"RMS reprojection error: {rms:.3f} px")
    print(f"fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  cy {K[1, 2]:.1f}")
    print("distortion k1 k2 p1 p2 k3:", " ".join(f"{v:+.4f}" for v in D.ravel()))
    print("per shot (px error, board distance cm):")
    for n, o, i, r, t in zip(names, objs, imgs, rvecs, tvecs):
        p, _ = cv2.projectPoints(o, r, t, K, D)
        err = np.sqrt(np.mean(np.sum((p - i) ** 2, axis=2)))
        print(f"  {n}: {err:.3f}   {np.linalg.norm(t) * 100:.0f} cm")
    if "--save" in sys.argv:
        P = np.hstack([K, np.zeros((3, 1))])
        yaml = (f"image_width: {size[0]}\nimage_height: {size[1]}\ncamera_name: usb_2.0_camera:_usb_camera\n"
                f"camera_matrix:\n  rows: 3\n  cols: 3\n  data: [{', '.join(f'{v:.6f}' for v in K.ravel())}]\n"
                f"distortion_model: plumb_bob\ndistortion_coefficients:\n  rows: 1\n  cols: 5\n"
                f"  data: [{', '.join(f'{v:.6f}' for v in D.ravel())}]\n"
                f"rectification_matrix:\n  rows: 3\n  cols: 3\n  data: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n"
                f"projection_matrix:\n  rows: 3\n  cols: 4\n  data: [{', '.join(f'{v:.6f}' for v in P.ravel())}]\n")
        with open(f"{HERE}/dofbot_camera.yaml", "w") as f:
            f.write(yaml)
        print("saved", f"{HERE}/dofbot_camera.yaml")


if __name__ == "__main__":
    main()
