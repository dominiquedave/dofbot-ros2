#!/usr/bin/env python3
"""Grab one camera frame and check it for the 9x6 checkerboard (headless calibration helper).

    python3 calibration/snap.py NAME     -> calibration/shots/NAME.png (+ NAME_det.png with corners drawn)
Waits DELAY_S after "go" so the board can settle, then keeps grabbing frames until two in a row show
the corners within STILL_PX of each other (board held still), up to TIMEOUT_S.
Prints whether the board was found, where it sits in the image, how big it is and how tilted.
"""
import sys
import time
import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import CompressedImage

PATTERN = (9, 6)
OUT = "/ws/calibration/shots"
DELAY_S, STILL_PX, TIMEOUT_S = 5.0, 1.0, 10.0   # hand tremor alone is ~0.5 px per frame
FLAGS = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY


def grab():
    """Settle for DELAY_S, then return the first frame whose corners match the previous frame's."""
    rclpy.init()
    node = rclpy.create_node("snap")
    latest = []
    node.create_subscription(CompressedImage, "/image_raw/compressed",
                             lambda m: (latest.clear(), latest.append(m)), 5)
    print(f"hold still... capturing in {DELAY_S:.0f} s", flush=True)
    end = time.monotonic() + DELAY_S
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    prev, img, moved = None, None, None
    end = time.monotonic() + TIMEOUT_S
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        if not latest:
            continue
        img = cv2.imdecode(np.frombuffer(latest.pop().data, np.uint8), cv2.IMREAD_COLOR)
        ok, c = cv2.findChessboardCornersSB(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), PATTERN, FLAGS)
        if ok and prev is not None:
            moved = np.abs(c - prev).max()
            if moved < STILL_PX:
                break
        prev = c if ok else None
    else:
        print("never got two still frames in a row" + (f" (last move {moved:.1f} px)" if moved else ""))
    node.destroy_node()
    rclpy.shutdown()
    if moved is not None:
        print(f"steady: corners moved {moved:.2f} px between the last two frames")
    return img


def main():
    name = sys.argv[1]
    img = grab()
    cv2.imwrite(f"{OUT}/{name}.png", img)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    # sector-based detector: copes with laminate glare and is sub-pixel accurate on its own
    ok, corners = cv2.findChessboardCornersSB(gray, PATTERN, FLAGS)
    sharp = cv2.Laplacian(gray, cv2.CV_64F).var()
    if not ok:
        print(f"{name}: board NOT found (sharpness {sharp:.0f}, mean brightness {gray.mean():.0f})")
        return
    c = corners.reshape(-1, 2)
    h, w = gray.shape
    cx, cy = c.mean(axis=0)
    area = cv2.contourArea(cv2.convexHull(c.astype(np.float32))) / (w * h)
    # The detector may number corners from any board corner, so pick the rows/columns by where
    # they sit in the IMAGE: ratios > 1 mean the image's top (or left) side is nearer the camera.
    g = c.reshape(PATTERN[1], PATTERN[0], 2)
    rows = sorted((g[0], g[-1]), key=lambda r: r[:, 1].mean())
    cols = sorted((g[:, 0], g[:, -1]), key=lambda r: r[:, 0].mean())
    span = lambda pts: np.linalg.norm(pts[-1] - pts[0])
    top, bot = span(rows[0]), span(rows[1])
    left, right = span(cols[0]), span(cols[1])
    det = img.copy()
    cv2.drawChessboardCorners(det, PATTERN, corners, ok)
    cv2.imwrite(f"{OUT}/{name}_det.png", det)
    print(f"{name}: FOUND  centre ({cx / w:.2f}, {cy / h:.2f}) of image, covers {area * 100:.0f}% of it, "
          f"edge ratios top/bottom {top / bot:.2f} left/right {left / right:.2f}, sharpness {sharp:.0f}")


if __name__ == "__main__":
    main()
