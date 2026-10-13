#!/usr/bin/env python3
"""Guided, hands-free checkerboard capture: the window says where to hold the board and snaps on its own.

    python3 calibration/guided.py PREFIX      # e.g. v  -> shots/v01.png, v02.png, ...

For each pose the window shows an instruction and a target box. When the board is inside the box,
tilted as asked and held still for STEADY_S, the frame is saved and the next pose starts.
Keys: s = skip this pose, q = quit.
"""
import sys
import time

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import CompressedImage

PATTERN = (9, 6)
OUT = "/ws/calibration/shots"
WIN = "DOFBOT guided calibration"
STEADY_S, STILL_PX = 1.0, 1.5        # hand tremor alone is ~0.5 px per frame
GRACE_S = 0.4                         # a missed detection this short doesn't reset the hold timer


def detect(gray):
    """Fast adaptive detector first; fall back to the sector-based one (copes with glare/edges)."""
    ok, c = cv2.findChessboardCorners(gray, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_FAST_CHECK)
    if not ok:
        ok, c = cv2.findChessboardCornersSB(gray, PATTERN)
    if ok and c[0, 0].sum() > c[-1, 0].sum():
        c = c[::-1].copy()                    # same corner order from both detectors (top-left first)
    return ok, c

# (instruction, target centre as image fraction, tilt test on (top/bottom, left/right) ratios)
FLAT = lambda tb, lr: abs(tb - 1) < 0.08 and abs(lr - 1) < 0.08
ANY = lambda tb, lr: True
POSES = [
    ("LEFT edge: board touching the left side (any angle)", (0.28, 0.50), ANY),
    ("RIGHT edge: board touching the right side (any angle)", (0.72, 0.50), ANY),
    ("TOP edge: board touching the top (any angle)", (0.50, 0.32), ANY),
    ("BOTTOM edge: board touching the bottom (any angle)", (0.50, 0.68), ANY),
    ("Centre, gentle tilt: LEFT side nearer (~15 deg)", (0.50, 0.50), lambda tb, lr: lr > 1.05),
    ("Centre, gentle tilt: RIGHT side nearer (~15 deg)", (0.50, 0.50), lambda tb, lr: lr < 0.95),
]
TOL = 0.10                            # how close the board centre must be to the target (image fraction)
MIN_AREA, MAX_AREA = 0.13, 0.40       # board size as a fraction of the image: about 50-70 cm away


def ratios(c):
    """Perspective ratios in IMAGE orientation: >1 means the top (or left) side is nearer."""
    g = c.reshape(PATTERN[1], PATTERN[0], 2)
    rows = sorted((g[0], g[-1]), key=lambda r: r[:, 1].mean())
    cols = sorted((g[:, 0], g[:, -1]), key=lambda r: r[:, 0].mean())
    span = lambda p: np.linalg.norm(p[-1] - p[0])
    return span(rows[0]) / span(rows[1]), span(cols[0]) / span(cols[1])


def main():
    prefix = sys.argv[1] if len(sys.argv) > 1 else "v"
    rclpy.init()
    node = rclpy.create_node("guided_capture")
    latest = []
    node.create_subscription(CompressedImage, "/image_raw/compressed",
                             lambda m: (latest.clear(), latest.append(m)), 5)
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 960, 720)
    i, prev, still_since, flash_until, last_good = 0, None, None, 0.0, 0.0
    while rclpy.ok() and i < len(POSES):
        rclpy.spin_once(node, timeout_sec=0.03)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q") or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            break
        if key == ord("s"):
            print(f"pose {i + 1} skipped", flush=True)
            i, prev, still_since = i + 1, None, None
            continue
        if not latest:
            continue
        raw = cv2.imdecode(np.frombuffer(latest.pop().data, np.uint8), cv2.IMREAD_COLOR)
        img = raw.copy()
        h, w = img.shape[:2]
        text, (tx, ty), tilt_ok = POSES[i]
        gray = cv2.cvtColor(raw, cv2.COLOR_BGR2GRAY)
        ok, c = detect(gray)
        status, colour = "board not found", (0, 0, 255)
        good = False
        if ok:
            cx, cy = c.reshape(-1, 2).mean(axis=0) / (w, h)
            tb, lr = ratios(c)
            area = cv2.contourArea(cv2.convexHull(c.reshape(-1, 2))) / (w * h)
            in_box = abs(cx - tx) < TOL and abs(cy - ty) < TOL
            if area < MIN_AREA:
                status = f"come CLOSER  (board is {area * 100:.0f}% of image, need {MIN_AREA * 100:.0f}%+)"
            elif area > MAX_AREA:
                status = f"move BACK a little  ({area * 100:.0f}% of image)"
            elif not in_box:
                status = "move into the box"
            elif not tilt_ok(tb, lr):
                status = f"adjust tilt  (top/bottom {tb:.2f}  left/right {lr:.2f})"
            else:
                good = True
            cv2.drawChessboardCorners(img, PATTERN, c, ok)
        now = time.monotonic()
        if good and prev is not None and prev.shape == c.shape and np.abs(c - prev).max() < STILL_PX:
            still_since = still_since or now
        elif good:
            still_since = None                     # moved: restart the hold
        elif now - last_good > GRACE_S:
            still_since = None                     # lost for too long
        if good:
            last_good, prev = now, c
        elif now - last_good > GRACE_S:
            prev = None
        if still_since is not None:
            held = now - still_since
            status, colour = f"hold still... {max(0.0, STEADY_S - held):.1f}s", (0, 200, 255)
            if held >= STEADY_S and good:
                name = f"{prefix}{i + 1:02d}"
                cv2.imwrite(f"{OUT}/{name}.png", raw)
                print(f"{name}: captured  ({text})  centre ({cx:.2f}, {cy:.2f})  ratios tb {tb:.2f} lr {lr:.2f}",
                      flush=True)
                i, still_since, prev, flash_until = i + 1, None, None, now + 1.2
        # overlay: target box, instruction, status
        bw, bh = int(0.50 * w), int(0.45 * h)    # roughly the board's size at the target distance
        x0, y0 = int(tx * w - bw / 2), int(ty * h - bh / 2)
        cv2.rectangle(img, (x0, y0), (x0 + bw, y0 + bh), (255, 200, 0), 2)
        cv2.rectangle(img, (0, 0), (w, 52), (0, 0, 0), -1)
        cv2.putText(img, f"Pose {min(i + 1, len(POSES))}/{len(POSES)}: {text}", (8, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        if now < flash_until:
            status, colour = "CAPTURED - next pose", (0, 255, 0)
        cv2.putText(img, status, (8, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 2)
        cv2.imshow(WIN, img)
    print("guided capture finished", flush=True)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
