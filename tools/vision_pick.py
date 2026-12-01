"""Vision-guided pick (unit 8): see a coloured cube from the look pose, grasp it, lift it.

    ./ros-laptop.sh "cd tools && python3 vision_pick.py"                       # real arm (table_touch.yaml)
    ./sim.sh "cd tools && python3 vision_pick.py --marker=-50,290"            # sim: marker centre in base, mm
    ... --dry       # stop after printing where the cube is (no hover, no grasp)
    ... --hsv 170,120,70,10,255,255   # H/S/V min then max (H wraps through red when min > max)

Pipeline, all of it the unit 7 machinery, none of it sim ground truth:
1. goto.py to the near look pose LOOK.
2. Lock the table plane from the ArUco marker (marker_z.find/measure -> camera <- table transform).
   The target is located relative to the marker, so the arm's FK error never enters the cube position.
3. Colour mask -> largest blob. Its pixels' rays are cut with the plane CUBE_MM up (the top face).
   The camera sees the top face AND the near side faces, so the blob's centroid sits too close to the
   camera; the far edge of the blob is pure top face, so centre = far edge - half a cube, back toward
   the camera, laterally the middle of the blob.
4. Marker frame -> base: marker centre in base (touch-off) + marker xy (axes squared to base x/y).
5. tip.py hovers above the centre, grasp.py descends, closes on contact, lifts.
"""
import argparse
import math
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from sensor_msgs.msg import CompressedImage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../calibration"))
from marker_z import find, load_cal, measure  # noqa: E402
from table_probe import ray_hit  # noqa: E402

LOOK = "90 123 5 -2 90 30"
CUBE_MM = 30.0
HOVER_MM = 70.0
GRASP_Z_MM = 12.0
LIFT_MM = 30.0
MIN_BLOB_PX = 150


def frames(n, timeout=10.0):
    """n fresh camera frames (the first after subscribing can be stale)."""
    node = rclpy.create_node("vision_pick_cam")
    got = []
    node.create_subscription(CompressedImage, "/image_raw/compressed",
                             lambda m: got.append(cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)), 5)
    t0 = time.time()
    while len(got) < n + 2 and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    if len(got) < n + 2:
        sys.exit("no camera frames on /image_raw/compressed")
    return got[2:]


def blob(img, hsv_min, hsv_max):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    lo, hi = np.array(hsv_min), np.array(hsv_max)
    if lo[0] > hi[0]:   # red wraps through H = 0
        mask = cv2.inRange(hsv, lo, np.array([179, hi[1], hi[2]])) | cv2.inRange(hsv, np.array([0, lo[1], lo[2]]), hi)
    else:
        mask = cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        return None
    c = max(cs, key=cv2.contourArea)
    return c.reshape(-1, 2) if cv2.contourArea(c) >= MIN_BLOB_PX else None


def cube_centre(contour, K, D, R, t):
    """Top-face centre in the marker frame (metres), from the blob outline."""
    top = CUBE_MM / 1000
    hits, C = zip(*(ray_hit(u, v, K, D, R, t, top) for u, v in contour))
    hits, C = np.array(hits)[:, :2], np.array(C[0])[:2]
    away = hits.mean(axis=0) - C
    away /= np.linalg.norm(away)                       # horizontal direction camera -> cube
    side = np.array([-away[1], away[0]])
    a, s = hits @ away, hits @ side
    far = np.percentile(a, 98)                         # far edge of the top face (robust to a stray pixel)
    centre_a = far - top / 2
    centre_s = (np.percentile(s, 2) + np.percentile(s, 98)) / 2
    return centre_a * away + centre_s * side


def run(*args):
    cmd = " ".join(args)
    print(f"$ {cmd}")
    r = subprocess.run([sys.executable, *args], cwd=HERE, capture_output=True, text=True)
    out = (r.stdout + r.stderr).strip().splitlines()
    for line in out[-4:]:
        print("   ", line)
    if r.returncode:
        sys.exit(f"step failed: {cmd}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--marker", help="marker centre in base_link, 'x,y' mm (default: calibration/table_touch.yaml)")
    ap.add_argument("--hsv", default="170,120,70,10,255,255")
    ap.add_argument("--dry", action="store_true")
    a = ap.parse_args()
    if a.marker:
        marker = np.array([float(v) for v in a.marker.split(",")])
    else:
        marker = np.array(yaml.safe_load(open(os.path.join(HERE, "../calibration/table_touch.yaml")))
                          ["marker_centre_base_mm"][:2])
    hsv = [int(v) for v in a.hsv.split(",")]

    run("goto.py", *LOOK.split(), "30")
    time.sleep(1.0)                                    # let the arm settle before trusting the image
    rclpy.init()
    K, D = load_cal()
    imgs = frames(3)
    img = imgs[-1]
    c = find(img)
    if c is None:
        sys.exit("ArUco marker not visible from the look pose")
    m = measure(c, K, D)
    R, _ = cv2.Rodrigues(m["rvec"])
    t = m["tvec"].flatten()
    cont = blob(img, hsv[:3], hsv[3:])
    if cont is None:
        sys.exit("no cube of that colour in view")
    xy = cube_centre(cont, K, D, R, t) * 1000 + marker
    print(f"cube top-face centre: base x {xy[0]:.1f}  y {xy[1]:.1f} mm  (blob {len(cont)} outline px)")
    vis = img.copy()
    cv2.drawContours(vis, [cont.reshape(-1, 1, 2)], -1, (0, 255, 0), 2)
    cv2.imwrite(os.path.join(HERE, "../calibration/shots/vision_pick_last.png"), vis)
    rclpy.shutdown()
    if a.dry:
        return

    run("tip.py", "at", f"{xy[0]:.1f}", f"{xy[1]:.1f}", f"{HOVER_MM:.0f}", "-90")
    out = run("grasp.py", f"{GRASP_Z_MM:.0f}", f"{LIFT_MM:.0f}")
    print("PICKED" if any("holding it" in line for line in out) else "MISSED")


if __name__ == "__main__":
    main()
