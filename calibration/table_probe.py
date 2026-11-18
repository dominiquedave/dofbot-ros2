#!/usr/bin/env python3
"""Pixel -> table position by ray/plane intersection (unit 7, topic 6).

    python3 calibration/table_probe.py [TOP_MM]      (default 30 = a Yahboom cube's top face)
1. Lay the 100 mm ArUco marker flat on the table. Once it has held still for STEADY_S the window locks the
   table plane (marker frame: origin at the marker centre, X red, Y green, Z up out of the table) and writes
   calibration/table_pose.yaml (camera <- table transform plus the arm's servo angles).
2. Click any pixel. Its ray is intersected with the table (z=0) and with the plane TOP_MM above it, and both
   hits are shown in marker-frame mm, plus how far the z=0 hit lands beyond the true one (away from the camera).
r = re-lock the table, c = clear the clicks, q / X = quit. Each click is appended to shots/table_probe.jsonl.
"""
import json
import math
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from sensor_msgs.msg import CompressedImage, JointState

from marker_z import HERE, find, load_cal, measure

WIN = "DOFBOT camera - table probe"
STEADY_S, STILL_PX = 1.0, 1.5


def ray_hit(u, v, K, D, R, t, z_plane):
    """Where the ray through pixel (u, v) meets the plane z = z_plane of the marker frame, in metres."""
    n = cv2.undistortPoints(np.array([[[u, v]]], np.float64), K, D).reshape(2)
    d_cam = np.array([n[0], n[1], 1.0])          # ray direction in the camera frame
    C = -R.T @ t                                 # camera centre in the marker frame
    d = R.T @ d_cam                              # ray direction in the marker frame
    s = (z_plane - C[2]) / d[2]
    return C + s * d, C


def main():
    top = (float(sys.argv[1]) if len(sys.argv) > 1 else 30.0) / 1000
    K, D = load_cal()
    rclpy.init()
    node = rclpy.create_node("table_probe")
    frame, joints = [None], [None]

    def on_img(m):
        frame[0] = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)

    node.create_subscription(CompressedImage, "/image_raw/compressed", on_img, 5)
    node.create_subscription(JointState, "/joint_states",
                             lambda m: joints.__setitem__(0, [round(math.degrees(p) + 90, 1) for p in m.position]), 5)

    # Optional touch-off (table_touch.yaml): marker centre in base_link, marker axes squared to base x/y.
    try:
        touch = np.array(yaml.safe_load(open(f"{HERE}/table_touch.yaml"))["marker_centre_base_mm"][:2])
    except OSError:
        touch = None
    lock = None                     # (R, t) of the table in the camera frame
    clicks = []
    still_since, last_c = None, None
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(WIN, lambda ev, x, y, *_: clicks.append([x, y, None]) if ev == cv2.EVENT_LBUTTONDOWN else None)

    while True:
        rclpy.spin_once(node, timeout_sec=0.02)
        if frame[0] is None:
            continue
        img = frame[0]
        vis = img.copy()

        if lock is None:
            c = find(img)
            if c is not None:
                cv2.polylines(vis, [c.astype(int)], True, (0, 255, 255), 2)
                moved = last_c is None or np.abs(c - last_c).max() > STILL_PX
                still_since = time.time() if moved or still_since is None else still_since
                last_c = c
                if time.time() - still_since >= STEADY_S:
                    m = measure(c, K, D)
                    R, _ = cv2.Rodrigues(m["rvec"])
                    lock = (R, m["tvec"].flatten(), m["rvec"])
                    C = -R.T @ lock[1]
                    print(f"TABLE LOCKED: camera {C[2] * 100:.1f} cm above the table, "
                          f"{math.hypot(C[0], C[1]) * 100:.1f} cm from the marker centre horizontally, "
                          f"view tilt {m['tilt']:.0f} deg; servos {joints[0]}")
                    yaml.safe_dump(dict(rvec=m["rvec"].flatten().tolist(), tvec=lock[1].tolist(),
                                        servos_deg=joints[0], marker_edge_m=0.1,
                                        note="table (marker) frame -> camera optical frame, cv2 solvePnP"),
                                   open(f"{HERE}/table_pose.yaml", "w"))
            else:
                still_since = last_c = None
            cv2.putText(vis, "hold the marker still to lock the table", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        else:
            R, t, rvec = lock
            cv2.drawFrameAxes(vis, K, D, rvec, t, 0.05)
            cv2.putText(vis, "TABLE LOCKED - click a pixel (r relock, c clear)", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            for i, cl in enumerate(clicks):
                u, v, res = cl
                if res is None:
                    p0, C = ray_hit(u, v, K, D, R, t, 0.0)
                    pt, _ = ray_hit(u, v, K, D, R, t, top)
                    rng0, rngt = math.hypot(*(p0 - C)[:2]), math.hypot(*(pt - C)[:2])
                    res = cl[2] = dict(px=[u, v], table_mm=(p0[:2] * 1000).round(1).tolist(),
                                       top_mm=(pt[:2] * 1000).round(1).tolist(),
                                       beyond_mm=round((rng0 - rngt) * 1000, 1),
                                       shift_mm=round(float(np.linalg.norm(p0 - pt)[()] * 1000), 1),
                                       top_plane_mm=top * 1000, servos_deg=joints[0])
                    if touch is not None:
                        res["top_base_mm"] = (touch + pt[:2] * 1000).round(1).tolist()
                    print(f"click {i + 1} at px ({u}, {v}): table-plane hit X {res['table_mm'][0]:+.1f} "
                          f"Y {res['table_mm'][1]:+.1f} mm | {top * 1000:.0f} mm-plane hit X {res['top_mm'][0]:+.1f} "
                          f"Y {res['top_mm'][1]:+.1f} mm | table hit is {res['beyond_mm']:.1f} mm farther from the camera"
                          + (f" | top in base_link x {res['top_base_mm'][0]:.1f} y {res['top_base_mm'][1]:.1f} mm"
                             if touch is not None else ""))
                    with open(f"{HERE}/shots/table_probe.jsonl", "a") as f:
                        f.write(json.dumps(res) + "\n")
                cv2.drawMarker(vis, (u, v), (0, 0, 255), cv2.MARKER_CROSS, 14, 2)
                cv2.putText(vis, f"{i + 1}: z0 ({res['table_mm'][0]:+.0f},{res['table_mm'][1]:+.0f}) "
                                 f"top ({res['top_mm'][0]:+.0f},{res['top_mm'][1]:+.0f})",
                            (u + 8, v - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)

        cv2.imshow(WIN, vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("r"):
            lock, still_since, last_c = None, None, None
        elif key == ord("c"):
            clicks.clear()
        if key == ord("q") or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            break
    cv2.imwrite(f"{HERE}/shots/table_probe_last.png", vis)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
