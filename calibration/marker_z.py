#!/usr/bin/env python3
"""Measure how far the camera is from a flat 100 mm ArUco marker (unit 7, topic 5 warm-up).

    python3 calibration/marker_z.py [NAME]     -> calibration/shots/NAME.png (default marker)
Finds DICT_4X4_50 id 0 (page 2 of dofbot-calibration-targets.pdf) and reports:
  - its edge length in pixels, after undistorting the corners
  - Z = fx * 0.100 / edge, the simple pinhole estimate (assumes the marker faces the camera)
  - the solvePnP pose: true distance along the ray, depth Z, and how far the view is from straight-on
"""
import sys
import cv2
import numpy as np
import rclpy
import yaml
from sensor_msgs.msg import CompressedImage

import os
HERE = os.path.dirname(os.path.abspath(__file__))
EDGE_M = 0.100


def grab():
    rclpy.init()
    node = rclpy.create_node("marker_z")
    latest = []
    node.create_subscription(CompressedImage, "/image_raw/compressed",
                             lambda m: (latest.clear(), latest.append(m)), 5)
    for _ in range(30):                       # skip a few frames so auto-exposure has settled
        rclpy.spin_once(node, timeout_sec=0.2)
    while not latest:
        rclpy.spin_once(node, timeout_sec=0.2)
    img = cv2.imdecode(np.frombuffer(latest.pop().data, np.uint8), cv2.IMREAD_COLOR)
    node.destroy_node()
    rclpy.shutdown()
    return img


def load_cal():
    cal = yaml.safe_load(open(f"{HERE}/dofbot_camera.yaml"))
    return (np.array(cal["camera_matrix"]["data"]).reshape(3, 3),
            np.array(cal["distortion_coefficients"]["data"]))


def find(img):
    """Pixel corners (4x2, clockwise from top-left of the printed marker) of id 0, or None."""
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    corners, ids, _ = det.detectMarkers(img)
    if ids is None or 0 not in ids.flatten():
        return None
    return corners[list(ids.flatten()).index(0)].reshape(4, 2)


def measure(c, K, D):
    """Edge length, simple Z and the solvePnP pose for the marker corners c."""
    und = cv2.undistortPoints(c.reshape(-1, 1, 2), K, D, P=K).reshape(4, 2)
    edge = np.linalg.norm(und - np.roll(und, -1, axis=0), axis=1).mean()
    h = EDGE_M / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
    _, rvec, tvec = cv2.solvePnP(obj, c.astype(np.float64), K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    R, _ = cv2.Rodrigues(rvec)
    t = tvec.flatten()
    return dict(centre=und.mean(axis=0), edge=edge, z_simple=K[0, 0] * EDGE_M / edge,
                ray=np.linalg.norm(t), depth=t[2],
                tilt=np.degrees(np.arccos(abs(R[2, 2]))),   # marker normal vs optical axis
                rvec=rvec, tvec=tvec)


def report(m):
    print(f"marker centre at pixel ({m['centre'][0]:.0f}, {m['centre'][1]:.0f}); mean edge {m['edge']:.1f} px")
    print(f"simple Z = fx*0.1/edge = {m['z_simple'] * 100:.1f} cm")
    print(f"solvePnP: ray distance {m['ray'] * 100:.1f} cm, depth Z {m['depth'] * 100:.1f} cm, "
          f"view tilt {m['tilt']:.0f} deg from straight-on")


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "marker"
    K, D = load_cal()
    img = grab()
    cv2.imwrite(f"{HERE}/shots/{name}.png", img)
    c = find(img)
    if c is None:
        sys.exit(f"marker id 0 not found; frame saved to shots/{name}.png")
    m = measure(c, K, D)
    report(m)
    vis = img.copy()
    cv2.drawFrameAxes(vis, K, D, m["rvec"], m["tvec"], 0.05)
    cv2.imwrite(f"{HERE}/shots/{name}_det.png", vis)


if __name__ == "__main__":
    main()
