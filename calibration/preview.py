#!/usr/bin/env python3
"""Live camera view with checkerboard detection, for positioning the board during calibration.
Green FOUND + corners drawn = all 9x6 inner corners visible. Close with q or the window's X."""
import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import CompressedImage

PATTERN = (9, 6)
WIN = "DOFBOT camera - calibration preview"


def main():
    rclpy.init()
    node = rclpy.create_node("cal_preview")
    latest = []
    node.create_subscription(CompressedImage, "/image_raw/compressed",
                             lambda m: (latest.clear(), latest.append(m)), 5)
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 960, 720)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if latest:
            img = cv2.imdecode(np.frombuffer(latest.pop().data, np.uint8), cv2.IMREAD_COLOR)
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            ok, corners = cv2.findChessboardCorners(
                gray, PATTERN, cv2.CALIB_CB_FAST_CHECK)
            if ok:
                cv2.drawChessboardCorners(img, PATTERN, corners, ok)
            label, colour = ("FOUND", (0, 200, 0)) if ok else ("board not found", (0, 0, 255))
            cv2.rectangle(img, (0, 0), (260, 34), (0, 0, 0), -1)
            cv2.putText(img, label, (8, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colour, 2)
            cv2.imshow(WIN, img)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q") or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
