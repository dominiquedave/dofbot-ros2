#!/usr/bin/env python3
"""Live camera view for placing the 100 mm ArUco marker on the table (unit 7, topic 5 warm-up).

    python3 calibration/marker_preview.py [NAME]
Draws the marker outline, a centre target box and live edge px / Z. Once the marker centre sits in the
box and holds still for STEADY_S, it measures (marker_z.measure), prints the result with the arm's servo
angles and saves shots/NAME_NN.png + _det.png, appending pose + marker pose to shots/marker_log.jsonl
(the joint/camera pairs topic 5's hand-eye calibration needs). Space = measure again; q or X closes.
"""
import json
import math
import sys
import time
import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import CompressedImage, JointState

from marker_z import HERE, find, load_cal, measure, report

WIN = "DOFBOT camera - marker placement"
BOX = 60                      # half-size of the centre target box, px
STEADY_S, STILL_PX = 1.0, 1.5


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "look"
    K, D = load_cal()
    rclpy.init()
    node = rclpy.create_node("marker_preview")
    latest = []
    node.create_subscription(CompressedImage, "/image_raw/compressed",
                             lambda m: (latest.clear(), latest.append(m)), 5)
    joints = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda m: joints.update(zip(m.name, m.position)), 10)
    n_shot = 0
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 960, 720)
    prev, still_since, done = None, None, False
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if latest:
            img = cv2.imdecode(np.frombuffer(latest.pop().data, np.uint8), cv2.IMREAD_COLOR)
            vis = img.copy()
            h, w = img.shape[:2]
            cx, cy = w // 2, h // 2
            c = find(img)
            inside = False
            if c is None:
                label, colour = "marker not found - slide the page", (0, 0, 255)
                prev, still_since = None, None
            else:
                m = measure(c, K, D)
                mx, my = m["centre"]
                inside = abs(mx - cx) < BOX and abs(my - cy) < BOX
                moved = np.abs(c - prev).max() if prev is not None else 99.0
                prev = c
                cv2.polylines(vis, [c.astype(np.int32)], True, (0, 200, 0), 2)
                cv2.circle(vis, (int(mx), int(my)), 5, (0, 200, 0), -1)
                if not inside:
                    label, colour = f"move it into the box  ({mx - cx:+.0f}, {my - cy:+.0f}) px", (0, 165, 255)
                    still_since, done = None, False
                elif moved > STILL_PX:
                    label, colour = "hold still...", (0, 255, 255)
                    still_since = None
                else:
                    still_since = still_since or time.monotonic()
                    label, colour = ("MEASURED - see terminal" if done else "steady..."), (0, 200, 0)
                    if not done and time.monotonic() - still_since > STEADY_S:
                        n_shot += 1
                        shot = f"{name}_{n_shot:02d}"
                        servo = [round(math.degrees(v) + 90, 1) for v in joints.values()]
                        print(f"--- {shot}  servo deg {servo or 'unknown (no /joint_states)'}")
                        report(m)
                        cv2.imwrite(f"{HERE}/shots/{shot}.png", img)
                        cv2.drawFrameAxes(vis, K, D, m["rvec"], m["tvec"], 0.05)
                        cv2.imwrite(f"{HERE}/shots/{shot}_det.png", vis)
                        with open(f"{HERE}/shots/marker_log.jsonl", "a") as f:
                            f.write(json.dumps(dict(shot=shot, time=time.time(), servo_deg=servo,
                                                    rvec=m["rvec"].flatten().tolist(),
                                                    tvec=m["tvec"].flatten().tolist())) + "\n")
                        print(f"saved shots/{shot}.png", flush=True)
                        done = True
                cv2.putText(vis, f"edge {m['edge']:.0f} px   Z {m['z_simple'] * 100:.1f} cm",
                            (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            box_col = (0, 200, 0) if inside else (200, 200, 200)
            cv2.rectangle(vis, (cx - BOX, cy - BOX), (cx + BOX, cy + BOX), box_col, 1)
            cv2.drawMarker(vis, (cx, cy), box_col, cv2.MARKER_CROSS, 20, 1)
            cv2.rectangle(vis, (0, 0), (w, 34), (0, 0, 0), -1)
            cv2.putText(vis, label, (8, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
            cv2.imshow(WIN, vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord(" "):
            done, still_since = False, None
        if key == ord("q") or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            break
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
