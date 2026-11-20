"""Search for a look pose whose camera view covers the arm's comfortable reach (unit 8).
The camera mount on the wrist (T_tool_cam) comes for free from the current lock: the camera pose in base_link
(table_pose.yaml + table_touch.yaml, marker axes = base axes) composed with FK of the look pose it was locked at.
Then every candidate pose's view is predicted by projecting the target table rectangle into the image."""
import itertools, math, os, sys
import cv2, numpy as np, yaml
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../src/dofbot_kinematics"))
from dofbot_kinematics.kinematics import fk

P = yaml.safe_load(open(f"{HERE}/table_pose.yaml")); T = yaml.safe_load(open(f"{HERE}/table_touch.yaml"))
cal = yaml.safe_load(open(f"{HERE}/dofbot_camera.yaml"))
K = np.array(cal["camera_matrix"]["data"]).reshape(3, 3)
R_cm, _ = cv2.Rodrigues(np.array(P["rvec"])); t_cm = np.array(P["tvec"])     # marker -> camera
T_bm = np.eye(4); T_bm[:3, 3] = np.array(T["marker_centre_base_mm"]) / 1000   # marker axes = base axes
T_cm = np.eye(4); T_cm[:3, :3] = R_cm; T_cm[:3, 3] = t_cm
T_bc = T_bm @ np.linalg.inv(T_cm)                                            # camera in base
q_look = [math.radians(d - 90) for d in P["servos_deg"][:5]]
T_tc = np.linalg.inv(fk(q_look)) @ T_bc                                      # camera in tool frame (fixed)
print("camera in tool frame (mm):", (T_tc[:3, 3] * 1000).round(1))

# target table area (args: half-width x, y near, y far in mm), with a 40 px image margin
XW, Y0, Y1 = (float(a) / 1000 for a in (sys.argv[1:4] if len(sys.argv) > 3 else (90, 150, 270)))
corners = np.array([[x, y, 0.0, 1] for x in (-XW, XW) for y in (Y0, Y1)])
best = []
for s2, s3, s4 in itertools.product(range(60, 151, 3), range(5, 121, 3), range(-2, 121, 3)):
    q = [0.0, math.radians(s2 - 90), math.radians(s3 - 90), math.radians(s4 - 90), 0.0]
    Tb_tool = fk(q)
    if Tb_tool[2, 3] < 0.08:               # keep the hand well above the table
        continue
    T_cb = np.linalg.inv(Tb_tool @ T_tc)
    pc = (T_cb @ corners.T)[:3]
    if (pc[2] <= 0.05).any():
        continue
    uv = (K @ (pc / pc[2]))[:2]
    if not ((uv[0] > 40) & (uv[0] < 600) & (uv[1] > 40) & (uv[1] < 440)).all():
        continue
    cam = (Tb_tool @ T_tc)
    tilt = math.degrees(math.asin(-cam[2, 2]))       # optical axis below horizontal
    area = cv2.contourArea(uv.T[[0, 1, 3, 2]].astype(np.float32))
    best.append((area, tilt, s2, s3, s4, cam[2, 3] * 1000))
best.sort(reverse=True)
print("largest views of the reach area (fills more of the image = more pixels per mm):")
for area, tilt, s2, s3, s4, h in best[:8]:
    print(f"  servos [90, {s2}, {s3}, {s4}, 90]  camera {h:.0f} mm up, tilt {tilt:.0f} deg, area {area / (640 * 480) * 100:.0f}% of image")
