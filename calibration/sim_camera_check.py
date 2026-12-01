"""Sim only: does the simulated camera agree with ground truth? (run with ./sim.sh "python3 calibration/sim_camera_check.py")

Detects the ArUco page with the REAL calibration (K, D), solvePnPs it, chains through TF
(base_link -> camera_optical_frame) and compares with where the world file put the marker.
Any error here is the sim camera's (render, intrinsics, distortion, mount), so it should be ~0.
"""
import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from tf2_ros import Buffer, TransformListener

TRUTH_MM = np.array([-50.0, 290.0, 0.5])   # worlds/table.sdf aruco_page (0.5 mm thick)
EDGE = 0.100


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    c = yaml.safe_load(open("src/dofbot_camera/config/camera_info_640x480.yaml"))
    K = np.array(c["camera_matrix"]["data"]).reshape(3, 3)
    D = np.array(c["distortion_coefficients"]["data"])
    rclpy.init()
    node = Node("sim_camera_check")
    tf = Buffer()
    TransformListener(tf, node)
    frames = []
    node.create_subscription(CompressedImage, "/image_raw/compressed", frames.append, qos_profile_sensor_data)
    while len(frames) < 5:
        rclpy.spin_once(node, timeout_sec=0.2)
    img = cv2.imdecode(np.frombuffer(frames[-1].data, np.uint8), cv2.IMREAD_COLOR)
    cv2.imwrite("calibration/shots/sim_check.png", img)
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    corners, ids, _ = det.detectMarkers(img)
    if ids is None or 0 not in ids.ravel():
        raise SystemExit("marker id 0 not seen (frame saved to calibration/shots/sim_check.png)")
    cs = corners[list(ids.ravel()).index(0)].reshape(4, 2)
    h = EDGE / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    ok, rvec, tvec = cv2.solvePnP(obj, cs, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    t = tf.lookup_transform("base_link", "camera_optical_frame", Time(), timeout=rclpy.duration.Duration(seconds=2))
    Rb = quat_to_R(t.transform.rotation)
    pb = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
    est = (Rb @ tvec.ravel() + pb) * 1000
    print(f"marker edge {np.linalg.norm(cs[0] - cs[1]):.0f} px, depth {np.linalg.norm(tvec) * 100:.1f} cm")
    print("estimated (mm):", np.round(est, 1), " truth:", TRUTH_MM, " error:", np.round(est - TRUTH_MM, 1))
    # Marker +y in base: should be ~base +y if the texture orientation matches the real page.
    y_axis = Rb @ cv2.Rodrigues(rvec)[0][:, 1]
    print(f"marker +y in base: {np.round(y_axis, 3)} (yaw {np.degrees(np.arctan2(-y_axis[0], y_axis[1])):.1f} deg)")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
