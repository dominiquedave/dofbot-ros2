"""Turn Gazebo's ideal pinhole render into what the real DOFBOT camera publishes.

  sub /sim/camera/image        sensor_msgs/Image            Gazebo, distortion-free, 40 px wider each side
  pub /image_raw               sensor_msgs/Image            640x480 bgr8, real lens distortion applied
  pub /image_raw/compressed    sensor_msgs/CompressedImage  JPEG, what every laptop tool subscribes to
  pub /camera_info             sensor_msgs/CameraInfo       the real calibration (dofbot_camera's yaml)

The distortion is applied with OpenCV's own model and coefficients, so undistorting in a tool gives back
the ideal render exactly: any error a tool shows in sim is the tool's, not the lens model's.
Stamps are wall time, like sim_driver, so freshness checks behave as on the real arm.
"""
import os

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .sim_urdf import MARGIN, REAL_H, REAL_W


def load_calibration():
    path = os.path.join(get_package_share_directory("dofbot_camera"), "config", "camera_info_640x480.yaml")
    c = yaml.safe_load(open(path))
    K = np.array(c["camera_matrix"]["data"], np.float64).reshape(3, 3)
    D = np.array(c["distortion_coefficients"]["data"], np.float64)
    return c, K, D


def distortion_maps(K, D):
    """For each real (distorted) pixel, where to sample in the wide ideal render."""
    u, v = np.meshgrid(np.arange(REAL_W, dtype=np.float64), np.arange(REAL_H, dtype=np.float64))
    pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
    mx = (n[:, 0] * K[0, 0] + K[0, 2] + MARGIN).reshape(REAL_H, REAL_W).astype(np.float32)
    my = (n[:, 1] * K[1, 1] + K[1, 2] + MARGIN).reshape(REAL_H, REAL_W).astype(np.float32)
    return mx, my


class SimCamera(Node):
    def __init__(self):
        super().__init__("sim_camera")
        self.jpeg_quality = int(self.declare_parameter("jpeg_quality", 90).value)
        calib, K, D = load_calibration()
        self.mx, self.my = distortion_maps(K, D)
        self.info = CameraInfo(width=REAL_W, height=REAL_H, distortion_model=calib["distortion_model"],
                               d=D.tolist(), k=K.ravel().tolist(),
                               r=calib["rectification_matrix"]["data"], p=calib["projection_matrix"]["data"])
        self.bridge = CvBridge()
        # Reliable, depth 5, like the Pi's usb_cam: serves both reliable subscribers (table_probe.py) and
        # best-effort ones (the detectors). Best-effort here left reliable subscribers with nothing.
        self.raw_pub = self.create_publisher(Image, "/image_raw", 5)
        self.jpg_pub = self.create_publisher(CompressedImage, "/image_raw/compressed", 5)
        self.info_pub = self.create_publisher(CameraInfo, "/camera_info", 5)
        self.create_subscription(Image, "/sim/camera/image", self.on_image, qos_profile_sensor_data)
        self.get_logger().info("sim camera: real 640x480 intrinsics + distortion, JPEG on /image_raw/compressed")

    def on_image(self, msg):
        ideal = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        img = cv2.remap(ideal, self.mx, self.my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        stamp = self.get_clock().now().to_msg()
        frame = "camera_optical_frame"
        out = self.bridge.cv2_to_imgmsg(img, "bgr8")
        out.header.stamp, out.header.frame_id = stamp, frame
        self.raw_pub.publish(out)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if ok:
            c = CompressedImage(format="jpeg", data=buf.tobytes())
            c.header.stamp, c.header.frame_id = stamp, frame
            self.jpg_pub.publish(c)
        self.info.header.stamp, self.info.header.frame_id = stamp, frame
        self.info_pub.publish(self.info)


def main():
    rclpy.init()
    node = SimCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
