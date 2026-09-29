"""Laptop-side YOLO on the Pi camera (plan Phase 3).

  sub /image_raw/compressed             sensor_msgs/CompressedImage   best effort, depth 1
  pub /detections                       vision_msgs/Detection2DArray  class, score, pixel box
  pub /detections/image                 sensor_msgs/Image             boxes drawn (publish_image), laptop-local
  pub /detections/image/compressed      sensor_msgs/CompressedImage   same, JPEG (for viewers across Wi-Fi)

rqt_image_view only offers a topic's compressed transport when the raw base topic exists; with
only /detections/image/compressed it subscribed to it as a raw Image and showed nothing. Each
image is built only while it has a subscriber, so an unwatched detector does no image work.

Outputs keep the camera's header, so stamp = capture time on the Pi and "now - stamp" is the
full capture -> detection latency. Depth 1 + best effort: while the GPU is busy, stale frames are
dropped instead of queued, so the detector always works on the newest frame.
"""
import statistics
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from vision_msgs.msg import Detection2DArray

from .detections import to_detection_array


class YoloDetector(Node):
    def __init__(self):
        super().__init__("yolo_detector")
        from ultralytics import YOLO   # heavy import: after rclpy is up so errors log properly
        p = {k: self.declare_parameter(k, v).value for k, v in {
            "model": "/ws/models/yolo11n.pt", "device": "0", "conf": 0.4, "imgsz": 640,
            "publish_image": True, "jpeg_quality": 80, "stats_period_s": 5.0}.items()}
        self.p = p
        self.model = YOLO(p["model"])
        self.model(np.zeros((480, 640, 3), np.uint8), device=p["device"], imgsz=p["imgsz"], verbose=False)  # warm-up
        self.det_pub = self.create_publisher(Detection2DArray, "/detections", 10)
        self.raw_pub = self.create_publisher(Image, "/detections/image", 1)
        self.img_pub = self.create_publisher(CompressedImage, "/detections/image/compressed", 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CompressedImage, "/image_raw/compressed", self.on_image, qos)
        self.infer_ms, self.latency_ms, self.n = [], [], 0
        self.create_timer(p["stats_period_s"], self.log_stats)
        self.get_logger().info(f"YOLO {p['model']} on device {p['device']}, conf {p['conf']}")

    def on_image(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return self.get_logger().warn("undecodable frame", throttle_duration_sec=2.0)
        t = time.perf_counter()
        r = self.model(img, device=self.p["device"], conf=self.p["conf"], imgsz=self.p["imgsz"], verbose=False)[0]
        self.infer_ms.append(1000 * (time.perf_counter() - t))
        b = r.boxes
        self.det_pub.publish(to_detection_array(
            msg.header, b.xyxy.tolist(), b.conf.tolist(), b.cls.tolist(), r.names))
        want_raw = self.raw_pub.get_subscription_count() > 0
        want_jpg = self.img_pub.get_subscription_count() > 0
        if self.p["publish_image"] and (want_raw or want_jpg):
            drawn = r.plot()
            if want_raw:
                h, w = drawn.shape[:2]
                self.raw_pub.publish(Image(header=msg.header, height=h, width=w, encoding="bgr8",
                                           step=3 * w, data=drawn.tobytes()))
            if want_jpg:
                ok, jpg = cv2.imencode(".jpg", drawn, [cv2.IMWRITE_JPEG_QUALITY, self.p["jpeg_quality"]])
                if ok:
                    self.img_pub.publish(CompressedImage(header=msg.header, format="jpeg", data=jpg.tobytes()))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.latency_ms.append(1000 * (time.time() - stamp))
        self.n += 1

    def log_stats(self):
        if not self.n:
            return self.get_logger().info("no frames yet: is run-camera.sh running on the Pi?")
        lat = sorted(self.latency_ms)
        self.get_logger().info(
            f"{self.n / self.p['stats_period_s']:.1f} fps | inference median "
            f"{statistics.median(self.infer_ms):.1f} ms | capture->detection median "
            f"{statistics.median(lat):.1f} p95 {lat[int(0.95 * (len(lat) - 1))]:.1f} ms")
        self.infer_ms, self.latency_ms, self.n = [], [], 0


def main():
    rclpy.init()
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
