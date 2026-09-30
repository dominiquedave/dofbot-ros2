"""Colour-blob detector on the Pi camera (curriculum unit 6; the ROS1 tracker's color_tracker_node).

  sub /image_raw/compressed         sensor_msgs/CompressedImage    best effort, depth 1
  sub /color/image_mouse_left       geometry_msgs/PointStamped     rqt_image_view click = learn the colour there
  pub /color/detection              vision_msgs/Detection2D        largest blob, only while found
  pub /color/detected               std_msgs/Bool                  edges only, latched (transient local)
  pub /color/image                  sensor_msgs/Image              overlay, only while someone watches
  pub /color/mask                   sensor_msgs/Image              the HSV mask, for tuning

HSV range = parameters hsv_min/hsv_max ([H, S, V], H 0..179; h_min > h_max wraps through red).
Set them live (`ros2 param set`, rqt_reconfigure) or click the object in rqt_image_view with the
mouse-publish checkbox ticked. Learned values are logged in YAML form to paste into color.yaml.
"""
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2D, ObjectHypothesisWithPose

from .color import detect, learn_hsv


def image_msg(header, img, encoding):
    h, w = img.shape[:2]
    ch = 1 if img.ndim == 2 else img.shape[2]
    return Image(header=header, height=h, width=w, encoding=encoding, step=ch * w, data=img.tobytes())


class ColorDetector(Node):
    def __init__(self):
        super().__init__("color_detector")
        self.declare_parameter("hsv_min", [0, 0, 0])
        self.declare_parameter("hsv_max", [0, 0, 0])      # all zero = nothing learned yet
        self.declare_parameter("min_area_frac", 0.0015)
        self.declare_parameter("learn_patch_px", 20)
        self.declare_parameter("label", "color")
        self.add_on_set_parameters_callback(self.on_params)

        self.frame = None
        self.was_found = None
        self.det_pub = self.create_publisher(Detection2D, "/color/detection", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.found_pub = self.create_publisher(Bool, "/color/detected", latched)
        self.img_pub = self.create_publisher(Image, "/color/image", 1)
        self.mask_pub = self.create_publisher(Image, "/color/mask", 1)
        self.create_subscription(CompressedImage, "/image_raw/compressed", self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PointStamped, "/color/image_mouse_left", self.on_click, 10)
        self.get_logger().info("color_detector up: click the object in rqt_image_view (/color/image, "
                               "tick the mouse checkbox) or set hsv_min/hsv_max")

    def hsv(self):
        lo = list(self.get_parameter("hsv_min").value)
        hi = list(self.get_parameter("hsv_max").value)
        return (lo, hi) if any(lo) or any(hi) else None

    def on_params(self, params):
        for p in params:
            if p.name in ("hsv_min", "hsv_max"):
                v = list(p.value)
                if len(v) != 3 or not (0 <= v[0] <= 179) or not all(0 <= c <= 255 for c in v[1:]):
                    return SetParametersResult(successful=False, reason="need [H 0-179, S 0-255, V 0-255]")
        return SetParametersResult(successful=True)

    def on_click(self, msg):
        if self.frame is None:
            return
        h, w = self.frame.shape[:2]
        x, y, half = int(msg.point.x), int(msg.point.y), self.get_parameter("learn_patch_px").value // 2
        patch = self.frame[max(0, y - half):min(h, y + half), max(0, x - half):min(w, x + half)]
        if patch.size == 0:
            return
        learned = learn_hsv(patch)
        if learned is None:
            return self.get_logger().warn(f"not enough colour at ({x}, {y}) to learn from: click the middle "
                                          "of a strongly coloured area")
        lo, hi = learned
        self.set_parameters([Parameter("hsv_min", value=list(lo)), Parameter("hsv_max", value=list(hi))])
        self.was_found = None
        self.get_logger().info(f"learned colour at ({x}, {y}): for color.yaml ->  hsv_min: {list(lo)}  hsv_max: {list(hi)}")

    def on_image(self, msg):
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        self.frame = frame
        rng = self.hsv()
        found, mask = (None, None)
        if rng:
            found, mask = detect(frame, *rng, self.get_parameter("min_area_frac").value)
        if found:
            x, y, r = found
            d = Detection2D(header=msg.header)
            d.bbox.center.position.x, d.bbox.center.position.y = x, y
            d.bbox.size_x = d.bbox.size_y = 2 * r
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = self.get_parameter("label").value, 1.0
            d.results.append(hyp)
            self.det_pub.publish(d)
        if rng and bool(found) != self.was_found:
            self.found_pub.publish(Bool(data=bool(found)))
            self.get_logger().info("target acquired" if found else "target lost")
            self.was_found = bool(found)
        if self.img_pub.get_subscription_count():
            h, w = frame.shape[:2]
            cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
            if found:
                cv2.circle(frame, (int(x), int(y)), int(r), (0, 255, 0), 2)
                cv2.circle(frame, (int(x), int(y)), 3, (0, 0, 255), -1)
            text = f"HSV {rng[0]}..{rng[1]}" if rng else "click the object to learn its colour"
            cv2.putText(frame, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
            self.img_pub.publish(image_msg(msg.header, frame, "bgr8"))
        if mask is not None and self.mask_pub.get_subscription_count():
            self.mask_pub.publish(image_msg(msg.header, mask, "mono8"))


def main():
    rclpy.init()
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
