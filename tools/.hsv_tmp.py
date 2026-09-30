import sys, time, cv2, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
rclpy.init(); n = Node("hsvprobe"); got = []
n.create_subscription(CompressedImage, "/image_raw/compressed", lambda m: got.append(bytes(m.data)), 1)
end = time.time() + 3
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
img = cv2.imdecode(np.frombuffer(got[-1], np.uint8), cv2.IMREAD_COLOR)
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
p = hsv[380:420, 400:500].reshape(-1, 3)
print(sys.argv[1], "banana S median", int(np.median(p[:, 1])), "V median", int(np.median(p[:, 2])), "sat>=60:", f"{(p[:,1]>=60).mean():.0%}")
if len(sys.argv) > 2: cv2.imwrite(sys.argv[2], img)
