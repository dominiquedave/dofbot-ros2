"""Measure the Pi camera stream as the laptop sees it (plan Phase 3).

    ./ros-laptop.sh "python3 tools/cam_stats.py"                 # 20 s, reliable QoS
    ./ros-laptop.sh "python3 tools/cam_stats.py 20 best_effort"

Latency = laptop receive time - header.stamp (set by v4l2_camera on the Pi when the frame is
dequeued). Both clocks are NTP-synced; the script prints their measured offset so the number
can be trusted (or corrected).
"""
import statistics
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


def clock_offset_ms(host="raspberrypi.local", n=5):
    """Pi clock minus laptop clock, from the tightest of n ssh round trips (NTP-style midpoint)."""
    best = None
    for _ in range(n):
        t0 = time.time()
        out = subprocess.run(["ssh", host, "date +%s.%N"], capture_output=True, text=True)
        t1 = time.time()
        if out.returncode:
            return None
        rtt = t1 - t0
        if best is None or rtt < best[0]:
            best = (rtt, float(out.stdout) - (t0 + t1) / 2)
    return 1000 * best[1]


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p / 100 * len(xs)))]


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    reliability = ReliabilityPolicy.BEST_EFFORT if "best_effort" in sys.argv else ReliabilityPolicy.RELIABLE
    rclpy.init()
    node = Node("cam_stats")
    lat, size, decode, arrivals = [], [], [], []

    def on_frame(msg):
        now = time.time()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = time.perf_counter()
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        decode.append(1000 * (time.perf_counter() - t))
        if img is None:
            return
        lat.append(1000 * (now - stamp))
        size.append(len(msg.data))
        arrivals.append(now)

    node.create_subscription(CompressedImage, "/image_raw/compressed", on_frame,
                             QoSProfile(depth=1, reliability=reliability))
    end = time.time() + duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(arrivals) < 2:
        sys.exit("no frames: is run-camera.sh running on the Pi?")

    offset = clock_offset_ms()
    gaps = [1000 * (b - a) for a, b in zip(arrivals, arrivals[1:])]
    fps = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0])
    print(f"QoS {reliability.name.lower()}, {duration:.0f} s, {len(arrivals)} frames")
    print(f"  rate      {fps:.1f} fps   (worst gap {max(gaps):.0f} ms)")
    print(f"  size      {statistics.mean(size)/1024:.1f} KiB/frame = {fps*statistics.mean(size)*8/1e6:.1f} Mbit/s")
    print(f"  latency   median {statistics.median(lat):.1f}  p95 {pct(lat, 95):.1f}  max {max(lat):.1f} ms"
          "   (capture on Pi -> received on laptop)")
    print(f"  decode    median {statistics.median(decode):.2f} ms (cv2.imdecode on the laptop)")
    if offset is not None:
        print(f"  clocks    Pi - laptop = {offset:+.1f} ms (latency above is NOT corrected for this)")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
